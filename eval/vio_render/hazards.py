"""What else spoils a camera's picture near a structure (docs/camera-scenes.md): glare, a lamp that
flickers, blank tiles, a wet wall, smoke in patches and people walking past.

``degrade.py`` puts even fog, dust and low light into a clean frame. The things here are different:
they are in the scene, they move by themselves or with the viewpoint, and a VIO can lock on to them.
Each is worked out per pixel from the clean frame's range, so every condition still comes from the
same flight. The numbers are **assumed**, by what such places look like, none is measured.

- **Tiles** replace the wall's concrete with glazed tiles: nothing to track inside a tile, thin
  joints, and every joint looks like the next one.
- **Wet wall**: the wall goes darker and water runs down it in thin bright streaks. The streaks are
  sharp and they move down, so they look like a wall going past.
- **Glare**: a lamp mirrored in the wall. The mirror image sits behind the wall, so it slides over
  the wall as the drone moves; with ``lamp_on_drone`` it follows the drone and never moves in the
  picture. ``glare_veil`` is the light it scatters inside the lens.
- **People** walk past between the drone and the wall, as flat figures with a pattern on their
  clothes.
- **Flicker**: a bad lamp drops to a share of its light at random moments. The camera sets its
  exposure from the frame before, so the first frame of every change is too dark or too bright.
- **Smoke**: fog whose density comes in patches that drift and rise.

Everything random comes from one seed per condition, as in ``degrade.py``.
"""

from __future__ import annotations

import math

import numpy as np

from eval.vio_render.camera import RigConfig

WALL_M = 0.02  # a surface this close to the plane x = 0 is the wall
HORIZON_S = 600.0  # lamp drops and passers-by are drawn this far ahead
WET_TILE_M = 2.0  # the water's pattern repeats after this
SMOKE_CELLS = 24  # and the smoke's after this many patches
SMOKE_STEPS = 5  # points along a ray where its density is read
SMOKE_COARSE = 8  # on every eighth pixel: smoke has no fine detail


def _smooth(rng: np.random.Generator, shape: tuple[int, ...], blur: tuple[int, ...]) -> np.ndarray:
    """Periodic noise in [0, 1], smoothed by a box ``blur`` cells wide per axis, twice."""
    x = rng.random(shape)
    for _ in range(2):
        for axis, n in enumerate(blur):
            x = sum(np.roll(x, k, axis) for k in range(n)) / n
    lo, hi = np.quantile(x, [0.01, 0.99])
    return np.clip((x - lo) / (hi - lo), 0.0, 1.0).astype(np.float32)


def _strips(x: np.ndarray, period: float, width: float, foot: np.ndarray) -> np.ndarray:
    """Share of a pixel ``foot`` metres wide that strips of ``width`` every ``period`` cover."""
    def before(v: np.ndarray) -> np.ndarray:
        k = np.floor(v / period)
        return k * width + np.minimum(v - k * period, width)
    foot = np.maximum(foot, 1e-4)
    return np.clip((before(x + foot / 2) - before(x - foot / 2)) / foot, 0.0, 1.0)


def _wrap2(tex: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Bilinear read of a periodic ``tex`` at row ``a`` and column ``b`` (in cells)."""
    h, w = tex.shape
    a0, b0 = np.floor(a), np.floor(b)
    fa, fb = (a - a0).astype(np.float32), (b - b0).astype(np.float32)
    i, j = a0.astype(np.int64) % h, b0.astype(np.int64) % w
    i1, j1 = (i + 1) % h, (j + 1) % w
    return ((tex[i, j] * (1 - fb) + tex[i, j1] * fb) * (1 - fa)
            + (tex[i1, j] * (1 - fb) + tex[i1, j1] * fb) * fa)


class Hazards:
    """The hazards of one condition, for one flight. ``wall_shade`` is how brightly the scene
    lights a white wall (``Scene.shade``)."""

    def __init__(self, cond, rig: RigConfig, wall_shade: float, seed: int):
        self.cond = cond
        self.rig = rig
        self.shade = float(wall_shade)
        rng = np.random.default_rng([seed, 0xCA])
        self._rays = rig.pixel_rays()[:, :, 0].astype(np.float32)
        self._norm = np.linalg.norm(self._rays, axis=-1)
        self.drops = self._draw_drops(np.random.default_rng([seed, 0xF1]))
        self.people = self._draw_people(np.random.default_rng([seed, 0x9E]))
        # Water: streaks about 1 cm wide and 20 cm long on a 5 mm grid.
        n = int(WET_TILE_M / 0.005)
        self.water = _smooth(rng, (n, n), (40, 2)) if cond.wet > 0 else None
        # Patches with clear air between them, 1 = the thickest.
        self.smoke = (np.clip(2.0 * _smooth(rng, (SMOKE_CELLS,) * 3, (2, 2, 2)) - 0.5, 0.0, 1.0)
                      if cond.smoke_visibility_m is not None else None)
        self.tile_tone = rng.uniform(-1.0, 1.0, (64, 64)).astype(np.float32)

    # ------------------------------------------------------------ light

    def _draw_drops(self, rng: np.random.Generator) -> np.ndarray:
        """(N, 3) start, end and light share of every drop of a bad lamp."""
        if self.cond.flicker_hz <= 0:
            return np.zeros((0, 3))
        n = int(2 * HORIZON_S * self.cond.flicker_hz) + 10
        start = np.cumsum(rng.exponential(1.0 / self.cond.flicker_hz, n))
        length = rng.uniform(*self.cond.flicker_s, n)
        return np.stack([start, start + length, rng.uniform(*self.cond.flicker_light, n)], 1)

    def light(self, t: float) -> float:
        """The lamp's light at flight time ``t`` as a share of its full light."""
        on = (self.drops[:, 0] <= t) & (t < self.drops[:, 1])
        return float(self.drops[on, 2].min()) if on.any() else 1.0

    def metered(self, t: float, frame_s: float) -> float:
        """What the exposure is set for over what this frame gets: the camera meters the frame
        before."""
        return self.light(t - frame_s) / self.light(t)

    # ------------------------------------------------------------ surfaces

    def _draw_people(self, rng: np.random.Generator) -> list[dict]:
        if self.cond.people_every_s <= 0:
            return []
        out, t = [], float(rng.uniform(0.0, self.cond.people_every_s))
        while t < HORIZON_S:
            out.append({"t": t, "way": float(rng.choice([-1.0, 1.0])),
                        "speed": self.cond.people_mps * float(rng.uniform(0.8, 1.2)),
                        "tall": float(rng.uniform(1.6, 1.9)), "tone": float(rng.uniform(0.1, 0.5)),
                        "cloth": rng.uniform(0.6, 1.4, (24, 8)).astype(np.float32)})
            t += self.cond.people_every_s * float(rng.uniform(0.5, 1.5))
        return out

    def surfaces(self, radiance: np.ndarray, rng_m: np.ndarray, rot_wc: np.ndarray,
                 centre: np.ndarray, t: float) -> tuple[np.ndarray, np.ndarray]:
        """The clean frame with what is on the wall and in front of it: (radiance, range), at
        full light."""
        c = self.cond
        if not (c.tile_m or c.wet > 0 or c.glare > 0 or c.glare_veil > 0 or self.people):
            return radiance, rng_m
        d = (self._rays / self._norm[..., None]) @ rot_wc.T.astype(np.float32)
        far = np.where(np.isfinite(rng_m), rng_m, 100.0).astype(np.float32)
        p = np.asarray(centre, dtype=np.float32) + d * far[..., None]
        wall = np.abs(p[..., 0]) < WALL_M
        out = radiance.astype(np.float32, copy=True)
        y, z = p[..., 1], p[..., 2]
        # A pixel's footprint on the wall: across (y) and up (z), wider the more slanted.
        foot = far / self.rig.fx / np.maximum(np.abs(d[..., 0]), 0.15)
        if c.tile_m:
            out[wall] = self._tiles(y[wall], z[wall], foot[wall])
        if c.wet > 0:
            out[wall] = self._water(out[wall], y[wall], z[wall], t)
        if c.glare > 0 or c.glare_veil > 0:
            out = self._glare(out, d, wall, rot_wc, centre)
        rng_out = rng_m
        for person in self.people:
            out, rng_out = self._person(out, rng_out, d, centre, t, person)
        return out, rng_out

    def _tiles(self, y: np.ndarray, z: np.ndarray, foot: np.ndarray) -> np.ndarray:
        size, joint = self.cond.tile_m, 0.003
        # Fired tiles differ by a per cent or so, which is all there is to tell them apart by.
        i, j = np.floor(z / size).astype(int) % 64, np.floor(y / size).astype(int) % 64
        glaze = 0.75 * (1.0 + self.cond.tile_tone * self.tile_tone[i, j])
        up, across = _strips(y, size, joint, foot), _strips(z, size, joint, foot)
        cover = up + across - up * across
        return ((glaze * (1 - cover) + 0.35 * cover) * self.shade).astype(np.float32)

    def _water(self, dry: np.ndarray, y: np.ndarray, z: np.ndarray, t: float) -> np.ndarray:
        cell = WET_TILE_M / self.water.shape[0]
        streaks = np.zeros_like(dry)
        for k, speed in enumerate(self.cond.wet_mps):  # a slow film and faster runs over it
            field = _wrap2(self.water, (z + speed * t) / cell + 137 * k, y / cell + 61 * k)
            streaks += np.clip((field - 0.8) / 0.15, 0.0, 1.0)
        return dry * (1.0 - 0.4 * self.cond.wet) + self.cond.wet * streaks * self.shade

    def _glare(self, out: np.ndarray, d: np.ndarray, wall: np.ndarray, rot_wc: np.ndarray,
               centre: np.ndarray) -> np.ndarray:
        c = self.cond
        lamp = np.asarray(c.lamp_m, dtype=float)
        if c.lamp_on_drone:
            lamp = np.asarray(centre) + lamp
        image = lamp * np.array([-1.0, 1.0, 1.0])  # mirrored in the wall, x = 0
        to = image - np.asarray(centre)
        to = (to / np.linalg.norm(to)).astype(np.float32)
        angle2 = 2.0 * (1.0 - np.clip(d @ to, -1.0, 1.0))  # (small-angle) distance squared
        spread = math.radians(c.glare_deg)
        out = out + np.where(wall, c.glare * np.exp(-angle2 / (2 * spread**2)), 0.0)
        return (out + c.glare_veil * np.exp(-angle2 / (2 * math.radians(35.0) ** 2))
                ).astype(np.float32)

    def _person(self, out: np.ndarray, rng_m: np.ndarray, d: np.ndarray, centre: np.ndarray,
                t: float, person: dict) -> tuple[np.ndarray, np.ndarray]:
        reach = 6.0  # they come into sight and leave this far to either side
        along = person["speed"] * (t - person["t"]) - reach
        if abs(along) > reach:
            return out, rng_m
        x = -self.cond.people_off_wall_m
        with np.errstate(divide="ignore", invalid="ignore"):
            s = (x - float(centre[0])) / d[..., 0]
        front = (s > 0.1) & (s < rng_m)
        if not front.any():
            return out, rng_m
        a = float(centre[1]) + s * d[..., 1] - person["way"] * along  # across the figure
        h = float(centre[2]) + s * d[..., 2] - self.cond.floor_z_m  # above the floor
        tall = person["tall"]
        body = (np.abs(a) < 0.25) & (h > 0.0) & (h < tall - 0.25)
        head = a * a + (h - tall + 0.12) ** 2 < 0.12**2
        hit = front & (body | head)
        if not hit.any():
            return out, rng_m
        row = np.clip((h[hit] / 0.08).astype(int), 0, 23)
        col = np.clip(((a[hit] + 0.25) / 0.0625).astype(int), 0, 7)
        out, rng_out = out.copy(), rng_m.copy()
        out[hit] = person["tone"] * person["cloth"][row, col] * self.shade
        rng_out[hit] = s[hit]
        return out, rng_out

    # ------------------------------------------------------------ air

    def smoke_depth(self, rng_m: np.ndarray, rot_wc: np.ndarray, centre: np.ndarray,
                    t: float) -> np.ndarray:
        """Optical depth of the smoke between the lens and what each pixel sees."""
        c, k = self.cond, SMOKE_COARSE
        rays = self._rays[k // 2 :: k, k // 2 :: k]
        norm = self._norm[k // 2 :: k, k // 2 :: k]
        d = (rays / norm[..., None]) @ rot_wc.T.astype(np.float32)
        far = np.minimum(rng_m[k // 2 :: k, k // 2 :: k], 20.0)
        dens = np.zeros(far.shape, dtype=np.float32)
        base = np.asarray(centre) - np.asarray(c.smoke_drift_mps) * t
        for i in range(SMOKE_STEPS):
            p = base + d * (far * (i + 0.5) / SMOKE_STEPS)[..., None]
            q = p / c.smoke_patch_m
            q0 = np.floor(q).astype(np.int64)
            f = (q - q0).astype(np.float32)
            f = f * f * (3 - 2 * f)
            for dx in (0, 1):
                for dy in (0, 1):
                    for dz in (0, 1):
                        w = ((f[..., 0] if dx else 1 - f[..., 0])
                             * (f[..., 1] if dy else 1 - f[..., 1])
                             * (f[..., 2] if dz else 1 - f[..., 2]))
                        i0 = (q0 + (dx, dy, dz)) % SMOKE_CELLS
                        dens += w * self.smoke[i0[..., 0], i0[..., 1], i0[..., 2]]
        dens /= SMOKE_STEPS
        # Back to every pixel: bilinear between the coarse ones.
        h, w = rng_m.shape
        v = np.clip((np.arange(h) - k // 2) / k, 0, dens.shape[0] - 1.001)
        u = np.clip((np.arange(w) - k // 2) / k, 0, dens.shape[1] - 1.001)
        v0, u0 = v.astype(int), u.astype(int)
        fv, fu = (v - v0)[:, None], (u - u0)[None]
        full = ((dens[v0][:, u0] * (1 - fu) + dens[v0][:, u0 + 1] * fu) * (1 - fv)
                + (dens[v0 + 1][:, u0] * (1 - fu) + dens[v0 + 1][:, u0 + 1] * fu) * fv)
        return 3.912 / c.smoke_visibility_m * full * np.where(np.isfinite(rng_m), rng_m, 1e6)
