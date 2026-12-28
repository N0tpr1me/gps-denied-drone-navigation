"""Make an exported Route Follow policy treat left and right alike, without training it again.

The new policy's command is the mean of what the network says and what it says about the scene in
a mirror, mirrored back: ``(net(o) + mirror(net(mirror(o)))) / 2``. That is symmetric by
construction, and it is still one plain network: the two copies sit side by side in layers twice
as wide, and the last layer adds them up. So the ONNX keeps its graph (normaliser, Gemm, Elu) and
everything that reads one still does. Why it is needed: ``docs/route-turns-exits.md``.

    python -m training.mirror_policy runs/<run>/policy.onnx training/policies/route_follow_v3.onnx
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import torch

from envs.route_follow.mirror import mirror_action, mirror_obs


def mirror_layers(mean: np.ndarray, std: np.ndarray, layers: list[tuple[np.ndarray, np.ndarray]],
                  num_obs: int) -> list[tuple[np.ndarray, np.ndarray]]:
    """(weight, bias) of each layer of the symmetric network. The normaliser stays as it is."""
    # The mirror as a matrix, and the mirror's effect on inputs that are already normalised.
    m = mirror_obs(torch.eye(mean.size, dtype=torch.float64), num_obs).numpy().T
    flip = mirror_action(torch.ones(layers[-1][0].shape[0], dtype=torch.float64)).numpy()
    (w0, b0), *hidden, (wl, bl) = layers
    seen = w0 / std
    out = [(np.vstack([w0, seen @ m * std]), np.concatenate([b0, b0 + seen @ (m @ mean - mean)]))]
    for w, b in hidden:
        zero = np.zeros_like(w)
        out.append((np.block([[w, zero], [zero, w]]), np.concatenate([b, b])))
    out.append((0.5 * np.hstack([wl, flip[:, None] * wl]), 0.5 * (bl + flip * bl)))
    return out


def mirror_policy(src: Path, dst: Path) -> None:
    """Write ``src`` (an ``.onnx`` with its ``.json``) as a symmetric policy at ``dst``."""
    import onnx
    from onnx import numpy_helper

    meta = json.loads(src.with_suffix(".json").read_text())
    if meta["format"] != "route_follow_policy/1":
        raise ValueError(f"{src} is not a Route Follow policy")
    model = onnx.load(str(src))
    init = {i.name: i for i in model.graph.initializer}

    def value(name: str) -> np.ndarray:
        return numpy_helper.to_array(init[name]).astype(np.float64)

    sub, div = (next(n for n in model.graph.node if n.op_type == op) for op in ("Sub", "Div"))
    gemms = [n for n in model.graph.node if n.op_type == "Gemm"]
    layers = mirror_layers(value(sub.input[1]).reshape(-1), value(div.input[1]).reshape(-1),
                           [(value(n.input[1]), value(n.input[2])) for n in gemms],
                           meta["input"]["num_obs"])
    for node, new in zip(gemms, layers, strict=True):
        for name, x in zip(node.input[1:], new, strict=True):
            init[name].CopyFrom(numpy_helper.from_array(x.astype(np.float32), name))
    del model.graph.value_info[:]  # the old layers' shapes
    onnx.checker.check_model(model)
    dst.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(model, str(dst))
    meta |= {"mirrored_from": str(src), "actor_params": int(sum(w.size + b.size
                                                                for w, b in layers))}
    dst.with_suffix(".json").write_text(json.dumps(meta, indent=2) + "\n")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("src", type=Path)
    ap.add_argument("dst", type=Path)
    args = ap.parse_args(argv)
    mirror_policy(args.src, args.dst)
    print(f"{args.dst}: symmetric copy of {args.src}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
