/*
 * PX4 v1.17's own EKF2 on the height scenarios of docs/height-from-range.md, through PX4's
 * EKF2 test harness (sensor simulator, no physics): a drone 2 m over a floor, its vision fix
 * exact, flying each scenario under each EKF2 height set-up. Writes one CSV row every 0.1 s
 * (set-up, scenario, time, true height, EKF2 height, range the reference, range fused into
 * the height, range fused into the terrain, the vertical covariances, the barometer's bias
 * and its variance; SH_HEIGHT_NOISE adds noise to the barometer and the range) for
 * sim2real/px4/ekf2_height/compare.py, which
 * flies the same scenarios through the mock's fusion (envs/estimate/ekf.py) and compares.
 *
 * Built and run inside a PX4 v1.17.0 tree by sim2real/px4/ekf2_height/run.sh; not part of
 * this repo's CI. The scenarios and set-ups here and in compare.py must match.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <random>
#include <string>

#include "EKF/ekf.h"
#include "sensor_simulator/sensor_simulator.h"
#include "sensor_simulator/ekf_wrapper.h"

namespace
{

struct HeightSetup {
	const char *name;
	int hgt_ref;   // EKF2_HGT_REF: 0 barometer, 2 range
	int rng_ctrl;  // EKF2_RNG_CTRL: 0 off, 1 conditional, 2 always
	int ev_ctrl;   // EKF2_EV_CTRL: 5 horizontal position + velocity, 7 also the vision height
};

struct Scenario {
	const char *name;
	float speed;   // m/s along north after the settle
	float ramp;    // floor slope in deg over x in [2, 12] m
	float box;     // a box this tall under the drone from 15 to 18 s
	float door;    // the barometer reads this much higher from 15 s (1 s ramp)
};

const HeightSetup kSetups[] = {
	{"B0", 0, 0, 5}, {"P1", 0, 1, 5}, {"A2", 0, 2, 5}, {"C1", 2, 1, 5}, {"R2", 2, 2, 5},
	{"B0_evh", 0, 0, 7}, {"C1_evh", 2, 1, 7}, {"R2_evh", 2, 2, 7},
};

const Scenario kScenarios[] = {
	{"door", 0.f, 0.f, 0.f, 1.f},
	{"box", 0.f, 0.f, 0.5f, 0.f},
	{"ramp_09ms", 0.9f, 10.f, 0.f, 0.f},
	{"ramp_03ms", 0.3f, 10.f, 0.f, 0.f},
	{"ramp_09ms_door", 0.9f, 10.f, 0.f, 1.f},
};

constexpr float kHeight = 2.f;    // above the floor at the start
constexpr float kSettle = 5.f;    // s in the air before the scenario starts
constexpr float kDuration = 40.f; // s of scenario
constexpr float kAccel = 0.5f;    // m/s^2 up to the scenario's speed

float floorUp(const Scenario &s, float x, float t)
{
	float up = 0.f;

	if (s.ramp > 0.f) {
		up += std::fmin(std::fmax(x - 2.f, 0.f), 10.f) * std::tan(s.ramp * float(M_PI) / 180.f);
	}

	if (s.box > 0.f && t >= 15.f && t < 18.f) {
		up += s.box;
	}

	return up;
}

float door(const Scenario &s, float t)
{
	return s.door * std::fmin(std::fmax(t - 15.f, 0.f), 1.f);
}

} // namespace

TEST(EkfStructureHoldHeight, scenarios)
{
	const char *path = std::getenv("SH_HEIGHT_CSV");
	std::ofstream out(path ? path : "sh_height.csv");
	// SH_HEIGHT_NOISE: white noise on the barometer, in m (the range gets a tenth of it), so the
	// barometer bias estimator's offset detector sees an innovation that changes sign, as it
	// does in flight; unset, the sensors are exact.
	const char *noise_env = std::getenv("SH_HEIGHT_NOISE");
	const float baro_sd = noise_env ? std::strtof(noise_env, nullptr) : 0.f;
	out << "setup,scenario,t,true_up,est_up,ref_range,rng_hgt,rng_terrain,p_hh,p_ht,p_tt,baro_bias,baro_bias_var\n";

	for (const HeightSetup &su : kSetups) {
		for (const Scenario &sc : kScenarios) {
			std::mt19937 gen(7);
			std::normal_distribution<float> gauss(0.f, 1.f);
			auto ekf = std::make_shared<Ekf>();
			SensorSimulator sim(ekf);
			parameters *p = ekf->getParamHandle();
			// PX4 v1.17 parameter defaults where the test harness differs, and the benchmark's
			// vision settings (eval/baselines/px4_tuned_v2.params), delay 0 as the fix is exact.
			p->ekf2_baro_noise = 3.5f;
			p->ekf2_rng_sfe = 0.05f;
			p->ekf2_rng_noise = 0.1f;
			p->ekf2_terr_noise = 5.f;
			p->ekf2_terr_grad = 0.5f;
			p->ekf2_ev_delay = 0.f;
			p->ekf2_evp_noise = 0.1f;
			p->ekf2_evv_noise = 0.1f;
			p->ekf2_gps_ctrl = 0;
			p->ekf2_ev_ctrl = su.ev_ctrl;
			p->ekf2_hgt_ref = su.hgt_ref;
			p->ekf2_rng_ctrl = su.rng_ctrl;

			ekf->init(0);
			sim.runSeconds(0.1);
			ekf->set_in_air_status(false);
			ekf->set_vehicle_at_rest(true);

			sim._rng.setLimits(0.1f, 20.f);
			sim._rng.setRateHz(20);
			sim._baro.setRateHz(50);
			sim._vio.setRateHz(50);
			sim._vio.setPositionFrameToLocalNED();
			sim._vio.setVelocityFrameToLocalNED();
			sim._vio.setPosition(Vector3f(0.f, 0.f, -kHeight));
			sim._vio.setVelocity(Vector3f(0.f, 0.f, 0.f));
			sim._vio.setPositionVariance(Vector3f(0.01f, 0.01f, 0.01f));  // EKF2_EV_NOISE_MD 1
			sim._vio.setVelocityVariance(Vector3f(0.01f, 0.01f, 0.01f));
			sim._rng.setData(kHeight, 100);
			const float alt0 = 122.2f;
			sim._baro.setData(alt0 + kHeight);
			sim.startExternalVision();
			sim.startRangeFinder();
			sim.runSeconds(5.f);  // tilt and heading align, at rest
			ekf->set_in_air_status(true);
			ekf->set_vehicle_at_rest(false);
			sim.runSeconds(kSettle);

			float x = 0.f;
			float v = 0.f;
			const float up = kHeight;
			const float est0 = -ekf->getPosition()(2);

			for (int k = 0; k <= int(kDuration * 1000.f); k++) {
				const float t = k * 1e-3f;
				const float a = (v < sc.speed) ? kAccel : 0.f;
				v = std::fmin(v + a * 1e-3f, sc.speed);
				x += v * 1e-3f;
				sim._imu.setData(Vector3f(a, 0.f, -CONSTANTS_ONE_G), Vector3f(0.f, 0.f, 0.f));
				sim._vio.setPosition(Vector3f(x, 0.f, -up));
				sim._vio.setVelocity(Vector3f(v, 0.f, 0.f));
				sim._baro.setData(alt0 + up + door(sc, t) + baro_sd * gauss(gen));
				sim._rng.setData(up - floorUp(sc, x, t) + 0.1f * baro_sd * gauss(gen), 100);
				sim.runMicroseconds(1000);

				if (k % 100 == 0) {
					const auto &f = ekf->control_status_flags();
					out << su.name << ',' << sc.name << ',' << t << ',' << up - kHeight << ','
					    << -ekf->getPosition()(2) - est0 << ','
					    << int(ekf->getHeightSensorRef() == HeightSensor::RANGE) << ','
					    << int(f.rng_hgt) << ',' << int(f.rng_terrain) << ',';
					// The vertical covariances and the barometer's bias, to compare with the mock.
					const auto &P = ekf->covariances();
					const int h = State::pos.idx + 2, tr = State::terrain.idx;
					const auto &bb = ekf->getBaroBiasEstimatorStatus();
					out << P(h, h) << ',' << P(h, tr) << ',' << P(tr, tr) << ',' << bb.bias << ','
					    << bb.bias_var << '\n';
				}
			}
		}
	}

	EXPECT_TRUE(out.good());
}
