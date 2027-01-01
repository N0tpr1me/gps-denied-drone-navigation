/*
 * PX4 v1.17's own EKF2 on a vision height that creeps up and on a door that steps the barometer
 * (docs/falling-water.md "Why not a setting of PX4's"), through PX4's EKF2 test harness: a still
 * drone 2 m over a floor. "water": from 10 s on the vision height and velocity climb at 0.045 m/s
 * for 60 s. "door": the barometer reads 1 m higher from 15 s on, over 1 s. Each under five EKF2
 * height set-ups. SH_CREEP_CSV names the CSV (set-up, scenario, time, EKF2's height error) that
 * creep.sh turns into the table. Built and run inside a PX4 v1.17.0 tree; not part of this repo's CI.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <random>

#include "EKF/ekf.h"
#include "sensor_simulator/sensor_simulator.h"
#include "sensor_simulator/ekf_wrapper.h"

namespace
{

struct HeightSetup {
	const char *name;
	int hgt_ref;       // EKF2_HGT_REF: 0 barometer, 2 range
	int rng_ctrl;      // EKF2_RNG_CTRL: 0 off, 2 always
	int ev_ctrl;       // EKF2_EV_CTRL: 1 horizontal position, 2 height, 4 velocity
	float baro_noise;  // EKF2_BARO_NOISE
};

struct Scenario {
	const char *name;
	float door;   // the barometer reads this much higher from 15 s (1 s ramp), m
	float creep;  // the vision climbs at this rate from 10 s, m/s
};

const HeightSetup kSetups[] = {
	{"benchmark: barometer, EV_CTRL 7", 0, 0, 7, 3.5f},
	{"EV_CTRL 5", 0, 0, 5, 3.5f},
	{"EV_CTRL 1", 0, 0, 1, 3.5f},
	{"BARO_NOISE 0.5", 0, 0, 7, 0.5f},
	{"range reference, EV_CTRL 7", 2, 2, 7, 3.5f},
};

const Scenario kScenarios[] = {
	{"water", 0.f, 0.045f},
	{"door", 1.f, 0.f},
};

constexpr float kHeight = 2.f;    // above the floor at the start
constexpr float kSettle = 5.f;    // s in the air before the scenario starts
constexpr float kDuration = 70.f; // s of scenario
constexpr float kBaroNoise = 0.05f;  // white noise on the barometer, m; a tenth of it on the range

} // namespace

TEST(EkfStructureHoldCreep, scenarios)
{
	const char *path = std::getenv("SH_CREEP_CSV");
	std::ofstream out(path ? path : "sh_creep.csv");
	out << "setup;scenario;t;error\n";

	for (const HeightSetup &su : kSetups) {
		for (const Scenario &sc : kScenarios) {
			std::mt19937 gen(7);
			std::normal_distribution<float> gauss(0.f, 1.f);
			auto ekf = std::make_shared<Ekf>();
			SensorSimulator sim(ekf);
			parameters *p = ekf->getParamHandle();
			// PX4 v1.17 parameter defaults where the test harness differs, and the benchmark's
			// vision settings (eval/baselines/px4_tuned_v2.params), delay 0 as the fix is exact.
			p->ekf2_baro_noise = su.baro_noise;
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

			const float est0 = -ekf->getPosition()(2);

			for (int k = 0; k <= int(kDuration * 1000.f); k++) {
				const float t = k * 1e-3f;
				sim._imu.setData(Vector3f(0.f, 0.f, -CONSTANTS_ONE_G), Vector3f(0.f, 0.f, 0.f));
				sim._vio.setPosition(Vector3f(0.f, 0.f, -kHeight - sc.creep * std::fmax(t - 10.f, 0.f)));
				sim._vio.setVelocity(Vector3f(0.f, 0.f, t > 10.f ? -sc.creep : 0.f));
				const float door = sc.door * std::fmin(std::fmax(t - 15.f, 0.f), 1.f);
				sim._baro.setData(alt0 + kHeight + door + kBaroNoise * gauss(gen));
				sim._rng.setData(kHeight + 0.1f * kBaroNoise * gauss(gen), 100);
				sim.runMicroseconds(1000);

				if (k % 100 == 0) {
					out << su.name << ';' << sc.name << ';' << t << ';' << -ekf->getPosition()(2) - est0 << '\n';
				}
			}
		}
	}

	EXPECT_TRUE(out.good());
}
