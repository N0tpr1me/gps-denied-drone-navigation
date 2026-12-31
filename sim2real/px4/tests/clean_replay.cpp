// Replays one flight's IMU, EKF2 and fix samples through CleanInertial.hpp, for
// eval/tests/test_vio_runaway.py. One sample per line of numbers on stdin, the first a kind:
//   0 <limit m/s>                                     first line
//   1 <t_us> <gyro 3> <accel 3>                       an IMU sample (sensor_combined)
//   2 <t_us> <q 4> <reset counter> <v 3>              EKF2's attitude and velocity
//   3 <gyro bias 3> <accel bias 3>                    EKF2's biases
//   4 <t_us> <v 3> <reset counter>                    a fix: prints "f t disagreement runaway"
//   5                                                 an alarm: hold on
//   6                                                 while holding: prints "v vn ve vd"

#include "CleanInertial.hpp"

#include <cstdio>

int main()
{
	structure_hold::CleanInertial c;
	int kind = 0;

	while (std::scanf("%d", &kind) == 1) {
		double x[8] {};
		unsigned long long t = 0;
		float a[3] {}, b[3] {}, q[4] {};
		const auto read = [&x](int n) {
			for (int i = 0; i < n; i++) { if (std::scanf("%lf", &x[i]) != 1) { return false; } }

			return true;
		};

		if (kind == 0) {
			if (!read(1)) { return 1; }

			c.setLimit(static_cast<float>(x[0]));

		} else if (kind == 5) {
			c.hold();

		} else if (kind == 6) {
			c.velocity(a);
			std::printf("v %d %.4f %.4f %.4f\n", c.holding() ? 1 : 0, static_cast<double>(a[0]), static_cast<double>(a[1]),
				    static_cast<double>(a[2]));

		} else {
			if (kind != 3 && std::scanf("%llu", &t) != 1) { return 1; }

			if (!read(kind == 2 ? 8 : (kind == 4 ? 4 : 6))) { return 1; }

			if (kind == 2) {
				for (int i = 0; i < 4; i++) { q[i] = static_cast<float>(x[i]); }

				for (int i = 0; i < 3; i++) { a[i] = static_cast<float>(x[5 + i]); }

				c.ekf(t, q, static_cast<uint8_t>(x[4]), a);
				continue;
			}

			for (int i = 0; i < 3; i++) { a[i] = static_cast<float>(x[i]); b[i] = static_cast<float>(x[3 + i]); }

			if (kind == 1) {
				c.imu(t, a, b);

			} else if (kind == 3) {
				c.bias(a, b);

			} else {
				c.fix(t, a[0], a[1], a[2], static_cast<uint8_t>(x[3]));
				std::printf("f %llu %.5f %d\n", t, static_cast<double>(c.disagreement()), c.runaway() ? 1 : 0);
			}
		}
	}

	return 0;
}
