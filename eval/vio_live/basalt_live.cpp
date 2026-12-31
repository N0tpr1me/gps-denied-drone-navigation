// Basalt taking pictures one at a time (docs/camera-live.md): the offline program's estimator, fed over
// a pipe by whoever flies, so that its answer can steer the flight the next picture is taken from.
//
//   basalt_live <calibration.json> <config.json>
//
// In (stdin, little endian): 'I' int64 t_ns, 6 doubles (gyro rad/s, accel m/s^2, body axes);
//   'F' int64 t_ns, width * height bytes of the left picture, the same of the right;
//   end of file ends it. A picture is worked on once an IMU sample later than it has come in.
// Out (the stdout it was started with; Basalt's own chatter goes to stderr): per picture int64 t_ns
//   and 10 doubles: position, quaternion (w, x, y, z) and velocity in Basalt's world frame.

#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <thread>
#include <vector>

#include <unistd.h>

#include <basalt/calibration/calibration.hpp>
#include <basalt/optical_flow/optical_flow.h>
#include <basalt/serialization/headers_serialization.h>
#include <basalt/vi_estimator/vio_estimator.h>

using State = basalt::PoseVelBiasState<double>;

static bool read_all(void* to, size_t n) { return std::fread(to, 1, n, stdin) == n; }

int main(int argc, char** argv) {
  if (argc != 3) {
    std::fprintf(stderr, "usage: basalt_live <calibration.json> <config.json>\n");
    return 2;
  }
  std::FILE* out = fdopen(dup(1), "wb");
  dup2(2, 1);  // Basalt prints to stdout

  basalt::Calibration<double> calib;
  {
    std::ifstream is(argv[1], std::ios::binary);
    if (!is.is_open()) {
      std::fprintf(stderr, "no calibration at %s\n", argv[1]);
      return 2;
    }
    cereal::JSONInputArchive archive(is);
    archive(calib);
  }
  basalt::VioConfig config;
  config.load(argv[2]);
  config.vio_enforce_realtime = false;  // every picture counts: the flight waits for the answer

  auto flow = basalt::OpticalFlowFactory::getOpticalFlow(config, calib);
  auto vio = basalt::VioEstimatorFactory::getVioEstimator(config, calib, basalt::constants::g,
                                                          true, false);
  tbb::concurrent_bounded_queue<State::Ptr> states;
  vio->initialize(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  flow->output_queue = &vio->vision_data_queue;
  vio->out_state_queue = &states;

  std::thread writer([&] {
    State::Ptr s;
    while (true) {
      states.pop(s);
      if (!s) break;
      const auto& p = s->T_w_i.translation();
      const auto& q = s->T_w_i.unit_quaternion();
      const double row[10] = {p.x(), p.y(), p.z(), q.w(), q.x(), q.y(), q.z(),
                              s->vel_w_i.x(), s->vel_w_i.y(), s->vel_w_i.z()};
      const int64_t t = s->t_ns;
      std::fwrite(&t, sizeof(t), 1, out);
      std::fwrite(row, sizeof(row), 1, out);
      std::fflush(out);
    }
  });

  const size_t cams = calib.intrinsics.size();
  std::vector<uint8_t> buf;
  char kind;
  while (read_all(&kind, 1)) {
    int64_t t_ns;
    if (!read_all(&t_ns, sizeof(t_ns))) break;
    if (kind == 'I') {
      double v[6];
      if (!read_all(v, sizeof(v))) break;
      basalt::ImuData<double>::Ptr d(new basalt::ImuData<double>);
      d->t_ns = t_ns;
      d->gyro = Eigen::Vector3d(v[0], v[1], v[2]);
      d->accel = Eigen::Vector3d(v[3], v[4], v[5]);
      vio->imu_data_queue.push(d);
    } else if (kind == 'F') {
      basalt::OpticalFlowInput::Ptr frame(new basalt::OpticalFlowInput);
      frame->t_ns = t_ns;
      frame->img_data.resize(cams);
      bool whole = true;
      for (size_t c = 0; c < cams && whole; c++) {
        const int w = calib.resolution[c].x(), h = calib.resolution[c].y();
        buf.resize(size_t(w) * h);
        whole = read_all(buf.data(), buf.size());
        auto img = std::make_shared<basalt::ManagedImage<uint16_t>>(w, h);
        for (size_t i = 0; i < buf.size(); i++) img->ptr[i] = uint16_t(buf[i]) << 8;
        frame->img_data[c].img = img;
      }
      if (!whole) break;
      flow->input_queue.push(frame);
    } else {
      std::fprintf(stderr, "unknown message %d\n", int(kind));
      break;
    }
  }
  flow->input_queue.push(nullptr);
  vio->imu_data_queue.push(nullptr);
  vio->maybe_join();
  states.push(nullptr);
  writer.join();
  std::fclose(out);
  return 0;
}
