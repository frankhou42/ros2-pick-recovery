// Decides from CAN frames and sensor readings whether the cell is healthy. No ROS in here, so
// that the tests can feed it with any times and frames.
#pragma once
#include <algorithm>
#include <array>
#include <cstdint>

namespace cell {

struct Limits {
  double heartbeat = 0.35;  // the device sends one every 0.1 s
  double sensor = 0.5;      // the sensor sends 20 readings per second
};

class Monitor {
 public:
  explicit Monitor(Limits limits = {}) : limits_(limits) {}

  void frame(double now, uint32_t id, uint8_t dlc, const std::array<uint8_t, 8>& d) {
    ++frames;
    if (id == 0x701) {
      if (dlc != 2) {
        ++bad_frames;
        return;
      }
      // The same counter again is a device that repeats its last message, not a living one.
      if (heartbeat_ >= 0 && d[1] == counter_) {
        ++bad_frames;
        return;
      }
      counter_ = d[1];
      device_state = d[0];
      heartbeat_ = now;
    } else if (id >= 0x181 && id <= 0x186) {
      if (dlc != 8) {
        ++bad_frames;
        return;
      }
      auto j = id - 0x181;
      auto p = static_cast<int32_t>(d[0] | d[1] << 8 | d[2] << 16 | static_cast<uint32_t>(d[3]) << 24);
      auto v = static_cast<int16_t>(d[4] | d[5] << 8);
      position[j] = p * 1e-4;
      velocity[j] = v * 1e-3;
      temperature[j] = d[6];
    } else {
      ++bad_frames;
    }
  }

  void sensor(double now) { sensor_ = now; }

  double heartbeat_age(double now) const { return age(now, heartbeat_); }
  double sensor_age(double now) const { return age(now, sensor_); }
  bool heartbeat_ok(double now) const {
    return heartbeat_ >= 0 && now - heartbeat_ <= limits_.heartbeat && device_state == 5;
  }
  bool sensor_ok(double now) const { return sensor_ >= 0 && now - sensor_ <= limits_.sensor; }

  uint8_t device_state = 0;
  std::array<double, 6> position{}, velocity{}, temperature{};
  uint32_t frames = 0, bad_frames = 0;

 private:
  static double age(double now, double then) { return then < 0 ? -1 : std::max(0.0, now - then); }
  Limits limits_;
  double heartbeat_ = -1, sensor_ = -1;
  uint8_t counter_ = 0;
};

}  // namespace cell
