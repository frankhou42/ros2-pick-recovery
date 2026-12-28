#include <gtest/gtest.h>

#include "cell/monitor.hpp"

using Data = std::array<uint8_t, 8>;

static void beat(cell::Monitor& m, double t, uint8_t counter, uint8_t state = 5) {
  m.frame(t, 0x701, 2, Data{state, counter});
}

TEST(Monitor, nothing_received_yet_is_not_healthy) {
  cell::Monitor m;
  EXPECT_FALSE(m.heartbeat_ok(0));
  EXPECT_FALSE(m.sensor_ok(0));
  EXPECT_EQ(m.heartbeat_age(5), -1);
}

TEST(Monitor, a_heartbeat_is_lost_after_its_limit_and_comes_back) {
  cell::Monitor m;
  beat(m, 1.0, 1);
  EXPECT_TRUE(m.heartbeat_ok(1.34));
  EXPECT_FALSE(m.heartbeat_ok(1.36));
  beat(m, 3.0, 2);
  EXPECT_TRUE(m.heartbeat_ok(3.1));
}

TEST(Monitor, a_repeated_message_is_not_a_heartbeat) {
  cell::Monitor m;
  beat(m, 1.0, 7);
  beat(m, 1.3, 7);
  EXPECT_FALSE(m.heartbeat_ok(1.5));
  EXPECT_EQ(m.bad_frames, 1u);
}

TEST(Monitor, the_counter_may_start_again_at_zero) {
  cell::Monitor m;
  beat(m, 1.0, 255);
  beat(m, 1.1, 0);
  EXPECT_TRUE(m.heartbeat_ok(1.4));
}

TEST(Monitor, a_device_that_isnt_operational_is_not_healthy) {
  cell::Monitor m;
  beat(m, 1.0, 1, 4);
  EXPECT_FALSE(m.heartbeat_ok(1.0));
}

TEST(Monitor, joint_frames_are_decoded_with_their_sign) {
  cell::Monitor m;
  // -1.5708 rad is -15708 = 0xFFFFC2A4, -0.5 rad/s is -500 = 0xFE0C
  m.frame(1, 0x182, 8, Data{0xA4, 0xC2, 0xFF, 0xFF, 0x0C, 0xFE, 41, 0});
  EXPECT_NEAR(m.position[1], -1.5708, 1e-9);
  EXPECT_NEAR(m.velocity[1], -0.5, 1e-9);
  EXPECT_EQ(m.temperature[1], 41);
}

TEST(Monitor, frames_with_a_wrong_length_or_id_change_nothing) {
  cell::Monitor m;
  m.frame(1, 0x181, 4, Data{1, 1, 1, 1});
  m.frame(1, 0x701, 1, Data{5});
  m.frame(1, 0x187, 8, Data{});
  m.frame(1, 0x123, 8, Data{});
  EXPECT_EQ(m.bad_frames, 4u);
  EXPECT_EQ(m.frames, 4u);
  EXPECT_EQ(m.position[0], 0);
  EXPECT_FALSE(m.heartbeat_ok(1));
}

TEST(Monitor, the_sensor_has_its_own_limit) {
  cell::Monitor m;
  m.sensor(2.0);
  EXPECT_TRUE(m.sensor_ok(2.4));
  EXPECT_FALSE(m.sensor_ok(2.6));
}
