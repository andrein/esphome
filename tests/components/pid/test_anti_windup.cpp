#include <chrono>
#include <thread>

#include <gtest/gtest.h>

#include "esphome/components/pid/pid_climate.h"

namespace esphome::pid {

namespace {

class NullOutput : public output::FloatOutput {
 protected:
  void write_state(float state) override {}
};

// The controller integrates over real millis(), so a large ki makes a few milliseconds between readings count.
struct HeatingRoom {
  explicit HeatingRoom(bool anti_windup) {
    this->climate.set_heat_output(&this->heat);
    this->climate.set_temperature_sensor(&this->sensor);
    this->climate.set_kp(1.0f);
    this->climate.set_ki(100.0f);
    this->climate.set_min_integral(-1.0f);
    this->climate.set_max_integral(1.0f);
    this->climate.set_anti_windup(anti_windup);
    this->climate.setup();
    this->climate.mode = climate::CLIMATE_MODE_HEAT;
    this->climate.target_temperature = 21.0f;
  }

  void read(float temperature, int times) {
    for (int i = 0; i < times; i++) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      this->sensor.publish_state(temperature);
    }
  }

  NullOutput heat;
  sensor::Sensor sensor;
  PIDClimate climate;
};

}  // namespace

TEST(PIDClimateAntiWindup, WithoutAntiWindupIntegralGrowsWhileSaturated) {
  HeatingRoom room(false);
  room.read(20.0f, 5);

  EXPECT_FLOAT_EQ(room.climate.get_proportional_term(), 1.0f);
  EXPECT_FLOAT_EQ(room.climate.get_integral_term(), 1.0f);
}

TEST(PIDClimateAntiWindup, IntegralHoldsWhileOutputIsAtMaximum) {
  HeatingRoom room(true);
  room.read(20.0f, 5);

  EXPECT_FLOAT_EQ(room.climate.get_proportional_term(), 1.0f);
  EXPECT_FLOAT_EQ(room.climate.get_integral_term(), 0.0f);
}

TEST(PIDClimateAntiWindup, IntegralGrowsBelowMaximumAndStopsAtIt) {
  HeatingRoom room(true);
  room.read(20.8f, 20);

  // The proportional term is 0.2, so the integral may only make up the rest of the output range.
  EXPECT_GT(room.climate.get_integral_term(), 0.0f);
  EXPECT_LT(room.climate.get_integral_term(), 1.0f);
  EXPECT_GE(room.climate.get_proportional_term() + room.climate.get_integral_term(), 1.0f);
}

TEST(PIDClimateAntiWindup, IntegralHoldsWhileHeatOnlyOutputIsAtZero) {
  HeatingRoom room(true);
  room.read(22.0f, 5);

  EXPECT_FLOAT_EQ(room.climate.get_integral_term(), 0.0f);
}

TEST(PIDClimateAntiWindup, IntegralFallsWhileOutputIsAboveZero) {
  HeatingRoom room(true);
  room.read(20.8f, 20);
  float wound = room.climate.get_integral_term();
  room.read(21.1f, 3);

  EXPECT_LT(room.climate.get_integral_term(), wound);
}

}  // namespace esphome::pid
