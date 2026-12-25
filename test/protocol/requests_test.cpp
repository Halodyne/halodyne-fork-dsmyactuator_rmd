/**
 * \file requests.cpp
 * \mainpage
 *    Tests for parsing of different request messages
 * \author
 *    Tobit Flatscher (github.com/2b-t)
*/

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "myactuator_rmd/actuator_interface.hpp"
#include "myactuator_rmd/actuator_state/acceleration_type.hpp"
#include "myactuator_rmd/actuator_state/can_baud_rate.hpp"
#include "myactuator_rmd/actuator_state/gains.hpp"
#include "myactuator_rmd/driver/driver.hpp"
#include "myactuator_rmd/exceptions.hpp"
#include "myactuator_rmd/protocol/requests.hpp"


namespace myactuator_rmd {
  namespace test {

    TEST(GetCanIdRequestTest, parsing) {
      myactuator_rmd::GetCanIdRequest const request {{0x79, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00}};
      bool const is_write {request.isWrite()};
      EXPECT_EQ(is_write, false);
    }

    TEST(SetCanBaudRate0RequestTest, parsing) {
      myactuator_rmd::SetCanBaudRateRequest const request {{0xB4, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00}};
      CanBaudRate const baud_rate {request.getBaudRate()};
      EXPECT_EQ(baud_rate, CanBaudRate::KBPS500);
    }

    TEST(SetCanBaudRate1RequestTest, parsing) {
      myactuator_rmd::SetCanBaudRateRequest const request {{0xB4, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01}};
      CanBaudRate const baud_rate {request.getBaudRate()};
      EXPECT_EQ(baud_rate, CanBaudRate::MBPS1);
    }

    TEST(SetEncoderZeroRequestTest, parsing) {
      myactuator_rmd::SetEncoderZeroRequest const response {{0x63, 0x00, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00}};
      auto const encoder_zero {response.getEncoderZero()};
      EXPECT_EQ(encoder_zero, 10000);
    }

    TEST(SetPositionPlanningAccelerationRequestTest, parsing) {
      myactuator_rmd::SetAccelerationRequest const request {{0x43, 0x00, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00}};
      std::uint32_t const acceleration {request.getAcceleration()};
      AccelerationType const mode {request.getMode()};
      EXPECT_EQ(acceleration, 10000);
      EXPECT_EQ(mode, AccelerationType::POSITION_PLANNING_ACCELERATION);
    }

    TEST(SetPositionPlanningDecelerationRequestTest, parsing) {
      myactuator_rmd::SetAccelerationRequest const request {{0x43, 0x01, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00}};
      std::uint32_t const acceleration {request.getAcceleration()};
      AccelerationType const mode {request.getMode()};
      EXPECT_EQ(acceleration, 10000);
      EXPECT_EQ(mode, AccelerationType::POSITION_PLANNING_DECELERATION);
    }

    TEST(SetVelocityPlanningAccelerationRequestTest, parsing) {
      myactuator_rmd::SetAccelerationRequest const request {{0x43, 0x02, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00}};
      std::uint32_t const acceleration {request.getAcceleration()};
      AccelerationType const mode {request.getMode()};
      EXPECT_EQ(acceleration, 10000);
      EXPECT_EQ(mode, AccelerationType::VELOCITY_PLANNING_ACCELERATION);
    }

    TEST(SetVelocityPlanningDecelerationRequestTest, parsing) {
      myactuator_rmd::SetAccelerationRequest const request {{0x43, 0x03, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00}};
      std::uint32_t const acceleration {request.getAcceleration()};
      AccelerationType const mode {request.getMode()};
      EXPECT_EQ(acceleration, 10000);
      EXPECT_EQ(mode, AccelerationType::VELOCITY_PLANNING_DECELERATION);
    }

    TEST(SetControllerGainsPersistentlyRequestTest, parsing) {
      myactuator_rmd::SetControllerGainsPersistentlyRequest const request {{0x32, 0x00, 0x55, 0x19, 0x55, 0x19, 0x55, 0x19}};
      myactuator_rmd::Gains const gains {request.getGains()};
      EXPECT_EQ(gains.current.kp, 85);
      EXPECT_EQ(gains.current.ki, 25);
      EXPECT_EQ(gains.speed.kp, 85);
      EXPECT_EQ(gains.speed.ki, 25);
      EXPECT_EQ(gains.position.kp, 85);
      EXPECT_EQ(gains.position.ki, 25);
    }

    TEST(SetControllerGainsRequestTest, parsing) {
      myactuator_rmd::SetControllerGainsRequest const request {{0x31, 0x00, 0x55, 0x19, 0x55, 0x19, 0x55, 0x19}};
      myactuator_rmd::Gains const gains {request.getGains()};
      EXPECT_EQ(gains.current.kp, 85);
      EXPECT_EQ(gains.current.ki, 25);
      EXPECT_EQ(gains.speed.kp, 85);
      EXPECT_EQ(gains.speed.ki, 25);
      EXPECT_EQ(gains.position.kp, 85);
      EXPECT_EQ(gains.position.ki, 25);
    }

    TEST(SetPositionAbsoluteRequestTest, parsingPositivePosition) {
      myactuator_rmd::SetPositionAbsoluteRequest const request ({0xA4, 0x00, 0xF4, 0x01, 0xA0, 0x8C, 0x00, 0x00});
      auto const position {request.getPosition()};
      EXPECT_NEAR(position, 360.0f, 0.1f);
      auto const max_speed {request.getMaxSpeed()};
      EXPECT_NEAR(max_speed, 500.0f, 0.1f);
    }

    TEST(SetPositionAbsoluteRequestTest, parsingNegativePosition) {
      myactuator_rmd::SetPositionAbsoluteRequest const request ({0xA4, 0x00, 0xF4, 0x01, 0x60, 0x73, 0xFF, 0xFF});
      auto const position {request.getPosition()};
      EXPECT_NEAR(position, -360.0f, 0.1f);
      auto const max_speed {request.getMaxSpeed()};
      EXPECT_NEAR(max_speed, 500.0f, 0.1f);
    }

    TEST(SetTimeoutOffRequestTest, parsing) {
      myactuator_rmd::SetTimeoutRequest const request {{0xB3, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
      std::chrono::milliseconds const timeout {request.getTimeout()};
      EXPECT_EQ(timeout.count(), 0);
    }

    TEST(SetTimeoutRequestTest, parsing) {
      myactuator_rmd::SetTimeoutRequest const request {{0xB3, 0x00, 0x00, 0x00, 0xE8, 0x03, 0x00, 0x00}};
      std::chrono::milliseconds const timeout {request.getTimeout()};
      EXPECT_EQ(timeout.count(), 1000);
    }

    TEST(SetTorqueRequestTest, parsingPositiveCurrent) {
      myactuator_rmd::SetTorqueRequest const request ({0xA1, 0x00, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00});
      auto const current {request.getTorqueCurrent()};
      EXPECT_NEAR(current, 1.0f, 0.1f);
    }

    TEST(SetTorqueRequestTest, parsingNegativeCurrent) {
      myactuator_rmd::SetTorqueRequest const request ({0xA1, 0x00, 0x00, 0x00, 0x9C, 0xFF, 0x00, 0x00});
      auto const current {request.getTorqueCurrent()};
      EXPECT_NEAR(current, -1.0f, 0.1f);
    }

    TEST(SetTorqueRequestTest, clampsWireRangeAndSanitizesNonFiniteCurrent) {
      float const nan_val {std::numeric_limits<float>::quiet_NaN()};
      float const inf_val {std::numeric_limits<float>::infinity()};

      EXPECT_FLOAT_EQ(myactuator_rmd::SetTorqueRequest{nan_val}.getTorqueCurrent(), 0.0F);
      EXPECT_FLOAT_EQ(myactuator_rmd::SetTorqueRequest{inf_val}.getTorqueCurrent(), 0.0F);
      EXPECT_FLOAT_EQ(myactuator_rmd::SetTorqueRequest{-inf_val}.getTorqueCurrent(), 0.0F);

      myactuator_rmd::SetTorqueRequest const pos_saturated {500.0F};
      EXPECT_NEAR(pos_saturated.getTorqueCurrent(), 327.67F, 1e-3F);
      EXPECT_EQ(pos_saturated.getData()[4], 0xFF);
      EXPECT_EQ(pos_saturated.getData()[5], 0x7F);

      myactuator_rmd::SetTorqueRequest const neg_saturated {-500.0F};
      EXPECT_NEAR(neg_saturated.getTorqueCurrent(), -327.68F, 1e-3F);
      EXPECT_EQ(neg_saturated.getData()[4], 0x00);
      EXPECT_EQ(neg_saturated.getData()[5], 0x80);
    }

    namespace {
      class FakeDriver final: public myactuator_rmd::Driver {
        public:
          void addId(std::uint32_t const actuator_id) override {
            added_ids.push_back(actuator_id);
          }

          void send(myactuator_rmd::Message const& msg, std::uint32_t const /*actuator_id*/) override {
            sent_frames.push_back(msg.getData());
          }

          std::array<std::uint8_t,8> sendRecv(myactuator_rmd::Message const& request,
                                              std::uint32_t const /*actuator_id*/) override {
            sent_frames.push_back(request.getData());
            return canned_reply;
          }

          std::array<std::uint8_t,8> recv(std::uint32_t const /*actuator_id*/) override {
            auto const frame {rx_queue.front()};
            rx_queue.pop_front();
            return frame;
          }

          void flushReceiveBuffer() override {
            ++flush_count;
            rx_queue.clear();
          }

          float lastSentTorqueCurrent() const {
            myactuator_rmd::SetTorqueRequest const decoded {sent_frames.back()};
            return decoded.getTorqueCurrent();
          }

          std::vector<std::uint32_t> added_ids {};
          std::vector<std::array<std::uint8_t,8>> sent_frames {};
          std::deque<std::array<std::uint8_t,8>> rx_queue {};
          std::array<std::uint8_t,8> canned_reply {{0xA1, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
          int flush_count {0};
      };
    }

    TEST(ActuatorInterfaceTorqueTest, sendTorqueSetpointAsyncClampsAndFailsSafe) {
      FakeDriver driver {};
      myactuator_rmd::ActuatorInterface actuator {driver, 1U};
      float const nan_val {std::numeric_limits<float>::quiet_NaN()};
      float const inf_val {std::numeric_limits<float>::infinity()};

      // Nominal conversion and max_current clamp
      actuator.sendTorqueSetpointAsync(6.90F, 3.45F, 15.0F);
      EXPECT_NEAR(driver.lastSentTorqueCurrent(), 2.0F, 1e-3F);

      actuator.sendTorqueSetpointAsync(100.0F, 3.45F, 15.0F);
      EXPECT_NEAR(driver.lastSentTorqueCurrent(), 15.0F, 1e-3F);

      actuator.sendTorqueSetpointAsync(-100.0F, 3.45F, 15.0F);
      EXPECT_NEAR(driver.lastSentTorqueCurrent(), -15.0F, 1e-3F);

      // Non-finite max_current (NaN, +/-Inf) must NOT bypass clamp; fail safe to 0 A
      actuator.sendTorqueSetpointAsync(10.0F, 2.0F, nan_val);
      EXPECT_FLOAT_EQ(driver.lastSentTorqueCurrent(), 0.0F);

      actuator.sendTorqueSetpointAsync(10.0F, 2.0F, inf_val);
      EXPECT_FLOAT_EQ(driver.lastSentTorqueCurrent(), 0.0F);

      actuator.sendTorqueSetpointAsync(10.0F, 2.0F, -inf_val);
      EXPECT_FLOAT_EQ(driver.lastSentTorqueCurrent(), 0.0F);

      // Non-finite or non-positive torque_constant must fail safe to 0 A (never invert sign)
      actuator.sendTorqueSetpointAsync(10.0F, 0.0F, 15.0F);
      EXPECT_FLOAT_EQ(driver.lastSentTorqueCurrent(), 0.0F);

      actuator.sendTorqueSetpointAsync(10.0F, -3.45F, 15.0F);
      EXPECT_FLOAT_EQ(driver.lastSentTorqueCurrent(), 0.0F);

      actuator.sendTorqueSetpointAsync(10.0F, nan_val, 15.0F);
      EXPECT_FLOAT_EQ(driver.lastSentTorqueCurrent(), 0.0F);

      actuator.sendTorqueSetpointAsync(10.0F, inf_val, 15.0F);
      EXPECT_FLOAT_EQ(driver.lastSentTorqueCurrent(), 0.0F);

      // Non-finite torque must fail safe to 0 A
      actuator.sendTorqueSetpointAsync(nan_val, 3.45F, 15.0F);
      EXPECT_FLOAT_EQ(driver.lastSentTorqueCurrent(), 0.0F);

      actuator.sendTorqueSetpointAsync(inf_val, 3.45F, 15.0F);
      EXPECT_FLOAT_EQ(driver.lastSentTorqueCurrent(), 0.0F);

      // Wire-range clamp [-327.68, 327.67] A holds even when max_current <= 0 or > 327.67
      actuator.sendTorqueSetpointAsync(1000.0F, 1.0F, 0.0F);
      EXPECT_NEAR(driver.lastSentTorqueCurrent(), 327.67F, 1e-3F);

      actuator.sendTorqueSetpointAsync(-1000.0F, 1.0F, 0.0F);
      EXPECT_NEAR(driver.lastSentTorqueCurrent(), -327.68F, 1e-3F);

      actuator.sendTorqueSetpointAsync(1000.0F, 1.0F, 500.0F);
      EXPECT_NEAR(driver.lastSentTorqueCurrent(), 327.67F, 1e-3F);
    }

    TEST(ActuatorInterfaceTorqueTest, sendTorqueSetpointGuardsTorqueConstantAndWireRange) {
      FakeDriver driver {};
      myactuator_rmd::ActuatorInterface actuator {driver, 1U};
      float const nan_val {std::numeric_limits<float>::quiet_NaN()};

      (void)actuator.sendTorqueSetpoint(10.0F, -2.5F);
      EXPECT_FLOAT_EQ(driver.lastSentTorqueCurrent(), 0.0F);

      (void)actuator.sendTorqueSetpoint(10.0F, 0.0F);
      EXPECT_FLOAT_EQ(driver.lastSentTorqueCurrent(), 0.0F);

      (void)actuator.sendTorqueSetpoint(10.0F, nan_val);
      EXPECT_FLOAT_EQ(driver.lastSentTorqueCurrent(), 0.0F);

      (void)actuator.sendTorqueSetpoint(900.0F, 1.0F);
      EXPECT_NEAR(driver.lastSentTorqueCurrent(), 327.67F, 1e-3F);

      (void)actuator.sendTorqueSetpoint(-900.0F, 1.0F);
      EXPECT_NEAR(driver.lastSentTorqueCurrent(), -327.68F, 1e-3F);
    }

    TEST(ActuatorInterfaceTorqueTest, recvTorqueAndAngleAndFlushReceiveBuffer) {
      FakeDriver driver {};
      myactuator_rmd::ActuatorInterface actuator {driver, 1U};

      // Out-of-order replies (0x92 before 0xA1) are dispatched cleanly
      driver.rx_queue.push_back({0x92, 0x00, 0x00, 0x00, 0xA0, 0x8C, 0x00, 0x00});
      driver.rx_queue.push_back({0xA1, 0x32, 0x64, 0x00, 0xF4, 0x01, 0x2D, 0x00});
      auto const result {actuator.recvTorqueAndAngle()};
      EXPECT_NEAR(result.angle, 360.0F, 0.05F);
      EXPECT_NEAR(result.feedback.current, 1.0F, 0.05F);

      // Unexpected reply command byte throws ProtocolException and flush clears stragglers
      driver.rx_queue.push_back({0xB5, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
      driver.rx_queue.push_back({0x92, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
      EXPECT_THROW((void)actuator.recvTorqueAndAngle(), myactuator_rmd::ProtocolException);
      EXPECT_EQ(driver.rx_queue.size(), 1U);
      actuator.flushReceiveBuffer();
      EXPECT_EQ(driver.flush_count, 1);
      EXPECT_TRUE(driver.rx_queue.empty());
    }

    TEST(SetVelocityRequestTest, parsingPositiveVelocity) {
      myactuator_rmd::SetVelocityRequest const request ({0xA2, 0x00, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00});
      auto const speed {request.getSpeed()};
      EXPECT_NEAR(speed, 100.0f, 0.1f);
    }

    TEST(SetVelocityRequestTest, parsingNegativeVelocity) {
      myactuator_rmd::SetVelocityRequest const request ({0xA2, 0x00, 0x00, 0x00, 0xF0, 0xD8, 0xFF, 0xFF});
      auto const speed {request.getSpeed()};
      EXPECT_NEAR(speed, -100.0f, 0.1f);
    }

  }
}
