#include "myactuator_rmd/protocol/responses.hpp"

#include <chrono>
#include <cstdint>
#include <string>

#include "myactuator_rmd/actuator_state/error_code.hpp"
#include "myactuator_rmd/actuator_state/feedback.hpp"
#include "myactuator_rmd/actuator_state/motor_status_1.hpp"
#include "myactuator_rmd/actuator_state/motor_status_3.hpp"
#include "myactuator_rmd/exceptions.hpp"


namespace myactuator_rmd {

  namespace motion_mode {
    float MotionModeControlResponse::getPosition() const noexcept {
      // Payload layout (8 bytes):
      // [0] motor_id
      // [1] p[15:8]
      // [2] p[7:0]
      // [3] v[11:4]
      // [4] v[3:0] << 4 | t[11:8]
      // [5] t[7:0]
      // [6] reserved
      // [7] reserved
      std::uint16_t const p_int = (static_cast<std::uint16_t>(data_[1]) << 8) | static_cast<std::uint16_t>(data_[2]);
      // Map unsigned 16-bit [0..65535] to [-12.5, +12.5]
      return (static_cast<float>(p_int) / 65535.0f) * (25.0f) - 12.5f;
    }

    float MotionModeControlResponse::getVelocity() const noexcept {
      std::uint16_t const v_int = static_cast<std::uint16_t>(((static_cast<std::uint16_t>(data_[3]) << 4) | (static_cast<std::uint16_t>(data_[4]) >> 4)) & 0x0FFFu);
      // Map unsigned 12-bit [0..4095] to [-45.0, +45.0]
      return (static_cast<float>(v_int) / 4095.0f) * (90.0f) - 45.0f;
    }

    float MotionModeControlResponse::getTorque() const noexcept {
      std::uint16_t const t_int = static_cast<std::uint16_t>((((data_[4] & 0x0Fu) << 8) | static_cast<std::uint16_t>(data_[5])) & 0x0FFFu);
      // Map unsigned 12-bit [0..4095] to [-24.0, +24.0]
      return (static_cast<float>(t_int) / 4095.0f) * (48.0f) - 24.0f;
    }
  }

  std::uint16_t GetCanIdResponse::getCanId() const noexcept {
    return getAs<std::uint16_t>(6);
  }

  std::int32_t GetAccelerationResponse::getAcceleration() const noexcept {
    auto const acceleration {getAs<std::int32_t>(4)};
    return acceleration;
  }

  std::string GetMotorModelResponse::getModel() const noexcept {
    std::string const model {&data_[1], &data_[1]+7};
    return model;
  }

  float GetMotorPowerResponse::getPower() const noexcept {
    auto const motor_power {static_cast<float>(getAs<std::uint16_t>(6))*0.1f};
    return motor_power;
  }

  MotorStatus1 GetMotorStatus1Response::getStatus() const noexcept {
    auto const temperature {static_cast<int>(getAs<std::int8_t>(1))};
    auto const is_brake_released {static_cast<bool>(getAs<std::uint8_t>(3))};
    auto const voltage {static_cast<float>(getAs<std::uint16_t>(4))*0.1f};
    auto const error_code {static_cast<ErrorCode>(getAs<std::uint16_t>(6))};
    return MotorStatus1{temperature, is_brake_released, voltage, error_code};
  }

  MotorStatus3 GetMotorStatus3Response::getStatus() const noexcept {
    auto const temperature {static_cast<int>(getAs<std::int8_t>(1))};
    auto const current_phase_a {static_cast<float>(getAs<std::int16_t>(2))*0.01f};
    auto const current_phase_b {static_cast<float>(getAs<std::int16_t>(4))*0.01f};
    auto const current_phase_c {static_cast<float>(getAs<std::int16_t>(6))*0.01f};
    return MotorStatus3{temperature, current_phase_a, current_phase_b, current_phase_c};
  }

  float GetMultiTurnAngleResponse::getAngle() const noexcept {
    auto const angle {static_cast<float>(getAs<std::int32_t>(4))*0.01f};
    return angle;
  }

  float GetSingleTurnAngleResponse::getAngle() const noexcept {
    // This does not seem to give the correct results at least with my motor
    auto const angle {static_cast<float>(getAs<std::int16_t>(6))*0.01f};
    return angle;
  }

  std::int16_t GetSingleTurnEncoderPositionResponse::getPosition() const noexcept {
    auto const position {getAs<std::int16_t>(2)};
    return position;
  }

  std::int16_t GetSingleTurnEncoderPositionResponse::getRawPosition() const noexcept {
    auto const position {getAs<std::int16_t>(4)};
    return position;
  }

  std::int16_t GetSingleTurnEncoderPositionResponse::getOffset() const noexcept {
    auto const position {getAs<std::int16_t>(6)};
    return position;
  }

  std::chrono::milliseconds GetSystemRuntimeResponse::getRuntime() const noexcept {
    std::chrono::milliseconds const runtime {getAs<std::uint32_t>(4)};
    return runtime;
  }

  std::uint32_t GetVersionDateResponse::getVersion() const noexcept {
    return getAs<std::uint32_t>(4);
  }

  std::int32_t SetCurrentPositionAsEncoderZeroResponse::getEncoderZero() const noexcept {
    return getAs<std::int32_t>(4);
  }

}
