#include "myactuator_rmd/actuator_interface.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <ios>
#include <sstream>
#include <string>

#include "myactuator_rmd/actuator_state/can_baud_rate.hpp"
#include "myactuator_rmd/actuator_state/control_mode.hpp"
#include "myactuator_rmd/actuator_state/feedback.hpp"
#include "myactuator_rmd/actuator_state/gains.hpp"
#include "myactuator_rmd/actuator_state/motor_status_1.hpp"
#include "myactuator_rmd/actuator_state/motor_status_2.hpp"
#include "myactuator_rmd/actuator_state/motor_status_3.hpp"
#include "myactuator_rmd/driver/driver.hpp"
#include "myactuator_rmd/protocol/requests.hpp"
#include "myactuator_rmd/protocol/responses.hpp"
#include "myactuator_rmd/exceptions.hpp"


namespace myactuator_rmd {

  namespace {
    // 0xA1 (TORQUE_CLOSED_LOOP_CONTROL) encodes target iq as signed int16_t at
    // 0.01 A/LSB -> [-32768, 32767] LSB = [-327.68, 327.67] A.
    constexpr float MIN_TORQUE_CURRENT_A {-327.68F};
    constexpr float MAX_TORQUE_CURRENT_A {327.67F};
  }

  namespace motion_mode {
    ActuatorInterface::ActuatorInterface(Driver& driver, std::uint32_t const actuator_id)
    : driver_{driver}, actuator_id_{actuator_id} {
      driver.addId(actuator_id); // Make the actuator listen to the responses
      return;
    }
    
    // Please double check the data types, I did not check in detail if the following types make sense
    MotionModeControlResponse ActuatorInterface::motionModeControl(float const p_des, float const v_des, std::uint16_t const kp, std::uint16_t const kd, float const t_ff) {
      MotionModeControlRequest const request {p_des, v_des, kp, kd, t_ff};
      MotionModeControlResponse const response {driver_.sendRecv(request, actuator_id_)};
      return response;
    }

    void ActuatorInterface::sendMotionModeControl(float const p_des, float const v_des, std::uint16_t const kp, std::uint16_t const kd, float const t_ff) {
      MotionModeControlRequest const request {p_des, v_des, kp, kd, t_ff};
      driver_.send(request, actuator_id_);
    }

    MotionModeControlResponse ActuatorInterface::recvMotionModeControl() {
      MotionModeControlResponse const response {driver_.recv(actuator_id_)};
      return response;
    }
  }

  ActuatorInterface::ActuatorInterface(Driver& driver, std::uint32_t const actuator_id)
  : driver_{driver}, actuator_id_{actuator_id} {
    driver.addId(actuator_id); // Make the actuator listen to the responses
    return;
  }

  std::int32_t ActuatorInterface::getAcceleration() {
    GetAccelerationRequest const request {};
    GetAccelerationResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getAcceleration();
  }

  std::uint16_t ActuatorInterface::getCanId() {
    GetCanIdRequest const request {};
    GetCanIdResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getCanId();
  }

  Gains ActuatorInterface::getControllerGains() {
    GetControllerGainsRequest const request {};
    GetControllerGainsResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getGains();
  }

  ControlMode ActuatorInterface::getControlMode() {
    GetControlModeRequest const request {};
    GetControlModeResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getMode();
  }

  std::string ActuatorInterface::getMotorModel() {
    GetMotorModelRequest const request {};
    GetMotorModelResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getModel();
  }

  float ActuatorInterface::getMotorPower() {
    GetMotorPowerRequest const request {};
    GetMotorPowerResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getPower();
  }

  MotorStatus1 ActuatorInterface::getMotorStatus1() {
    GetMotorStatus1Request const request {};
    GetMotorStatus1Response const response {driver_.sendRecv(request, actuator_id_)};
    return response.getStatus();
  }

  MotorStatus2 ActuatorInterface::getMotorStatus2() {
    GetMotorStatus2Request const request {};
    GetMotorStatus2Response const response {driver_.sendRecv(request, actuator_id_)};
    return response.getStatus();
  }

  MotorStatus3 ActuatorInterface::getMotorStatus3() {
    GetMotorStatus3Request const request {};
    GetMotorStatus3Response const response {driver_.sendRecv(request, actuator_id_)};
    return response.getStatus();
  }

  float ActuatorInterface::getMultiTurnAngle() {
    GetMultiTurnAngleRequest const request {};
    GetMultiTurnAngleResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getAngle();
  }

  void ActuatorInterface::sendGetMultiTurnAngle() {
    GetMultiTurnAngleRequest const request {};
    driver_.send(request, actuator_id_);
  }

  float ActuatorInterface::recvGetMultiTurnAngle() {
    GetMultiTurnAngleResponse const response {driver_.recv(actuator_id_)};
    return response.getAngle();
  }

  std::int32_t ActuatorInterface::getMultiTurnEncoderPosition() {
    GetMultiTurnEncoderPositionRequest const request {};
    GetMultiTurnEncoderPositionResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getPosition();
  }

  void ActuatorInterface::sendGetMultiTurnEncoderPosition() {
    GetMultiTurnEncoderPositionRequest const request {};
    driver_.send(request, actuator_id_);
  }

  std::int32_t ActuatorInterface::getMultiTurnEncoderOriginalPosition() {
    GetMultiTurnEncoderOriginalPositionRequest const request {};
    GetMultiTurnEncoderOriginalPositionResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getPosition();
  }

  std::int32_t ActuatorInterface::getMultiTurnEncoderZeroOffset() {
    GetMultiTurnEncoderZeroOffsetRequest const request {};
    GetMultiTurnEncoderZeroOffsetResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getPosition();
  }

  std::chrono::milliseconds ActuatorInterface::getRuntime() {
    GetSystemRuntimeRequest const request {};
    GetSystemRuntimeResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getRuntime();
  }

  float ActuatorInterface::getSingleTurnAngle() {
    GetSingleTurnAngleRequest const request {};
    GetSingleTurnAngleResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getAngle();
  }

  std::int16_t ActuatorInterface::getSingleTurnEncoderPosition() {
    GetSingleTurnEncoderPositionRequest const request {};
    GetSingleTurnEncoderPositionResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getPosition();
  }

  std::uint32_t ActuatorInterface::getVersionDate() {
    GetVersionDateRequest const request {};
    GetVersionDateResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getVersion();
  }

  void ActuatorInterface::lockBrake() {
    LockBrakeRequest const request {};
    [[maybe_unused]] LockBrakeResponse const response {driver_.sendRecv(request, actuator_id_)};
    return;
  }

  void ActuatorInterface::releaseBrake() {
    ReleaseBrakeRequest const request {};
    [[maybe_unused]] ReleaseBrakeResponse const response {driver_.sendRecv(request, actuator_id_)};
    return;
  }

  void ActuatorInterface::reset() {
    ResetRequest const request {};
    driver_.send(request, actuator_id_);
    return;
  }

  Feedback ActuatorInterface::sendCurrentSetpoint(float const current) {
    float const safe_current {std::isfinite(current)
      ? std::clamp(current, MIN_TORQUE_CURRENT_A, MAX_TORQUE_CURRENT_A)
      : 0.0F};
    SetTorqueRequest const request {safe_current};
    SetTorqueResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getStatus();
  }

  Feedback ActuatorInterface::sendPositionAbsoluteSetpoint(float const position, float const max_speed) {
    SetPositionAbsoluteRequest const request {position, max_speed};
    SetPositionAbsoluteResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getStatus();
  }

  Feedback ActuatorInterface::sendTorqueSetpoint(float const torque, float const torque_constant) {
    float current {0.0F};
    if (std::isfinite(torque) && std::isfinite(torque_constant) && (torque_constant > 0.0F)) {
      current = torque / torque_constant;
      if (!std::isfinite(current)) {
        current = 0.0F;
      }
    }
    current = std::clamp(current, MIN_TORQUE_CURRENT_A, MAX_TORQUE_CURRENT_A);
    return sendCurrentSetpoint(current);
  }

  void ActuatorInterface::sendTorqueSetpointAsync(float const torque, float const torque_constant,
                                                  float const max_current) {
    // Nm -> A via the motor torque constant, then apply the per-actuator current
    // clamp: the primary, kt-independent hard safety guard (ADR 0008). Clamping
    // here, after the conversion and before the 0xA1 frame is built, single-sources
    // the current limit in the hardware layer.
    // Fail safe to 0 A if torque, torque_constant (must also be > 0), or
    // max_current is non-finite (NaN > 0.0f is false and would bypass the clamp,
    // and negative torque_constant would invert current into runaway).
    float current {0.0F};
    if (std::isfinite(torque) &&
        std::isfinite(torque_constant) && (torque_constant > 0.0F) &&
        std::isfinite(max_current)) {
      current = torque / torque_constant;
      if (!std::isfinite(current)) {
        current = 0.0F;
      }
      if (max_current > 0.0F) {
        current = std::clamp(current, -max_current, max_current);
      }
    }
    // Unconditionally clamp to the 0xA1 int16_t wire range [-327.68, 327.67] A so
    // float-to-int16_t encoding (current / 0.01f) can never overflow or sign-wrap
    // when max_current <= 0 or max_current > 327.67.
    current = std::clamp(current, MIN_TORQUE_CURRENT_A, MAX_TORQUE_CURRENT_A);
    SetTorqueRequest const request {current};
    driver_.send(request, actuator_id_);
    return;
  }

  TorqueAngleFeedback ActuatorInterface::recvTorqueAndAngle() {
    return recvTorqueAndAngle(131072.0);
  }

  TorqueAngleFeedback ActuatorInterface::recvTorqueAndAngle(double const encoder_counts_per_rev) {
    TorqueAngleFeedback result {};
    bool got_torque {false};
    bool got_angle {false};
    double const cpr {
      (std::isfinite(encoder_counts_per_rev) && (encoder_counts_per_rev > 0.0)) ?
      encoder_counts_per_rev :
      131072.0};
    // Both replies (0xA1 torque-closed-loop and 0x92 multi-turn angle OR 0x60
    // multi-turn encoder counts) arrive on the same response id (0x240+id). Read
    // exactly two frames and dispatch each by its echoed command byte so the
    // actuator may answer in either order.
    for (int i = 0; i < 2; ++i) {
      std::array<std::uint8_t,8> const raw {driver_.recv(actuator_id_)};
      switch (raw[0]) {
        case static_cast<std::uint8_t>(CommandType::TORQUE_CLOSED_LOOP_CONTROL): {
          SetTorqueResponse const response {raw};
          result.feedback = response.getStatus();
          got_torque = true;
          break;
        }
        case static_cast<std::uint8_t>(CommandType::READ_MULTI_TURN_ANGLE): {
          GetMultiTurnAngleResponse const response {raw};
          result.angle = response.getAngle();
          result.angle_deg = static_cast<double>(result.angle);
          got_angle = true;
          break;
        }
        case static_cast<std::uint8_t>(CommandType::READ_MULTI_TURN_ENCODER_POSITION): {
          GetMultiTurnEncoderPositionResponse const response {raw};
          result.angle_deg = static_cast<double>(response.getPosition()) * (360.0 / cpr);
          result.angle = static_cast<float>(result.angle_deg);
          got_angle = true;
          break;
        }
        default: {
          std::stringstream ss {};
          ss << "Unexpected command byte 0x" << std::hex << std::setfill('0') << std::setw(2)
             << static_cast<unsigned>(raw[0]) << " in pipelined host-torque reply";
          throw ProtocolException(ss.str());
        }
      }
    }
    if (!got_torque || !got_angle) {
      throw ProtocolException("Pipelined host-torque exchange did not yield both a torque (0xA1) and an angle (0x92/0x60) reply");
    }
    return result;
  }

  void ActuatorInterface::flushReceiveBuffer() {
    driver_.flushReceiveBuffer();
    return;
  }

  Feedback ActuatorInterface::sendVelocitySetpoint(float const speed) {
    SetVelocityRequest const request {speed};
    SetVelocityResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getStatus();
  }

  void ActuatorInterface::setAcceleration(std::uint32_t const acceleration, AccelerationType const mode) {
    SetAccelerationRequest const request {acceleration, mode};
    [[maybe_unused]] SetAccelerationResponse const response {driver_.sendRecv(request, actuator_id_)};
    return;
  }

  void ActuatorInterface::setCanId(std::uint16_t const can_id) {
    SetCanIdRequest const request {can_id};
    [[maybe_unused]] SetCanIdResponse const response {driver_.sendRecv(request, actuator_id_)};
    return;
  }

  std::int32_t ActuatorInterface::setCurrentPositionAsEncoderZero() {
    SetCurrentPositionAsEncoderZeroRequest const request {};
    SetCurrentPositionAsEncoderZeroResponse const response {driver_.sendRecv(request, actuator_id_)};
    return response.getEncoderZero();
  }

  void ActuatorInterface::setEncoderZero(std::int32_t const encoder_offset) {
    SetEncoderZeroRequest const request {encoder_offset};
    [[maybe_unused]] SetEncoderZeroResponse const response {driver_.sendRecv(request, actuator_id_)};
    return;
  }

  void ActuatorInterface::setCanBaudRate(CanBaudRate const baud_rate) {
    SetCanBaudRateRequest const request {baud_rate};
    driver_.send(request, actuator_id_);
    return;
  }

  Gains ActuatorInterface::setControllerGains(Gains const& gains, bool const is_persistent) {
    if (is_persistent) {
      SetControllerGainsPersistentlyRequest const request {gains};
      SetControllerGainsPersistentlyResponse const response {driver_.sendRecv(request, actuator_id_)};
      return response.getGains();
    } else {
      SetControllerGainsRequest const request {gains};
      SetControllerGainsResponse const response {driver_.sendRecv(request, actuator_id_)};
      return response.getGains();
    }
  }

  void ActuatorInterface::setTimeout(std::chrono::milliseconds const& timeout) {
    SetTimeoutRequest const request {timeout};
    [[maybe_unused]] SetTimeoutResponse const response {driver_.sendRecv(request, actuator_id_)};
    return;
  }

  void ActuatorInterface::shutdownMotor() {
    ShutdownMotorRequest const request {};
    [[maybe_unused]] ShutdownMotorResponse const response {driver_.sendRecv(request, actuator_id_)};
    return;
  }

  void ActuatorInterface::stopMotor() {
    StopMotorRequest const request {};
    [[maybe_unused]] StopMotorResponse const response {driver_.sendRecv(request, actuator_id_)};
    return;
  }

}
