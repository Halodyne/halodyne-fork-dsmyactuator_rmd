/**
 * \file actuator_interface.hpp
 * \mainpage
 *    Contains the interface to a single actuator
 * \author
 *    Tobit Flatscher (github.com/2b-t)
*/

#ifndef MYACTUATOR_RMD__ACTUATOR_INTERFACE
#define MYACTUATOR_RMD__ACTUATOR_INTERFACE
#pragma once

#include <chrono>
#include <cstdint>
#include <string>

#include "myactuator_rmd/actuator_state/acceleration_type.hpp"
#include "myactuator_rmd/actuator_state/can_baud_rate.hpp"
#include "myactuator_rmd/actuator_state/control_mode.hpp"
#include "myactuator_rmd/actuator_state/feedback.hpp"
#include "myactuator_rmd/actuator_state/gains.hpp"
#include "myactuator_rmd/actuator_state/motor_status_1.hpp"
#include "myactuator_rmd/actuator_state/motor_status_2.hpp"
#include "myactuator_rmd/actuator_state/motor_status_3.hpp"
#include "myactuator_rmd/driver/driver.hpp"
#include "myactuator_rmd/protocol/responses.hpp"


namespace myactuator_rmd {
  namespace motion_mode {
    class ActuatorInterface {
      public:
        ActuatorInterface(Driver& driver, std::uint32_t const actuator_id);

        MotionModeControlResponse motionModeControl(float const p_des, float const v_des, std::uint16_t const kp, std::uint16_t const kd, float const t_ff);

        /**\fn sendMotionModeControl
         * \brief
         *    Send a motion mode control command without waiting for the response.
         *    Call recvMotionModeControl() afterwards to get the response.
        */
        void sendMotionModeControl(float const p_des, float const v_des, std::uint16_t const kp, std::uint16_t const kd, float const t_ff);

        /**\fn recvMotionModeControl
         * \brief
         *    Wait for and return the response to a previously sent motion mode control command.
        */
        [[nodiscard]]
        MotionModeControlResponse recvMotionModeControl();

      protected:
        Driver& driver_;
        std::uint32_t actuator_id_;
    };
  }

  /**\struct TorqueAngleFeedback
   * \brief
   *    Combined result of the pipelined host-torque exchange: the closed-loop
   *    torque feedback (from the 0xA1 reply) together with the fine multi-turn
   *    angle (from the 0x92 or 0x60 reply). Returned by recvTorqueAndAngle().
  */
  struct TorqueAngleFeedback {
    Feedback feedback {};   // MotorStatus2 feedback from the 0xA1 torque reply
    float angle {0.0F};     // fine multi-turn angle in degree (float32 compatibility)
    double angle_deg {0.0}; // full double-precision multi-turn angle in degree (0x92 or 0x60)
  };

  /**\class ActuatorInterface
   * \brief
   *    Actuator for commanding the MyActuator RMD actuator series
  */
  class ActuatorInterface {
    public:
      /**\fn ActuatorInterface
       * \brief
       *    Class constructor
       * 
       * \param[in] driver
       *    The driver communicating over the network interface
       * \param[in] actuator_id
       *    The actuator id [1, 32]
      */
      ActuatorInterface(Driver& driver, std::uint32_t const actuator_id);
      ActuatorInterface() = delete;
      ActuatorInterface(ActuatorInterface const&) = default;
      ActuatorInterface& operator = (ActuatorInterface const&) = default;
      ActuatorInterface(ActuatorInterface&&) = default;
      ActuatorInterface& operator = (ActuatorInterface&&) = default;

      /**\fn getAcceleration
       * \brief
       *    Reads the current acceleration
       * 
       * \return
       *    The current acceleration in dps with a resolution of 1 dps
      */
      [[nodiscard]]
      std::int32_t getAcceleration();

      /**\fn getCanId
       * \brief
       *    Get the CAN ID of the device
       * 
       * \return
       *    The CAN ID of the device starting at 0x240
      */
      [[nodiscard]]
      std::uint16_t getCanId();

      /**\fn getControllerGains
       * \brief
       *    Reads the currently used controller gains
       * 
       * \return
       *    The currently used controller gains for current, speed and position as unsigned 8-bit integers
      */
      [[nodiscard]]
      Gains getControllerGains();

      /**\fn getControlMode
       * \brief
       *    Reads the currently used control mode
       * 
       * \return
       *    The currently used control mode
      */
      [[nodiscard]]
      ControlMode getControlMode();

      /**\fn getMotorModel
       * \brief
       *    Reads the motor model currently in use by the actuator
       * 
       * \return
       *    The motor model string currently in use by the actuator, e.g. 'X8S2V10'
      */
      [[nodiscard]]
      std::string getMotorModel();

      /**\fn getMotorPower
       * \brief
       *    Reads the current motor power consumption in Watt
       * 
       * \return
       *    The current motor power consumption in Watt with a resolution of 0.1
      */
      [[nodiscard]]
      float getMotorPower();

      /**\fn getMotorStatus1
       * \brief
       *    Reads the motor status 1
       * 
       * \return
       *    The motor status 1 containing temperature, voltage and error codes
      */
      [[nodiscard]]
      MotorStatus1 getMotorStatus1();

      /**\fn getMotorStatus2
       * \brief
       *    Reads the motor status 2
       * 
       * \return
       *    The motor status 2 containing current, speed and position
      */
      [[nodiscard]]
      MotorStatus2 getMotorStatus2();

      /**\fn getMotorStatus3
       * \brief
       *    Reads the motor status 3
       * 
       * \return
       *    The motor status 3 containing detailed current information
      */
      [[nodiscard]]
      MotorStatus3 getMotorStatus3();

      /**\fn getMultiTurnAngle
       * \brief
       *    Read the multi-turn angle
       *
       * \return
       *    The current multi-turn angle with a resolution of 0.01 deg
      */
      [[nodiscard]]
      float getMultiTurnAngle();

      /**\fn sendGetMultiTurnAngle
       * \brief
       *    Send a multi-turn angle request without waiting for the response.
       *    Call recvGetMultiTurnAngle() afterwards to get the response.
      */
      void sendGetMultiTurnAngle();

      /**\fn recvGetMultiTurnAngle
       * \brief
       *    Wait for and return the response to a previously sent multi-turn angle request.
       *
       * \return
       *    The current multi-turn angle with a resolution of 0.01 deg
      */
      [[nodiscard]]
      float recvGetMultiTurnAngle();

      /**\fn getMultiTurnEncoderPosition
       * \brief
       *    Read the multi-turn encoder position subtracted by the encoder multi-turn zero offset
       * 
       * \return
       *    The multi-turn encoder position
      */
      [[nodiscard]]
      std::int32_t getMultiTurnEncoderPosition();

      /**\fn sendGetMultiTurnEncoderPosition
       * \brief
       *    Send a multi-turn encoder position (0x60) request without waiting for
       *    the response. Pair with sendTorqueSetpointAsync() and recvTorqueAndAngle().
      */
      void sendGetMultiTurnEncoderPosition();

      /**\fn getMultiTurnEncoderOriginalPosition
       * \brief
       *    Read the raw multi-turn encoder position without taking into consideration the multi-turn zero offset
       * 
       * \return
       *    The multi-turn encoder position
      */
      [[nodiscard]]
      std::int32_t getMultiTurnEncoderOriginalPosition();

      /**\fn getMultiTurnEncoderZeroOffset
       * \brief
       *    Read the multi-turn encoder zero offset
       * 
       * \return
       *    The multi-turn encoder zero offset
      */
      [[nodiscard]]
      std::int32_t getMultiTurnEncoderZeroOffset();

      /**\fn getRuntime
       * \brief
       *    Reads the uptime of the actuator in milliseconds
       * 
       * \return
       *    The uptime of the actuator in milliseconds
      */
      [[nodiscard]]
      std::chrono::milliseconds getRuntime();

      /**\fn getSingleTurnAngle
       * \brief
       *    Read the single-turn angle
       * \warning
       *    This does not seem to give correct values with my X8-PRO V2 actuator!
       * 
       * \return
       *    The current single-turn angle with a resolution of 0.01 deg
      */
      [[nodiscard]]
      float getSingleTurnAngle();

      /**\fn getSingleTurnEncoderPosition
       * \brief
       *    Read the single-turn encoder position
       * 
       * \return
       *    The single-turn encoder position
      */
      [[nodiscard]]
      std::int16_t getSingleTurnEncoderPosition();

      /**\fn getVersionDate
       * \brief
       *    Reads the version date of the actuator firmware
       * 
       * \return
       *    The version date of the firmware on the actuator, e.g. '20220206'
      */
      [[nodiscard]]
      std::uint32_t getVersionDate();

      /**\fn lockBrake
       * \brief
       *    Close the holding brake. The motor won't be able to turn anymore.
      */
      void lockBrake();

      /**\fn releaseBrake
       * \brief
       *    Open the holding brake leaving the motor in a movable state
      */
      void releaseBrake();

      /**\fn reset
       * \brief
       *    Reset the actuator
      */
      void reset();

      /**\fn sendCurrentSetpoint
       * \brief
       *    Send a current set-point to the actuator
       *
       * \param[in] current
       *    The current set-point in Ampere
       * \return
       *    Feedback control message containing actuator position, velocity, torque and temperature
      */
      Feedback sendCurrentSetpoint(float const current);

      /**\fn sendPositionAbsoluteSetpoint
       * \brief
       *    Send an absolute position set-point to the actuator additionally specifying a maximum velocity
       *
       * \param[in] position
       *    The position set-point in degree
       * \param[in] max_speed
       *    The maximum speed for the motion in degree per second
       * \return
       *    Feedback control message containing actuator position, velocity, torque and temperature
      */
      Feedback sendPositionAbsoluteSetpoint(float const position, float const max_speed = 500.0);

      /**\fn sendTorqueSetpoint
       * \brief
       *    Send a torque set-point to the actuator by setting the current.
       *    Non-finite torque, non-finite or non-positive torque_constant fails
       *    safe to 0 A, and the converted current is clamped to the 0xA1 int16_t
       *    wire range [-327.68, 327.67] A.
       *
       * \param[in] torque
       *    The desired torque in [Nm]
       * \param[in] torque_constant
       *    The motor's torque constant [Nm/A] (> 0, finite), depends on the model of the motor, refer to
       *    actuator_constants.hpp for the torque constant of your actuator
       * \return
       *    Feedback control message containing actuator position, velocity, torque and temperature
      */
      Feedback sendTorqueSetpoint(float const torque, float const torque_constant);

      /**\fn sendTorqueSetpointAsync
       * \brief
       *    Send a torque set-point (0xA1 torque-closed-loop) to the actuator by
       *    setting the current, WITHOUT waiting for the response. Pair this with
       *    sendGetMultiTurnAngle() and a single recvTorqueAndAngle() to run the
       *    host-torque loop pipelined (send-send / recv-recv), mirroring the
       *    motion-mode branch.
       *
       * \param[in] torque
       *    The desired torque in [Nm] (non-finite fails safe to 0 A)
       * \param[in] torque_constant
       *    The motor's torque constant [Nm/A] (non-finite or <= 0 fails safe to 0 A)
       * \param[in] max_current
       *    Per-actuator current clamp [A], applied to the converted current
       *    (torque/torque_constant) before the 0xA1 frame is built. This is the
       *    primary, kt-independent hard safety guard (ADR 0008). Non-finite fails
       *    safe to 0 A; finite <= 0 disables the user limit while retaining the
       *    0xA1 int16_t wire-range clamp [-327.68, 327.67] A.
      */
      void sendTorqueSetpointAsync(float const torque, float const torque_constant,
                                   float const max_current);

      /**\fn recvTorqueAndAngle
       * \brief
       *    Collect the two replies produced by a pipelined host-torque exchange
       *    (a prior sendTorqueSetpointAsync() followed by sendGetMultiTurnAngle()).
       *    Both replies arrive on the same response CAN id (0x240+id), so the two
       *    frames are read and dispatched by the echoed command byte, making the
       *    call independent of the order in which the actuator answers.
       *
       * \return
       *    The torque feedback (0xA1) and the fine multi-turn angle in degree (0x92)
       * \throws
       *    ProtocolException if a reply carries an unexpected command byte, or if
       *    either the torque or the angle reply is missing (e.g. a dropped frame)
      */
      [[nodiscard]]
      TorqueAngleFeedback recvTorqueAndAngle();

      [[nodiscard]]
      TorqueAngleFeedback recvTorqueAndAngle(double const encoder_counts_per_rev);

      /**\fn flushReceiveBuffer
       * \brief
       *    Drain any frames lingering in the driver's receive buffer (thin
       *    passthrough to the driver). Used on error recovery so a late/stale
       *    reply left in the buffer after a recv timeout is not paired with a
       *    fresh command on the next pipelined host-torque cycle.
      */
      void flushReceiveBuffer();

      /**\fn sendVelocitySetpoint
       * \brief
       *    Send a velocity set-point to the actuator
       *
       * \param[in] speed
       *    The speed set-point in degree per second
       * \return
       *    Feedback control message containing actuator position, velocity, torque and temperature
      */
      Feedback sendVelocitySetpoint(float const speed);

      /**\fn setAcceleration
       * \brief
       *    Write the acceleration/deceleration for the different modes to RAM and ROM (persistent)
       * 
       * \param[in] acceleration
       *    The desired acceleration/deceleration in dps with a resolution of 1 dps/s [100, 60000]
       *    For continuous motions the acceleration should be set to the value 0, see 
       *    https://github.com/2b-t/myactuator_rmd/issues/10#issuecomment-2195847459
       * \param[in] mode
       *    The mode of the desired acceleration/deceleration to be set
      */
      void setAcceleration(std::uint32_t const acceleration, AccelerationType const mode);

      /**\fn setCanBaudRate
       * \brief
       *    Set the communication Baud rate for CAN bus
       * 
       * \param[in] baud_rate
       *    Communication Baud rate that the actuator should operator with
      */
      void setCanBaudRate(CanBaudRate const baud_rate);

      /**\fn setCanId
       * \brief
       *    Set the CAN ID of the device
       * 
       * \param[in] can_id
       *    The CAN ID of the device in the range [1, 32]
      */
      void setCanId(std::uint16_t const can_id);

      /**\fn setCurrentPositionAsEncoderZero
       * \brief
       *    Set the zero offset (initial position) of the encoder to the current position
       * \warning
       *    Motor has be restarted in order for this to become effective
       * 
       * \return
       *    Current encoder position that was set to be zero
      */
      std::int32_t setCurrentPositionAsEncoderZero();

      /**\fn setEncoderZero
       * \brief
       *    Set the zero offset (initial position) of the encoder to a given value
       * \warning
       *    Motor has be restarted in order for this to become effective
       * 
       * \param[in] encoder_offset
       *    Encoder offset that should be set as zero
      */
      void setEncoderZero(std::int32_t const encoder_offset);

      /**\fn setControllerGains
       * \brief
       *    Write the currently used controller gains either to RAM (not persistent after reboot) or ROM (persistent)
       * 
       * \param[in] gains
       *    The PI-gains for current, speed and position to be set
       * \param[in] is_persistent
       *    Boolean argument signaling whether the controller gains should be persistent after reboot of the actuator or not
       * \return
       *    The currently used controller gains for current, speed and position as unsigned 8-bit integers
      */
      Gains setControllerGains(Gains const& gains, bool const is_persistent = false);

      /**\fn setTimeout
       * \brief
       *    Set the communication interruption protection time setting. The break will be triggered if the communication
       *    is interrupted for longer than the set time. The value 0 disables this feature.
       * 
       * \param[in] timeout
       *    The desired interruption protection time, 0 in case it should be disabled
      */
      void setTimeout(std::chrono::milliseconds const& timeout);

      /**\fn shutdownMotor
       * \brief
       *    Turn off the motor
      */
      void shutdownMotor();

      /**\fn stopMotor
       * \brief
       *    Stop the motor if running closed loop command
      */
      void stopMotor();

    protected:
      Driver& driver_;
      std::uint32_t actuator_id_;
  };

}

#endif // MYACTUATOR_RMD__ACTUATOR_INTERFACE
