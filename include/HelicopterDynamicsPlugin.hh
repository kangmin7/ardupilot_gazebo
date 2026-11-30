/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

// Adapted from the PX4 HelicopterPlugin
// (src/modules/simulation/gz_plugins/helicopter) to be driven by the
// COMMAND controls of the ArduPilotPlugin.

#ifndef HELICOPTERDYNAMICSPLUGIN_HH_
#define HELICOPTERDYNAMICSPLUGIN_HH_

#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/math/Matrix3.hh>
#include <gz/math/Vector2.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace gz {
namespace sim {
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems {

/// \brief Dynamics of a helicopter with one or two collective pitch rotors
/// on a common drive (single rotor or tandem), each with a three servo
/// swash plate.
///
/// Thrust and torque of a rotor scale with the square of the rotor speed and
/// linearly with the collective pitch. The rotor discs follow the cyclic
/// pitch and the body rates as a first order system (flapping). The
/// resulting wrench is applied to the link. A tail rotor is not modelled.
///
/// ## Inputs (gz::msgs::Double, as published by ArduPilotPlugin COMMAND
/// controls)
///
///   `<rotor_speed_topic>` rotor speed [rad/s].
///   Default /model/<model>/rotor_speed
///
///   /model/<model>/servo_<n> swash plate servo angle [rad], three for each
///   rotor in the order the rotors are listed.
///
/// ## System Parameters
///
///   `<link_name>` Link the wrench is applied to, with its origin in the
///   centre of mass. Default base_link.
///
///   `<rotor>` One or two rotors with
///     `<hub_position>` Position of the hub in the link frame [m]
///     `<clockwise>` Turning direction seen from above. Default false.
///     `<joint>` Joint spun for visualisation. Optional.
///
///   `<rotor_speed_max>` Rotor speed of full thrust_max [rad/s]
///
///   `<servo_angle_max>` Servo angle of a fully deflected servo [rad]
///
///   `<servo_angles>` Positions of the three swash plate servos around the
///   rotor shaft [deg], from the front, positive to the right seen from
///   above (as H_SW_H3_SVx_POS). Default -60 60 180 (ArduPilot H3_120).
///
///   `<actuator_time_constant>` First order lag of motor and servos [s]
///
///   `<thrust_max>`, `<torque_max>` Thrust [N] and torque [Nm] of one rotor
///   at full rotor speed and full collective pitch
///
///   `<hub_stiffness>` Hub moment per rotor disc tilt at full rotor speed
///   [Nm/rad]
///
///   `<flap_time_constant>` Rotor flapping time constant [s]
///
///   `<cyclic_max>` Rotor disc tilt at full cyclic [rad]
///
///   `<drag>` Drag per mass along the body axes [1/s]
///
///   `<angular_damping>` First order angular damper [Nms/rad]
class HelicopterDynamicsPlugin :
  public System,
  public ISystemConfigure,
  public ISystemPreUpdate
{
  public: void Configure(const Entity &_entity,
                         const std::shared_ptr<const sdf::Element> &_sdf,
                         EntityComponentManager &_ecm,
                         EventManager &_eventMgr) final;

  public: void PreUpdate(const UpdateInfo &_info,
                         EntityComponentManager &_ecm) final;

  private: static constexpr int kMaxRotors = 2;
  private: static constexpr int kSwashServos = 3;
  /// \brief rotor speed followed by the swash plate servos
  private: static constexpr int kNumActuators = 1 + kMaxRotors * kSwashServos;

  private: struct Rotor
  {
    /// \brief front-right-down [m]
    gz::math::Vector3d hubPosition;
    /// \brief yaw reaction to the torque driving the rotor
    double torqueDirection{1.0};
    Entity joint{kNullEntity};
    /// \brief rotor disc tilt (right, back) [rad]
    gz::math::Vector2d tilt;
  };

  private: static gz::math::Vector3d FlipYZ(const gz::math::Vector3d &_v)
  {
    return {_v.X(), -_v.Y(), -_v.Z()};
  }

  private: gz::transport::Node node;
  private: Link link{kNullEntity};
  private: double mass{0.0};
  private: std::vector<Rotor> rotors;

  /// \brief servos to (collective, pitch cyclic, roll cyclic)
  private: gz::math::Matrix3d servoMixInverse;

  private: std::mutex mutex;
  /// \brief normalised set points, protected by mutex
  private: std::array<double, kNumActuators> actuatorSp{};
  private: std::array<double, kNumActuators> actuators{};

  private: double rotorSpeedMax{73.3};
  private: double servoAngleMax{GZ_PI_4};
  private: double actuatorTimeConstant{0.05};
  private: double thrustMax{14715.0};
  private: double torqueMax{1640.0};
  private: double hubStiffness{8000.0};
  private: double flapTimeConstant{0.068};
  private: double cyclicMax{0.3};
  private: gz::math::Vector3d drag{0.01, 0.06, 2.25};
  private: double angularDamping{420.0};
};

}  // namespace systems
}
}  // namespace sim
}  // namespace gz

#endif  // HELICOPTERDYNAMICSPLUGIN_HH_
