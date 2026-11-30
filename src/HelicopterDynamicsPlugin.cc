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

#include "HelicopterDynamicsPlugin.hh"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/msgs/double.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/JointVelocityCmd.hh>

namespace gz {
namespace sim {
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems {

using gz::math::Vector2d;
using gz::math::Vector3d;

namespace {
void Spin(EntityComponentManager &_ecm, Entity _joint, double _velocity)
{
  if (_joint != kNullEntity)
  {
    _ecm.SetComponentData<components::JointVelocityCmd>(_joint, {_velocity});
  }
}
}  // namespace

//////////////////////////////////////////////////
void HelicopterDynamicsPlugin::Configure(
    const Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &_ecm,
    EventManager &/*_eventMgr*/)
{
  Model model(_entity);
  if (!model.Valid(_ecm))
  {
    gzerr << "HelicopterDynamicsPlugin should be attached to a model "
          << "entity. Failed to initialize.\n";
    return;
  }

  this->rotorSpeedMax =
      _sdf->Get<double>("rotor_speed_max", this->rotorSpeedMax).first;
  this->servoAngleMax =
      _sdf->Get<double>("servo_angle_max", this->servoAngleMax).first;
  this->actuatorTimeConstant = _sdf->Get<double>(
      "actuator_time_constant", this->actuatorTimeConstant).first;
  this->thrustMax = _sdf->Get<double>("thrust_max", this->thrustMax).first;
  this->torqueMax = _sdf->Get<double>("torque_max", this->torqueMax).first;
  this->hubStiffness =
      _sdf->Get<double>("hub_stiffness", this->hubStiffness).first;
  this->flapTimeConstant =
      _sdf->Get<double>("flap_time_constant", this->flapTimeConstant).first;
  this->cyclicMax = _sdf->Get<double>("cyclic_max", this->cyclicMax).first;
  this->drag = _sdf->Get<Vector3d>("drag", this->drag).first;
  this->angularDamping =
      _sdf->Get<double>("angular_damping", this->angularDamping).first;

  // servo_i = collective + pitch * cos(angle_i) - roll * sin(angle_i)
  const Vector3d servoAngles = _sdf->Get<Vector3d>(
      "servo_angles", Vector3d(-60.0, 60.0, 180.0)).first;
  gz::math::Matrix3d servoMix;
  for (int i = 0; i < kSwashServos; ++i)
  {
    const double angle = GZ_DTOR(servoAngles[i]);
    servoMix(i, 0) = 1.0;
    servoMix(i, 1) = std::cos(angle);
    servoMix(i, 2) = -std::sin(angle);
  }
  if (std::abs(servoMix.Determinant()) < 1e-6)
  {
    gzerr << "HelicopterDynamicsPlugin: servo_angles do not define a swash "
          << "plate. Failed to initialize.\n";
    return;
  }
  this->servoMixInverse = servoMix.Inverse();

  // the dynamics are calculated in the front-right-down frame of the
  // autopilot, the Gazebo link frame is front-left-up
  auto sdf = _sdf->Clone();
  for (auto rotorSdf = sdf->FindElement("rotor");
       rotorSdf && static_cast<int>(this->rotors.size()) < kMaxRotors;
       rotorSdf = rotorSdf->GetNextElement("rotor"))
  {
    Rotor rotor;
    rotor.hubPosition = FlipYZ(rotorSdf->Get<Vector3d>("hub_position"));
    rotor.torqueDirection =
        rotorSdf->Get<bool>("clockwise", false).first ? -1.0 : 1.0;
    if (rotorSdf->HasElement("joint"))
    {
      rotor.joint = model.JointByName(
          _ecm, rotorSdf->Get<std::string>("joint"));
    }
    this->rotors.push_back(rotor);
  }

  if (this->rotors.empty())
  {
    gzerr << "HelicopterDynamicsPlugin needs at least one rotor. "
          << "Failed to initialize.\n";
    return;
  }

  const std::string linkName =
      _sdf->Get<std::string>("link_name", "base_link").first;
  this->link = Link(model.LinkByName(_ecm, linkName));
  if (!this->link.Valid(_ecm))
  {
    gzerr << "HelicopterDynamicsPlugin could not find link " << linkName
          << ". Failed to initialize.\n";
    return;
  }
  this->link.EnableVelocityChecks(_ecm);

  const auto *inertial =
      _ecm.Component<components::Inertial>(this->link.Entity());
  this->mass = inertial ? inertial->Data().MassMatrix().Mass() : 0.0;

  const std::string modelName = model.Name(_ecm);

  const std::string rotorSpeedTopic = _sdf->Get<std::string>(
      "rotor_speed_topic", "/model/" + modelName + "/rotor_speed").first;
  std::function<void(const msgs::Double &)> rotorSpeedCb =
      [this](const msgs::Double &_msg)
      {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->actuatorSp[0] = _msg.data() / this->rotorSpeedMax;
      };
  if (!this->node.Subscribe(rotorSpeedTopic, rotorSpeedCb))
  {
    gzerr << "HelicopterDynamicsPlugin failed to subscribe to "
          << rotorSpeedTopic << "\n";
  }

  for (int i = 0; i < static_cast<int>(this->rotors.size()) * kSwashServos;
       ++i)
  {
    std::function<void(const msgs::Double &)> servoCb =
        [this, i](const msgs::Double &_msg)
        {
          std::lock_guard<std::mutex> lock(this->mutex);
          this->actuatorSp[1 + i] = _msg.data() / this->servoAngleMax;
        };
    const std::string topic =
        "/model/" + modelName + "/servo_" + std::to_string(i);
    if (!this->node.Subscribe(topic, servoCb))
    {
      gzerr << "HelicopterDynamicsPlugin failed to subscribe to "
            << topic << "\n";
    }
  }
}

//////////////////////////////////////////////////
void HelicopterDynamicsPlugin::PreUpdate(const UpdateInfo &_info,
                                         EntityComponentManager &_ecm)
{
  if (_info.paused || this->rotors.empty() || !this->link.Valid(_ecm))
  {
    return;
  }

  const auto pose = this->link.WorldPose(_ecm);
  const auto velocityWorld = this->link.WorldLinearVelocity(_ecm);
  const auto angularVelocityWorld = this->link.WorldAngularVelocity(_ecm);
  if (!pose || !velocityWorld || !angularVelocityWorld)
  {
    return;
  }

  const double dt = std::chrono::duration<double>(_info.dt).count();

  {
    // first order response of the motor and the servos
    std::lock_guard<std::mutex> lock(this->mutex);
    const double alpha =
        std::clamp(dt / this->actuatorTimeConstant, 0.0, 1.0);
    for (int i = 0; i < kNumActuators; ++i)
    {
      this->actuators[i] += alpha * (this->actuatorSp[i] - this->actuators[i]);
    }
  }

  const Vector3d velocity =
      FlipYZ(pose->Rot().RotateVectorReverse(*velocityWorld));
  const Vector3d rates =
      FlipYZ(pose->Rot().RotateVectorReverse(*angularVelocityWorld));

  // normalised
  const double rotorSpeedSq = this->actuators[0] * this->actuators[0];

  // fuselage drag
  Vector3d force = -this->mass * Vector3d(this->drag.X() * velocity.X(),
                                          this->drag.Y() * velocity.Y(), 0.0);
  Vector3d torque = -this->angularDamping * rates;

  for (size_t i = 0; i < this->rotors.size(); ++i)
  {
    Rotor &rotor = this->rotors[i];

    const double *servo = &this->actuators[1 + kSwashServos * i];
    const Vector3d swash =
        this->servoMixInverse * Vector3d(servo[0], servo[1], servo[2]);
    const double collective = swash[0];
    const double pitchCyclic = swash[1];
    const double rollCyclic = swash[2];

    const Vector2d tiltSp = this->cyclicMax * Vector2d(rollCyclic, pitchCyclic);
    rotor.tilt += dt * ((tiltSp - rotor.tilt) / this->flapTimeConstant
                        - Vector2d(rates.X(), rates.Y()));

    const Vector3d thrust = this->thrustMax * rotorSpeedSq * collective
        * Vector3d(-rotor.tilt.Y(), rotor.tilt.X(), -1.0);

    // thrust change with the vertical speed of the air through the disc
    const double hubVelocityZ =
        velocity.Z() + rates.Cross(rotor.hubPosition).Z();
    const Vector3d damping(0.0, 0.0,
        -this->mass / this->rotors.size() * this->drag.Z()
        * rotorSpeedSq * hubVelocityZ);

    force += thrust + damping;
    torque += rotor.hubPosition.Cross(thrust + damping)
        + this->hubStiffness * rotorSpeedSq
          * Vector3d(rotor.tilt.X(), rotor.tilt.Y(), 0.0)
        + Vector3d(0.0, 0.0, rotor.torqueDirection * this->torqueMax
                   * rotorSpeedSq * std::abs(collective));

    // slowed down to stay visible, counter-clockwise seen from above is
    // positive in Gazebo
    Spin(_ecm, rotor.joint, rotor.torqueDirection * this->actuators[0]
         * this->rotorSpeedMax / 10.0);
  }

  this->link.AddWorldWrench(_ecm,
      pose->Rot().RotateVector(FlipYZ(force)),
      pose->Rot().RotateVector(FlipYZ(torque)));
}

}  // namespace systems
}
}  // namespace sim
}  // namespace gz

GZ_ADD_PLUGIN(
    gz::sim::systems::HelicopterDynamicsPlugin,
    gz::sim::System,
    gz::sim::systems::HelicopterDynamicsPlugin::ISystemConfigure,
    gz::sim::systems::HelicopterDynamicsPlugin::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
    gz::sim::systems::HelicopterDynamicsPlugin,
    "HelicopterDynamicsPlugin")
