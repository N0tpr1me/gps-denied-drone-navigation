// Gazebo model system that shakes the airframe as a chipped propeller does.
//
// A blade with a piece missing puts the propeller's centre of mass off its axis, and the hub is
// pulled round once per turn by m r w^2. PX4's x500 turns its rotors at a tenth of the real
// speed (rotorVelocitySlowdownSim), so an off-centre mass on the rotor link itself would pull a
// hundred times too weakly and ten times too slowly. This system keeps the real speed: it adds
// up the angle from the joint's velocity times the slowdown and pushes base_link at the rotor's
// hub, in the rotor's plane.
//
// SDF configuration (sim2real/docker/damage_prop.py writes it into the x500):
//   <rotor>0</rotor>                      rotor_0_joint, rotor_0 (PX4's motor 1)
//   <imbalance_kgm>1.8e-05</imbalance_kgm> missing mass times its distance from the axis
//   <slowdown>10</slowdown>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/RegisterMore.hh>  // Register.hh is WindAdapter.cc's, once per library
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <sdf/Element.hh>

namespace structure_hold
{

class RotorImbalance : public gz::sim::System,
                       public gz::sim::ISystemConfigure,
                       public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    this->model = gz::sim::Model(_entity);
    this->rotor = "rotor_" + std::to_string(_sdf->Get<int>("rotor", 0).first);
    this->imbalance = _sdf->Get<double>("imbalance_kgm", 0.0).first;
    this->slowdown = _sdf->Get<double>("slowdown", 10.0).first;
    gzmsg << "[RotorImbalance] " << this->rotor << ", " << this->imbalance << " kg m"
          << std::endl;
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused)
      return;
    const auto joint = this->model.JointByName(_ecm, this->rotor + "_joint");
    const auto base = gz::sim::Link(this->model.LinkByName(_ecm, "base_link"));
    const auto hub = gz::sim::Link(this->model.LinkByName(_ecm, this->rotor));
    if (joint == gz::sim::kNullEntity || !base.Valid(_ecm) || !hub.Valid(_ecm))
      return;
    const auto *speed = _ecm.Component<gz::sim::components::JointVelocity>(joint);
    if (speed == nullptr)
    {
      _ecm.CreateComponent(joint, gz::sim::components::JointVelocity());
      return;  // filled by the physics step
    }
    const auto basePose = base.WorldPose(_ecm);
    const auto hubPose = hub.WorldPose(_ecm);
    if (speed->Data().empty() || !basePose || !hubPose)
      return;

    const double omega = speed->Data()[0] * this->slowdown;
    this->angle = std::fmod(
        this->angle + omega * std::chrono::duration<double>(_info.dt).count(), 2.0 * M_PI);
    const double pull = this->imbalance * omega * omega;
    const gz::math::Vector3d force(pull * std::cos(this->angle), pull * std::sin(this->angle), 0);
    const auto arm = basePose->Rot().RotateVectorReverse(hubPose->Pos() - basePose->Pos());
    base.AddWorldForce(_ecm, basePose->Rot().RotateVector(force), arm);
  }

private:
  gz::sim::Model model{gz::sim::kNullEntity};
  std::string rotor;
  double imbalance{0.0};
  double slowdown{10.0};
  double angle{0.0};
};

}  // namespace structure_hold

GZ_ADD_PLUGIN(structure_hold::RotorImbalance, gz::sim::System,
              structure_hold::RotorImbalance::ISystemConfigure,
              structure_hold::RotorImbalance::ISystemPreUpdate)
