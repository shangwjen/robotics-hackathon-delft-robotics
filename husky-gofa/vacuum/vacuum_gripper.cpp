#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>

#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <ignition/gazebo/components/ContactSensorData.hh>
#include <ignition/gazebo/components/DetachableJoint.hh>
#include <ignition/gazebo/components/Geometry.hh>
#include <ignition/gazebo/components/Link.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>
#include <sdf/Box.hh>

namespace sim = ignition::gazebo;
namespace comp = ignition::gazebo::components;

class VacuumGripper : public sim::System,
                      public sim::ISystemConfigure,
                      public sim::ISystemPreUpdate {
 public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &,
                 sim::EntityComponentManager &ecm, sim::EventManager &) override {
    model_ = sim::Model(entity);
    if (!model_.Valid(ecm)) {
      ignerr << "VacuumGripper must be attached to a robot model\n";
      return;
    }
    publisher_ = node_.Advertise<ignition::msgs::StringMsg>("/a200_0000/vacuum/sim_result");
    if (!publisher_ ||
        !node_.Subscribe("/a200_0000/vacuum/sim_command",
                         &VacuumGripper::OnCommand, this)) {
      ignerr << "VacuumGripper could not initialize transport\n";
      return;
    }
    valid_ = true;
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override {
    if (!valid_ || info.paused)
      return;
    if (!InitializeContacts(ecm))
      return;
    if (joint_ != sim::kNullEntity && (!ecm.HasEntity(held_) || !ecm.HasEntity(joint_))) {
      Publish("event fault missing_attached_brick -");
      ignerr << "VacuumGripper lost its attached brick\n";
      valid_ = false;
      return;
    }

    std::optional<std::string> command;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      command.swap(pending_);
    }
    if (!command)
      return;

    std::istringstream input(*command);
    std::string id, action, extra;
    if (!(input >> id >> action) || (input >> extra) ||
        (action != "on" && action != "off" && action != "query")) {
      ignerr << "VacuumGripper received invalid command\n";
      return;
    }

    if (action == "query") {
      Publish(id + " query " + (vacuum_on_ ? "on " : "off ") +
              (joint_ == sim::kNullEntity ? "-" : held_name_));
      return;
    }

    if (action == "off") {
      vacuum_on_ = false;
      if (joint_ != sim::kNullEntity) {
        ecm.RequestRemoveEntity(joint_);
        joint_ = sim::kNullEntity;
        held_ = sim::kNullEntity;
      }
      Publish(id + " off released -");
      return;
    }

    vacuum_on_ = true;
    if (joint_ != sim::kNullEntity) {
      Publish(id + " on already_attached " + held_name_);
      return;
    }
    auto left = ContactedBrick(left_collision_, left_link_, ecm);
    auto right = ContactedBrick(right_collision_, right_link_, ecm);
    if (!left || !right || *left != *right) {
      ignmsg << "VacuumGripper: valid brick contact on left=" << bool(left)
             << ", right=" << bool(right) << "\n";
      Publish(id + " on no_contact -");
      return;
    }

    const auto brick = *left;
    const auto parent = ecm.Component<comp::ParentEntity>(brick);
    const auto name = parent ? ecm.Component<comp::Name>(parent->Data()) : nullptr;
    if (!name) {
      Publish(id + " on invalid_brick -");
      return;
    }
    const auto relative = sim::worldPose(parent_link_, ecm).Inverse() * sim::worldPose(brick, ecm);
    joint_ = ecm.CreateEntity();
    ecm.CreateComponent(joint_, comp::DetachableJoint({parent_link_, brick, "fixed"}));
    held_ = brick;
    held_name_ = name->Data();

    std::ostringstream result;
    result << std::setprecision(17) << id << " on attached " << held_name_ << " "
           << relative.Pos().X() << " " << relative.Pos().Y() << " " << relative.Pos().Z()
           << " " << relative.Rot().X() << " " << relative.Rot().Y() << " "
           << relative.Rot().Z() << " " << relative.Rot().W();
    Publish(result.str());
  }

 private:
  bool InitializeContacts(sim::EntityComponentManager &ecm) {
    if (parent_link_ != sim::kNullEntity)
      return true;
    parent_link_ = model_.LinkByName(ecm, "arm_0_link_6");
    left_link_ = model_.LinkByName(ecm, "arm_0_vacuum_left");
    right_link_ = model_.LinkByName(ecm, "arm_0_vacuum_right");
    if (parent_link_ == sim::kNullEntity || left_link_ == sim::kNullEntity ||
        right_link_ == sim::kNullEntity) {
      parent_link_ = sim::kNullEntity;
      return false;
    }
    auto left = ecm.ChildrenByComponents(left_link_, comp::Collision());
    auto right = ecm.ChildrenByComponents(right_link_, comp::Collision());
    if (left.size() != 1 || right.size() != 1) {
      ignerr << "VacuumGripper requires one collision per cup\n";
      valid_ = false;
      return false;
    }
    left_collision_ = left.front();
    right_collision_ = right.front();
    ecm.CreateComponent(left_collision_, comp::ContactSensorData());
    ecm.CreateComponent(right_collision_, comp::ContactSensorData());
    return true;
  }

  std::optional<sim::Entity> ContactedBrick(sim::Entity cup_collision, sim::Entity cup_link,
                                          const sim::EntityComponentManager &ecm) const {
    const auto data = ecm.Component<comp::ContactSensorData>(cup_collision);
    if (!data)
      return std::nullopt;
    for (const auto &contact : data->Data().contact()) {
      if (contact.collision1().id() != cup_collision &&
          contact.collision2().id() != cup_collision)
        continue;
      auto other = contact.collision1().id() == cup_collision
                       ? contact.collision2().id() : contact.collision1().id();
      const auto collision_parent = ecm.Component<comp::ParentEntity>(other);
      if (!collision_parent)
        continue;
      const auto brick = collision_parent->Data();
      const auto model_parent = ecm.Component<comp::ParentEntity>(brick);
      if (!model_parent || !ecm.Component<comp::Link>(brick) ||
          !ecm.Component<comp::Model>(model_parent->Data()))
        continue;
      const auto name = ecm.Component<comp::Name>(model_parent->Data());
      if (!name)
        continue;
      const auto &model_name = name->Data();
      const std::string pallet_prefix = "pallet_brick_";
      const auto suffix = model_name.substr(std::min(model_name.size(), pallet_prefix.size()));
      const bool pallet_brick = model_name.compare(0, pallet_prefix.size(), pallet_prefix) == 0 &&
          !suffix.empty() && std::all_of(suffix.begin(), suffix.end(),
              [](unsigned char ch) { return std::isdigit(ch); });
      if (!pallet_brick && model_name != "pick_place_brick_1" &&
          model_name != "pick_place_brick_2" && model_name != "pick_place_brick_3")
        continue;
      const auto geometry = ecm.Component<comp::Geometry>(other);
      if (!geometry || !geometry->Data().BoxShape())
        continue;
      const auto size = geometry->Data().BoxShape()->Size();
      const auto brick_pose = sim::worldPose(other, ecm);
      const auto cup_pose = sim::worldPose(cup_link, ecm);
      auto cup_axis = brick_pose.Rot().RotateVectorReverse(
          cup_pose.Rot().RotateVector(ignition::math::Vector3d::UnitZ));
      if (cup_axis.Z() > -0.965925826)
        continue;
      for (const auto &point : contact.position()) {
        auto local = brick_pose.Rot().RotateVectorReverse(
            ignition::math::Vector3d(point.x(), point.y(), point.z()) - brick_pose.Pos());
        if (std::abs(local.X()) <= size.X() / 2 + 0.001 &&
            std::abs(local.Y()) <= size.Y() / 2 + 0.001 &&
            std::abs(local.Z() - size.Z() / 2) <= 0.005)
          return brick;
      }
    }
    return std::nullopt;
  }

  void OnCommand(const ignition::msgs::StringMsg &message) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (pending_) {
      ignerr << "VacuumGripper rejected concurrent command\n";
      return;
    }
    pending_ = message.data();
  }

  void Publish(const std::string &text) {
    ignition::msgs::StringMsg message;
    message.set_data(text);
    publisher_.Publish(message);
  }

  sim::Model model_{sim::kNullEntity};
  sim::Entity parent_link_{sim::kNullEntity}, left_link_{sim::kNullEntity};
  sim::Entity right_link_{sim::kNullEntity}, left_collision_{sim::kNullEntity};
  sim::Entity right_collision_{sim::kNullEntity}, joint_{sim::kNullEntity};
  sim::Entity held_{sim::kNullEntity};
  std::string held_name_;
  bool valid_{false};
  bool vacuum_on_{false};
  ignition::transport::Node node_;
  ignition::transport::Node::Publisher publisher_;
  std::mutex mutex_;
  std::optional<std::string> pending_;
};

IGNITION_ADD_PLUGIN(VacuumGripper, sim::System, VacuumGripper::ISystemConfigure,
                    VacuumGripper::ISystemPreUpdate)
