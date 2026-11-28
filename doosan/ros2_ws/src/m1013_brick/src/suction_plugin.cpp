// Suction cup simulation for mujoco_ros2_control.
//
// While the command topic is true and the cup site is touching the object's top face,
// the object is welded to the tool at its current relative pose (so it stays where it
// was picked). When the command goes false, the weld is released and the object falls.
//
// Parameters (under mujoco_plugins.<name>.):
//   tool_body      MJCF body of the suction tool          (default "suction_tool")
//   object_body    MJCF body of the object to pick        (default "brick")
//   cup_site       MJCF site at the cup face              (default "suction_site")
//   weld           MJCF weld equality (authored inactive) (default "suction_weld")
//   command_topic  std_msgs/Bool, true = vacuum ON        (default "/dsr01/suction/command")
//   state_topic    std_msgs/Bool, true = object attached  (default "/dsr01/suction/attached")
//   grab_distance  max gap between cup and top face [m]   (default 0.015)

#include <atomic>
#include <cmath>
#include <string>

#include <mujoco/mujoco.h>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

#include "mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp"

namespace m1013_brick
{

class SuctionPlugin : public mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase
{
public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* /*data*/) override
  {
    node_ = node;
    model_ = model;
    logger_ = node_->get_logger().get_child("suction");

    const auto tool = param<std::string>("tool_body", "suction_tool");
    const auto object = param<std::string>("object_body", "brick");
    const auto site = param<std::string>("cup_site", "suction_site");
    const auto weld = param<std::string>("weld", "suction_weld");
    const auto cmd_topic = param<std::string>("command_topic", "/dsr01/suction/command");
    const auto state_topic = param<std::string>("state_topic", "/dsr01/suction/attached");
    grab_distance_ = param<double>("grab_distance", 0.015);

    tool_id_ = mj_name2id(model_, mjOBJ_BODY, tool.c_str());
    object_id_ = mj_name2id(model_, mjOBJ_BODY, object.c_str());
    site_id_ = mj_name2id(model_, mjOBJ_SITE, site.c_str());
    weld_id_ = mj_name2id(model_, mjOBJ_EQUALITY, weld.c_str());
    if (tool_id_ < 0 || object_id_ < 0 || site_id_ < 0 || weld_id_ < 0)
    {
      RCLCPP_ERROR(logger_, "SuctionPlugin: missing MJCF element (tool=%d object=%d site=%d weld=%d)", tool_id_,
                   object_id_, site_id_, weld_id_);
      return false;
    }

    // Half-size of the object's first box geom, used to find its top face.
    for (int g = 0; g < model_->ngeom; ++g)
    {
      if (model_->geom_bodyid[g] == object_id_ && model_->geom_type[g] == mjGEOM_BOX)
      {
        mju_copy3(half_size_, model_->geom_size + 3 * g);
        break;
      }
    }

    cmd_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        cmd_topic, rclcpp::SystemDefaultsQoS(), [this](const std_msgs::msg::Bool& msg) { command_ = msg.data; });
    state_pub_ = node_->create_publisher<std_msgs::msg::Bool>(state_topic, rclcpp::SystemDefaultsQoS());

    RCLCPP_INFO(logger_, "SuctionPlugin ready: '%s' picks '%s' (listening on %s)", tool.c_str(), object.c_str(),
                cmd_topic.c_str());
    return true;
  }

  // Physics thread, live data.
  void pre_step(mjData* data) override
  {
    const bool cmd = command_.load();
    if (cmd && !attached_ && touching(data))
    {
      attach(data);
    }
    else if (!cmd && attached_)
    {
      data->eq_active[weld_id_] = 0;
      attached_ = false;
    }
  }

  // Control thread: publish state at ~10 Hz.
  void update_write(const mjModel* /*model*/, mjData* /*data*/) override
  {
    if (++tick_ % 10 != 0)
      return;
    std_msgs::msg::Bool msg;
    msg.data = attached_.load();
    state_pub_->publish(msg);
  }

  void on_reset(mjData* /*data*/) override
  {
    attached_ = false;
  }

  void cleanup() override
  {
    cmd_sub_.reset();
    state_pub_.reset();
    node_.reset();
  }

private:
  template <typename T>
  T param(const std::string& name, const T& default_value)
  {
    const std::string sub_ns = node_->get_sub_namespace();
    const std::string full = sub_ns.empty() ? name : ("mujoco_plugins." + sub_ns + "." + name);
    if (!node_->has_parameter(full))
      node_->declare_parameter(full, default_value);
    return node_->get_parameter(full).get_value<T>();
  }

  // Is the cup face on (or just above) the object's top face?
  bool touching(const mjData* data) const
  {
    mjtNum d[3], local[3];
    mju_sub3(d, data->site_xpos + 3 * site_id_, data->xpos + 3 * object_id_);
    mju_mulMatTVec3(local, data->xmat + 9 * object_id_, d);  // into object frame
    // Accept any face the cup is pressing on: pick the axis where the cup is outside the box most.
    for (int axis = 0; axis < 3; ++axis)
    {
      const int a1 = (axis + 1) % 3, a2 = (axis + 2) % 3;
      const mjtNum gap = std::abs(local[axis]) - half_size_[axis];
      if (gap > -0.005 && gap < grab_distance_ && std::abs(local[a1]) <= half_size_[a1] &&
          std::abs(local[a2]) <= half_size_[a2])
        return true;
    }
    return false;
  }

  void attach(mjData* data)
  {
    // relpose = pose of object in tool frame, so the object stays exactly where it was picked.
    mjtNum d[3], pos[3], qinv[4], quat[4];
    mju_sub3(d, data->xpos + 3 * object_id_, data->xpos + 3 * tool_id_);
    mju_mulMatTVec3(pos, data->xmat + 9 * tool_id_, d);
    mju_negQuat(qinv, data->xquat + 4 * tool_id_);
    mju_mulQuat(quat, qinv, data->xquat + 4 * object_id_);

    mjtNum* eq = const_cast<mjModel*>(model_)->eq_data + mjNEQDATA * weld_id_;
    mju_zero3(eq);           // anchor
    mju_copy3(eq + 3, pos);  // relpose position
    mju_copy4(eq + 6, quat); // relpose quaternion
    data->eq_active[weld_id_] = 1;
    attached_ = true;
  }

  rclcpp::Node::SharedPtr node_;
  const mjModel* model_{ nullptr };
  rclcpp::Logger logger_ = rclcpp::get_logger("SuctionPlugin");
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr state_pub_;
  int tool_id_{ -1 }, object_id_{ -1 }, site_id_{ -1 }, weld_id_{ -1 };
  mjtNum half_size_[3]{ 0.1, 0.05, 0.04 };
  double grab_distance_{ 0.015 };
  std::atomic<bool> command_{ false };
  std::atomic<bool> attached_{ false };
  unsigned tick_{ 0 };
};

}  // namespace m1013_brick

PLUGINLIB_EXPORT_CLASS(m1013_brick::SuctionPlugin, mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
