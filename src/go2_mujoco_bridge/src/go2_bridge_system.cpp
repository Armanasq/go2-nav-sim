// ros2_control hardware interface of the simulated Go2 (modules/m18_ros2, "The ros2_control hardware interface").
//
// The bridge plays the motor drivers: it publishes the measured joints on /joint_states and, while the arbiter has given the
// actuators to `manual` (an /execute_skill goal), applies tau = tau_ff + kp (q* - q) + kd (dq* - dq) every 2 ms physics step
// from the last /joint_commands message (the Unitree low-level command without kp, kd: those are bridge parameters).
// This plugin is the controller_manager's side of that link: read() copies the newest /joint_states into the state
// interfaces, write() publishes the command interfaces as one JointState. A controller written against these interfaces
// (joint_trajectory_controller here) runs unchanged on a robot whose driver plugin exports the same names.
//
// Hardware parameters (<hardware><param>): state_topic (/joint_states), command_topic (/joint_commands), state_timeout
// (s of wall time without a state before read() reports an error, 0.5).
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace go2_mujoco_bridge
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
namespace hi = hardware_interface;

class Go2BridgeSystem : public hi::SystemInterface
{
public:
  CallbackReturn on_init(const hi::HardwareInfo & info) override
  {
    if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }
    const auto ok = [](const std::string & n) {
        return n == hi::HW_IF_POSITION || n == hi::HW_IF_VELOCITY || n == hi::HW_IF_EFFORT;
      };
    for (size_t i = 0; i < info_.joints.size(); ++i) {
      const auto & j = info_.joints[i];
      for (const auto & c : j.command_interfaces) {
        if (!ok(c.name)) {return fail("joint " + j.name + ": unsupported command interface " + c.name);}
      }
      for (const auto & s : j.state_interfaces) {
        if (!ok(s.name)) {return fail("joint " + j.name + ": unsupported state interface " + s.name);}
      }
      index_[j.name] = i;
    }
    const size_t n = info_.joints.size();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    q_.assign(n, nan); dq_.assign(n, nan); tau_.assign(n, nan);
    q_cmd_.assign(n, nan); dq_cmd_.assign(n, 0.0); tau_cmd_.assign(n, 0.0);
    state_topic_ = param("state_topic", "/joint_states");
    command_topic_ = param("command_topic", "/joint_commands");
    state_timeout_ = std::stod(param("state_timeout", "0.5"));
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    // Own node and executor, spun from read(): the controller_manager's node is not available to a hardware component in
    // Humble. use_global_arguments(false): remappings given to ros2_control_node must not move these two topics.
    node_ = std::make_shared<rclcpp::Node>(
      "go2_bridge_system", rclcpp::NodeOptions().use_global_arguments(false));
    sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      state_topic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {on_state(*m);});
    pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(command_topic_, rclcpp::SensorDataQoS().keep_last(1));
    exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    exec_->add_node(node_);
    cmd_.name.clear();
    for (const auto & j : info_.joints) {cmd_.name.push_back(j.name);}
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    // A controller must start from the measured posture: wait for a complete state, then command exactly it.
    const auto t0 = std::chrono::steady_clock::now();
    while (!complete_ && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(3)) {
      exec_->spin_some(std::chrono::milliseconds(10));
    }
    if (!complete_) {return fail("no complete " + state_topic_ + " within 3 s: is the bridge running?");}
    q_cmd_ = q_;
    std::fill(dq_cmd_.begin(), dq_cmd_.end(), 0.0);
    std::fill(tau_cmd_.begin(), tau_cmd_.end(), 0.0);
    active_ = true;
    RCLCPP_INFO(node_->get_logger(), "active: %zu joints, states from %s, commands to %s", q_.size(), state_topic_.c_str(),
      command_topic_.c_str());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    active_ = false;   // no more commands: the bridge's watchdog holds the joints after manual_timeout
    return CallbackReturn::SUCCESS;
  }

  std::vector<hi::StateInterface> export_state_interfaces() override
  {
    std::vector<hi::StateInterface> out;
    for (size_t i = 0; i < info_.joints.size(); ++i) {
      for (const auto & s : info_.joints[i].state_interfaces) {
        out.emplace_back(info_.joints[i].name, s.name, slot(s.name, q_, dq_, tau_, i));
      }
    }
    return out;
  }

  std::vector<hi::CommandInterface> export_command_interfaces() override
  {
    std::vector<hi::CommandInterface> out;
    for (size_t i = 0; i < info_.joints.size(); ++i) {
      for (const auto & c : info_.joints[i].command_interfaces) {
        out.emplace_back(info_.joints[i].name, c.name, slot(c.name, q_cmd_, dq_cmd_, tau_cmd_, i));
      }
    }
    return out;
  }

  // Which command interfaces a controller has claimed. Nothing is published while none is claimed: an inactive controller's
  // last command (or this plugin's activation posture) would otherwise reach the bridge as a stale target the moment the
  // manual owner starts, and the joints would jump to wherever the robot was back then.
  return_type perform_command_mode_switch(const std::vector<std::string> & start,
    const std::vector<std::string> & stop) override
  {
    for (const auto & s : stop) {claimed_.erase(s);}
    for (const auto & s : start) {claimed_.insert(s);}
    RCLCPP_INFO(node_->get_logger(), "%zu command interfaces claimed", claimed_.size());
    return return_type::OK;
  }

  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    exec_->spin_some(std::chrono::nanoseconds(0));            // runs on_state for every message that arrived
    const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_state_).count();
    if (active_ && age > state_timeout_) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "%s silent for %.2f s", state_topic_.c_str(),
        age);
      return return_type::ERROR;
    }
    return return_type::OK;
  }

  return_type write(const rclcpp::Time & time, const rclcpp::Duration &) override
  {
    if (!active_ || claimed_.empty()) {return return_type::OK;}
    for (size_t i = 0; i < q_cmd_.size(); ++i) {
      if (!std::isfinite(q_cmd_[i]) || !std::isfinite(dq_cmd_[i]) || !std::isfinite(tau_cmd_[i])) {
        return return_type::OK;                                 // no controller has written yet: send nothing, the bridge holds
      }
    }
    cmd_.header.stamp = time;                                   // wall time of this update: the bridge measures transport latency
    cmd_.position = q_cmd_; cmd_.velocity = dq_cmd_; cmd_.effort = tau_cmd_;
    pub_->publish(cmd_);
    return return_type::OK;
  }

private:
  CallbackReturn fail(const std::string & why)
  {
    RCLCPP_ERROR(rclcpp::get_logger("Go2BridgeSystem"), "%s", why.c_str());
    return CallbackReturn::ERROR;
  }

  std::string param(const std::string & key, const std::string & dflt) const
  {
    const auto it = info_.hardware_parameters.find(key);
    return it == info_.hardware_parameters.end() ? dflt : it->second;
  }

  static double * slot(const std::string & n, std::vector<double> & p, std::vector<double> & v, std::vector<double> & e,
    size_t i)
  {
    return n == hi::HW_IF_POSITION ? &p[i] : n == hi::HW_IF_VELOCITY ? &v[i] : &e[i];
  }

  void on_state(const sensor_msgs::msg::JointState & m)
  {
    size_t seen = 0;
    for (size_t k = 0; k < m.name.size(); ++k) {
      const auto it = index_.find(m.name[k]);
      if (it == index_.end()) {continue;}
      const size_t i = it->second;
      if (k < m.position.size()) {q_[i] = m.position[k];}
      if (k < m.velocity.size()) {dq_[i] = m.velocity[k];}
      if (k < m.effort.size()) {tau_[i] = m.effort[k];}
      ++seen;
    }
    if (seen == index_.size()) {
      complete_ = true;
      t_state_ = std::chrono::steady_clock::now();
    }
  }

  std::unordered_map<std::string, size_t> index_;
  std::unordered_set<std::string> claimed_;
  std::vector<double> q_, dq_, tau_, q_cmd_, dq_cmd_, tau_cmd_;
  std::string state_topic_, command_topic_;
  double state_timeout_{0.5};
  bool complete_{false}, active_{false};
  std::chrono::steady_clock::time_point t_state_{};
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr exec_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
  sensor_msgs::msg::JointState cmd_;
};

}  // namespace go2_mujoco_bridge

PLUGINLIB_EXPORT_CLASS(go2_mujoco_bridge::Go2BridgeSystem, hardware_interface::SystemInterface)
