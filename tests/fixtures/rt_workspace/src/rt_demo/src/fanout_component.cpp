// fanout_component: a composable with `subscriptions` subscriptions to one
// topic, "burst", each with a callback that does nearly nothing. One message
// on the topic makes all of them ready, so the executor runs them back to
// back, and what each callback costs is almost all the executor's own work
// (play_launch #280: how that work grows with the entities in a wait set).
//
// Loaded by launch/fanout.launch.xml; `burst` is fed by sensor_node.

#include <cstdint>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_msgs/msg/string.hpp"

namespace rt_demo
{

class FanoutComponent : public rclcpp::Node
{
public:
  explicit FanoutComponent(const rclcpp::NodeOptions & options)
  : Node("fanout_component", options)
  {
    const auto n = this->declare_parameter<int64_t>("subscriptions", 1);
    for (int64_t i = 0; i < n; ++i) {
      subs_.push_back(
        this->create_subscription<std_msgs::msg::String>(
          "burst", 10,
          [this](const std_msgs::msg::String::SharedPtr) {++taken_;}));
    }
  }

private:
  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> subs_;
  uint64_t taken_{0};
};

}  // namespace rt_demo

RCLCPP_COMPONENTS_REGISTER_NODE(rt_demo::FanoutComponent)
