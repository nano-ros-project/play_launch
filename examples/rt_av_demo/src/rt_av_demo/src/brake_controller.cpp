// /safety/brake_controller — chain sink. criticality: safety.
//
// This is the measurement point. It compares the ORIGINAL lidar stamp against
// arrival time, so what it reports is true end-to-end chain latency, not the
// cost of its own hop.
//
// Latencies go to STDOUT in a machine-readable line, which play_launch
// captures to play_log/<ts>/node/brake_controller/out. The Chrome trace is
// for looking at; these numbers are what the A/B harness actually compares.
// Keeping the measurement independent of the trace matters — if the exporter
// were wrong, a harness reading only the trace would be wrong with it.
#include <cstdio>

#include "common.hpp"

class BrakeController : public rclcpp::Node
{
public:
  explicit BrakeController(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("brake_controller", options)
  {
    burn_ms_ = this->declare_parameter<double>("burn_ms", 3.0);
    deadline_ms_ = this->declare_parameter<double>("deadline_ms", 60.0);

    // The contract's `max_outage` on obstacles, evaluated here on the
    // steady clock (mechanism: application), which no step of the system
    // clock moves (#583), and the tick that evaluates it
    // (`emergency_stop`, a timer path). 0 turns the silence
    // check off; a "lost" message is still acted on as it arrives.
    max_outage_ms_ = this->declare_parameter<double>("max_outage_ms", 0.0);
    const double watch_hz = this->declare_parameter<double>("watch_hz", 100.0);

    pub_ = this->create_publisher<rt_av_demo::msg::Stamped>("brake_cmd", 10);
    // Phase 71: the `emergency_stop` reaction. It runs on a timer, because
    // the fault it covers is obstacles going SILENT, and a topic that has
    // stopped runs no callback of its own: if the detector itself died, a
    // reaction inside the subscription callback would never run (rlm
    // v0.3.65, K46). A "lost" message from the detector, which means
    // obstacles are unknown, is a message like any other: its own callback
    // commands the emergency, as the contract's `brake` path says (obstacles
    // in, brake_cmd out), and this tick repeats it. The safe state is a
    // full brake, reported once for the oracle.
    watch_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / watch_hz),
      [this]() {
        // Once commanded, the emergency is commanded again on every tick
        // while it holds (#621): the brake's consumer cannot tell a held
        // command from a dead controller by silence, and treats silence
        // past `on_silence.after` (200 ms) as a fault of its own; and a
        // command sent once is lost with its one message.
        if (emergency_) {
          pub_->publish(rt_av_demo::make_msg(this->now(), 0, "emergency"));
          return;
        }
        if (!seen_) {return;}
        const double since_ms = rt_av_demo::ms_since(last_obstacles_);
        const bool silent = max_outage_ms_ > 0.0 && since_ms >= max_outage_ms_;
        if (!silent) {return;}
        std::printf("OBSTACLES_SILENT after_ms=%.1f\n", since_ms);
        command_emergency();
      });
    sub_ = this->create_subscription<rt_av_demo::msg::Stamped>(
      "obstacles", 10,
      [this](const rt_av_demo::msg::Stamped::SharedPtr in) {
        last_obstacles_ = std::chrono::steady_clock::now();
        seen_ = true;
        if (in->payload == "lost") {
          if (!emergency_) {command_emergency();}
          return;
        }
        rt_av_demo::burn_ms(burn_ms_);

        const double latency_ms =
          (this->now() - rclcpp::Time(in->header.stamp)).nanoseconds() / 1.0e6;
        const bool late = latency_ms > deadline_ms_;
        ++total_;
        if (late) {++missed_;}

        // Unbuffered and flushed: a run killed by the harness must not lose
        // its tail, or the miss count silently under-reports.
        if (!rt_av_demo::for_bound()) {
          std::printf(
            "CHAIN seq=%u latency_ms=%.3f deadline_ms=%.1f late=%d total=%lu missed=%lu\n",
            in->seq, latency_ms, deadline_ms_, late ? 1 : 0,
            static_cast<unsigned long>(total_), static_cast<unsigned long>(missed_));
          std::fflush(stdout);
        }

        pub_->publish(rt_av_demo::make_msg(in->header.stamp, in->seq, "brake"));
      });
  }

private:
  /// The safe state: commanded first, then reported, so the report delays
  /// nothing.
  void command_emergency()
  {
    emergency_ = true;
    pub_->publish(rt_av_demo::make_msg(this->now(), 0, "emergency"));
    std::printf("EMERGENCY_STOP\n");
    std::fflush(stdout);
  }

  double burn_ms_, deadline_ms_, max_outage_ms_;
  size_t total_ {0}, missed_ {0};
  std::chrono::steady_clock::time_point last_obstacles_ {};
  bool seen_ {false}, emergency_ {false};
  rclcpp::TimerBase::SharedPtr watch_;
  rclcpp::Publisher<rt_av_demo::msg::Stamped>::SharedPtr pub_;
  rclcpp::Subscription<rt_av_demo::msg::Stamped>::SharedPtr sub_;
};

// Built twice (CMakeLists.txt): as this executable, a process of its own,
// and as a component a container loads (`composed:=true`), whose executor
// can run the node's callbacks by rank and so be certified.
#ifdef RT_AV_DEMO_COMPONENT
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(BrakeController)
#else
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BrakeController>());
  rclcpp::shutdown();
  return 0;
}
#endif
