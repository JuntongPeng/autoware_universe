#ifdef E2E_WITH_ROS2

#include "e2e_recorder/ring_recorder.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialized_message.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace e2e::recorder
{

class RecorderRosNode : public rclcpp::Node
{
public:
  explicit RecorderRosNode(const rclcpp::NodeOptions & options)
  : Node("e2e_recorder_node", options)
  {
    RecorderConfig cfg;
    cfg.bag_dir = declare_parameter<std::string>("bag_dir", "/tmp/e2e_bags");
    cfg.ring_duration_s = declare_parameter<double>("ring_duration_s", 30.0);
    cfg.pre_roll_s = declare_parameter<double>("pre_roll_s", 15.0);
    cfg.post_roll_s = declare_parameter<double>("post_roll_s", 10.0);
    cfg.max_clip_s = declare_parameter<double>("max_clip_s", 60.0);

    const std::string mode_str = declare_parameter<std::string>("mode", "SHADOW_RING");
    const std::string profile_str = declare_parameter<std::string>("profile", "minimal_shadow");
    RecorderMode mode = RecorderMode::SHADOW_RING;
    if (mode_str == "MANUAL") mode = RecorderMode::MANUAL;
    else if (mode_str == "SHADOW_CONTINUOUS") mode = RecorderMode::SHADOW_CONTINUOUS;
    else if (mode_str == "IDLE") mode = RecorderMode::IDLE;

    RecorderProfile profile = RecorderProfile::MINIMAL_SHADOW;
    if (profile_str == "training_full") profile = RecorderProfile::TRAINING_FULL;
    else if (profile_str == "debug_raw") profile = RecorderProfile::DEBUG_RAW;

    recorder_ = std::make_unique<RingRecorder>(cfg);
    ShadowSessionMetadata meta;
    meta.session_id = declare_parameter<std::string>("session_id", "ros_session");
    meta.vehicle_id = declare_parameter<std::string>("vehicle_id", "test_car_01");
    recorder_->start(mode, profile, meta, monotonic_ns(), nullptr);

    // Zero-deserialize raw CDR subscriptions via GenericSubscription for active profile topics.
    const auto topics = profile_topics(profile);
    for (const auto & topic : topics) {
      try {
        auto sub = create_generic_subscription(
          topic, "std_msgs/msg/ByteMultiArray", rclcpp::SensorDataQoS(),
          [this, topic](std::shared_ptr<rclcpp::SerializedMessage> msg) {
            const uint64_t now = monotonic_ns();
            const auto & rcl_msg = msg->get_rcl_serialized_message();
            recorder_->push_message(topic, now, now, rcl_msg.buffer, rcl_msg.buffer_length);
          });
        subs_.push_back(sub);
      } catch (const std::exception & ex) {
        RCLCPP_WARN(get_logger(), "Skipping topic %s: %s", topic.c_str(), ex.what());
      }
    }

    timer_ = create_wall_timer(
      std::chrono::milliseconds(200), [this]() { recorder_->tick(monotonic_ns()); });
  }

  ~RecorderRosNode() override { recorder_->stop(nullptr); }

private:
  static uint64_t monotonic_ns()
  {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
  }

  std::unique_ptr<RingRecorder> recorder_;
  std::vector<rclcpp::GenericSubscription::SharedPtr> subs_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace e2e::recorder

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<e2e::recorder::RecorderRosNode>(rclcpp::NodeOptions{}));
  rclcpp::shutdown();
  return 0;
}

#endif  // E2E_WITH_ROS2
