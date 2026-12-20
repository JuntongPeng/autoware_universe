#ifdef E2E_WITH_ROS2

#include "e2e_recorder/ring_recorder.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialized_message.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace e2e::recorder
{

namespace
{

uint64_t steady_monotonic_ns()
{
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return static_cast<uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
}

RecorderMode parse_mode(const std::string & s)
{
  if (s == "MANUAL") return RecorderMode::MANUAL;
  if (s == "SHADOW_CONTINUOUS") return RecorderMode::SHADOW_CONTINUOUS;
  if (s == "IDLE") return RecorderMode::IDLE;
  return RecorderMode::SHADOW_RING;
}

RecorderProfile parse_profile(const std::string & s)
{
  if (s == "minimal_shadow") return RecorderProfile::MINIMAL_SHADOW;
  if (s == "debug_raw") return RecorderProfile::DEBUG_RAW;
  return RecorderProfile::TRAINING_FULL;
}

// Minimal dependency-free JSON field extractors for flat command payloads.
std::string json_get_string(const std::string & json, const std::string & key)
{
  const std::string needle = "\"" + key + "\"";
  std::size_t pos = json.find(needle);
  if (pos == std::string::npos) return "";
  pos = json.find(':', pos + needle.size());
  if (pos == std::string::npos) return "";
  pos = json.find_first_not_of(" \t\r\n", pos + 1);
  if (pos == std::string::npos || json[pos] != '"') return "";
  std::string out;
  for (std::size_t i = pos + 1; i < json.size(); ++i) {
    if (json[i] == '\\' && i + 1 < json.size()) {
      out.push_back(json[++i]);
    } else if (json[i] == '"') {
      break;
    } else {
      out.push_back(json[i]);
    }
  }
  return out;
}

bool json_get_double(const std::string & json, const std::string & key, double & out_val)
{
  const std::string needle = "\"" + key + "\"";
  std::size_t pos = json.find(needle);
  if (pos == std::string::npos) return false;
  pos = json.find(':', pos + needle.size());
  if (pos == std::string::npos) return false;
  pos = json.find_first_not_of(" \t\r\n", pos + 1);
  if (pos == std::string::npos) return false;
  char * end = nullptr;
  const double v = std::strtod(json.c_str() + pos, &end);
  if (end == json.c_str() + pos) return false;
  out_val = v;
  return true;
}

std::vector<std::string> json_get_string_array(const std::string & json, const std::string & key)
{
  std::vector<std::string> result;
  const std::string needle = "\"" + key + "\"";
  std::size_t pos = json.find(needle);
  if (pos == std::string::npos) return result;
  pos = json.find(':', pos + needle.size());
  if (pos == std::string::npos) return result;
  pos = json.find('[', pos + 1);
  if (pos == std::string::npos) return result;
  std::size_t end = json.find(']', pos + 1);
  if (end == std::string::npos) return result;
  std::size_t i = pos + 1;
  while (i < end) {
    std::size_t q1 = json.find('"', i);
    if (q1 == std::string::npos || q1 >= end) break;
    std::string item;
    std::size_t j = q1 + 1;
    for (; j < end; ++j) {
      if (json[j] == '\\' && j + 1 < end) {
        item.push_back(json[++j]);
      } else if (json[j] == '"') {
        break;
      } else {
        item.push_back(json[j]);
      }
    }
    if (!item.empty()) result.push_back(item);
    i = j + 1;
  }
  return result;
}

}  // namespace

class RecorderRosNode : public rclcpp::Node
{
public:
  explicit RecorderRosNode(const rclcpp::NodeOptions & options)
  : Node("e2e_recorder_node", options)
  {
    cfg_.bag_dir = declare_parameter<std::string>("bag_dir", "/tmp/e2e_bags");
    cfg_.ring_duration_s = declare_parameter<double>("ring_duration_s", 30.0);
    cfg_.pre_roll_s = declare_parameter<double>("pre_roll_s", 15.0);
    cfg_.post_roll_s = declare_parameter<double>("post_roll_s", 10.0);
    cfg_.max_clip_s = declare_parameter<double>("max_clip_s", 60.0);
    cfg_.extra_topics =
      declare_parameter<std::vector<std::string>>("extra_topics", std::vector<std::string>{});

    const std::string mode_str = declare_parameter<std::string>("mode", "SHADOW_RING");
    const std::string profile_str = declare_parameter<std::string>("profile", "training_full");
    active_profile_ = parse_profile(profile_str);
    const RecorderMode mode = parse_mode(mode_str);

    meta_.session_id = declare_parameter<std::string>("session_id", "ros_session");
    meta_.vehicle_id = declare_parameter<std::string>("vehicle_id", "test_car_01");

    const std::string command_topic =
      declare_parameter<std::string>("command_topic", "/e2e/recorder/command");
    const std::string status_topic =
      declare_parameter<std::string>("status_topic", "/e2e/recorder/status");
    const std::string bookmark_topic =
      declare_parameter<std::string>("bookmark_topic", "/e2e/bookmarks");

    recorder_ = std::make_unique<RingRecorder>(cfg_);
    std::string err;
    if (!recorder_->start(mode, active_profile_, meta_, steady_monotonic_ns(), &err)) {
      RCLCPP_WARN(get_logger(), "Recorder initial start warning: %s", err.c_str());
    }

    pub_status_ = create_publisher<std_msgs::msg::String>(status_topic, rclcpp::QoS(10));

    sub_cmd_ = create_subscription<std_msgs::msg::String>(
      command_topic, rclcpp::QoS(10).reliable(),
      [this](const std_msgs::msg::String::ConstSharedPtr msg) { on_command(msg->data); });

    sub_bookmark_ = create_subscription<std_msgs::msg::String>(
      bookmark_topic, rclcpp::QoS(10).reliable(),
      [this](const std_msgs::msg::String::ConstSharedPtr msg) {
        const std::string label = msg->data.empty() ? "bookmark" : msg->data;
        recorder_->trigger_event(label, steady_monotonic_ns(), {"ros-bookmark"});
        publish_status();
      });

    // Immediate discovery + periodic 1.0s discovery for late-joining publishers.
    discover_and_subscribe();
    discover_timer_ = create_wall_timer(
      std::chrono::seconds(1), [this]() { discover_and_subscribe(); });

    tick_timer_ = create_wall_timer(
      std::chrono::milliseconds(500), [this]() {
        const auto flushed = recorder_->tick(steady_monotonic_ns());
        if (!flushed.empty()) {
          for (const auto & c : flushed) {
            RCLCPP_INFO(
              get_logger(), "Flushed clip #%lu (%s): %s (%lu msgs, %lu B)",
              static_cast<unsigned long>(c.seq), c.reason.c_str(), c.mcap_path.c_str(),
              static_cast<unsigned long>(c.message_count),
              static_cast<unsigned long>(c.byte_size));
          }
        }
        publish_status();
      });

    RCLCPP_INFO(
      get_logger(), "e2e_recorder_node ready (bag_dir=%s, mode=%s, profile=%s)",
      cfg_.bag_dir.c_str(), mode_str.c_str(), to_string(active_profile_));
  }

  ~RecorderRosNode() override { recorder_->stop(nullptr); }

private:
  std::unordered_set<std::string> desired_topics() const
  {
    std::unordered_set<std::string> out;
    const auto custom = recorder_->custom_topics();
    if (!custom.empty()) {
      for (const auto & t : custom) {
        if (!t.empty()) out.insert(t);
      }
      out.insert("/e2e/bookmarks");
      out.insert("/e2e/shadow/metrics");
      out.insert("/e2e/bridge/metrics");
      out.insert("/e2e/safety/state");
      return out;
    }
    for (const auto & t : profile_topics(active_profile_)) {
      out.insert(t);
    }
    for (const auto & t : cfg_.extra_topics) {
      if (!t.empty()) out.insert(t);
    }
    return out;
  }

  rclcpp::QoS match_publisher_qos(const std::string & topic) const
  {
    rclcpp::QoS qos(10);
    bool any_best_effort = false;
    bool any_transient = false;
    try {
      const auto infos = this->get_publishers_info_by_topic(topic);
      for (const auto & info : infos) {
        const auto & prof = info.qos_profile();
        if (prof.reliability() == rclcpp::ReliabilityPolicy::BestEffort) {
          any_best_effort = true;
        }
        if (prof.durability() == rclcpp::DurabilityPolicy::TransientLocal) {
          any_transient = true;
        }
      }
    } catch (const std::exception &) {
      // Fall back to best-effort volatile if endpoint info lookup fails.
      any_best_effort = true;
    }
    if (any_best_effort) {
      qos.best_effort();
    } else {
      qos.reliable();
    }
    if (any_transient) {
      qos.transient_local();
    } else {
      qos.durability_volatile();
    }
    return qos;
  }

  void discover_and_subscribe()
  {
    const auto desired = desired_topics();
    std::map<std::string, std::vector<std::string>> graph;
    try {
      graph = this->get_topic_names_and_types();
    } catch (const std::exception & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Topic discovery failed: %s", ex.what());
      return;
    }

    std::lock_guard<std::mutex> lock(subs_mutex_);
    // Prune subscriptions no longer allowed by the active profile / custom topic list.
    for (auto it = subs_.begin(); it != subs_.end();) {
      if (desired.find(it->first) == desired.end()) {
        RCLCPP_INFO(get_logger(), "Unsubscribing topic %s", it->first.c_str());
        subscribed_topics_.erase(it->first);
        it = subs_.erase(it);
      } else {
        ++it;
      }
    }
    for (const auto & [topic, types] : graph) {
      if (types.empty()) continue;
      if (desired.find(topic) == desired.end()) continue;
      if (subs_.find(topic) != subs_.end()) continue;

      const std::string & type_name = types.front();
      const auto qos = match_publisher_qos(topic);
      const uint16_t schema_id = recorder_->register_schema(type_name, "ros2msg", {});
      recorder_->register_channel(schema_id, topic, "cdr");

      try {
        auto sub = create_generic_subscription(
          topic, type_name, qos,
          [this, topic](std::shared_ptr<rclcpp::SerializedMessage> msg) {
            const uint64_t now = steady_monotonic_ns();
            const auto & rcl_msg = msg->get_rcl_serialized_message();
            recorder_->push_message(topic, now, now, rcl_msg.buffer, rcl_msg.buffer_length);
          });
        subs_[topic] = sub;
        subscribed_topics_.insert(topic);
        RCLCPP_INFO(get_logger(), "Recording topic %s [%s]", topic.c_str(), type_name.c_str());
      } catch (const std::exception & ex) {
        RCLCPP_WARN(
          get_logger(), "Failed generic subscription for %s [%s]: %s",
          topic.c_str(), type_name.c_str(), ex.what());
      }
    }
  }

  void on_command(const std::string & payload)
  {
    const std::string cmd = json_get_string(payload, "cmd");
    if (cmd == "start") {
      const std::string mode_s = json_get_string(payload, "mode");
      const std::string prof_s = json_get_string(payload, "profile");
      const std::string sess_s = json_get_string(payload, "session_id");
      const auto topics = json_get_string_array(payload, "topics");
      const RecorderMode m = mode_s.empty() ? RecorderMode::SHADOW_RING : parse_mode(mode_s);
      if (prof_s == "custom" || !topics.empty()) {
        recorder_->set_custom_topics(topics);
      } else if (!prof_s.empty()) {
        recorder_->set_custom_topics({});
        active_profile_ = parse_profile(prof_s);
      }
      if (!sess_s.empty()) meta_.session_id = sess_s;
      std::string err;
      if (!recorder_->start(m, active_profile_, meta_, steady_monotonic_ns(), &err)) {
        RCLCPP_ERROR(get_logger(), "Recorder start failed: %s", err.c_str());
      } else {
        discover_and_subscribe();
      }
      publish_status();
    } else if (cmd == "set_topics") {
      const auto topics = json_get_string_array(payload, "topics");
      recorder_->set_custom_topics(topics);
      discover_and_subscribe();
      publish_status();
    } else if (cmd == "stop") {
      std::string err;
      if (!recorder_->stop(&err)) {
        RCLCPP_ERROR(get_logger(), "Recorder stop warning: %s", err.c_str());
      }
      publish_status();
    } else if (cmd == "bookmark") {
      std::string label = json_get_string(payload, "label");
      if (label.empty()) label = "bookmark";
      auto tags = json_get_string_array(payload, "tags");
      if (tags.empty()) tags.push_back("ui");
      recorder_->trigger_event(label, steady_monotonic_ns(), tags);
      publish_status();
    } else if (cmd == "triggers") {
      double pre_s = 0.0, post_s = 0.0, ade = 0.0, fde = 0.0, lat = 0.0;
      json_get_double(payload, "pre_s", pre_s);
      json_get_double(payload, "post_s", post_s);
      json_get_double(payload, "ade_thresh_m", ade);
      if (!json_get_double(payload, "fde_2s_thresh_m", fde)) {
        json_get_double(payload, "fde_3s_thresh_m", fde);
      }
      json_get_double(payload, "lat_err_1s_thresh_m", lat);
      recorder_->update_triggers(pre_s, post_s, ade, fde, lat);
      publish_status();
    }
  }

  void publish_status()
  {
    std::vector<std::string> topics;
    {
      std::lock_guard<std::mutex> lock(subs_mutex_);
      topics.assign(subscribed_topics_.begin(), subscribed_topics_.end());
    }
    std::sort(topics.begin(), topics.end());
    std_msgs::msg::String msg;
    msg.data = recorder_->status_json(topics);
    pub_status_->publish(msg);
  }

  RecorderConfig cfg_;
  RecorderProfile active_profile_{RecorderProfile::TRAINING_FULL};
  ShadowSessionMetadata meta_;
  std::unique_ptr<RingRecorder> recorder_;

  std::mutex subs_mutex_;
  std::unordered_map<std::string, rclcpp::GenericSubscription::SharedPtr> subs_;
  std::unordered_set<std::string> subscribed_topics_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_cmd_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_bookmark_;
  rclcpp::TimerBase::SharedPtr discover_timer_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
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
