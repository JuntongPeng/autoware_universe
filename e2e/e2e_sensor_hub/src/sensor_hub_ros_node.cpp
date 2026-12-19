#ifdef E2E_WITH_ROS2

#include "e2e_sensor_hub/local_odom_integrator.hpp"
#include "e2e_sensor_hub/sensor_hub.hpp"
#include "e2e_sensor_hub/shm_ring.hpp"

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

namespace e2e::sensor_hub
{

class SensorHubRosNode : public rclcpp::Node
{
public:
  explicit SensorHubRosNode(const rclcpp::NodeOptions & options)
  : Node("e2e_sensor_hub_node", options)
  {
    ShmRingOptions shm_opts;
    shm_opts.shm_name = declare_parameter<std::string>("shm_name", "/e2e_obs_ring");
    shm_opts.create = true;
    shm_opts.unlink_on_close = false;
    std::string err;
    if (!shm_ring_.open(shm_opts, &err)) {
      RCLCPP_WARN(get_logger(), "ShmObservationRing disabled: %s", err.c_str());
    }

    OdomIntegratorConfig odom_cfg;
    odom_cfg.use_se3 = declare_parameter<bool>("use_se3_odom", false);
    odom_ = std::make_unique<LocalOdomIntegrator>(odom_cfg);

    SensorHubConfig hub_cfg;
    hub_ = std::make_unique<SensorHubCore>(hub_cfg, odom_.get(), shm_ring_.is_open() ? &shm_ring_ : nullptr);

    timer_ = create_wall_timer(
      std::chrono::milliseconds(10), [this]() {
        e2e::ObservationFrame frame;
        hub_->maybe_emit_timer_frame(monotonic_ns(), frame, nullptr);
      });
  }

private:
  static uint64_t monotonic_ns()
  {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
  }

  ShmObservationRing shm_ring_;
  std::unique_ptr<LocalOdomIntegrator> odom_;
  std::unique_ptr<SensorHubCore> hub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace e2e::sensor_hub

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<e2e::sensor_hub::SensorHubRosNode>(rclcpp::NodeOptions{}));
  rclcpp::shutdown();
  return 0;
}

#endif  // E2E_WITH_ROS2
