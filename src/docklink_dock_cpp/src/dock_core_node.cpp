#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "docklink_interfaces/msg/link_gps.hpp"
#include "docklink_interfaces/msg/link_status.hpp"
#include "docklink_interfaces/srv/set_link_status.hpp"

class DockCoreNode : public rclcpp::Node
{
public:
  using LinkGps = docklink_interfaces::msg::LinkGps;
  using LinkStatus = docklink_interfaces::msg::LinkStatus;
  using SetLinkStatus = docklink_interfaces::srv::SetLinkStatus;

  DockCoreNode()
  : Node("dock_core_node")
  {
    // Load parameters from YAML or launch and use the declared defaults for missing values.
    dock_id_ = this->declare_parameter<std::string>("dock_id", "dock_01");
    uav_id_ = this->declare_parameter<std::string>("uav_id", "uav_01");

    gps_raw_topic_ = this->declare_parameter<std::string>("gps_raw_topic", "/dock/dock_01/gps_raw");
    gps_out_topic_ = this->declare_parameter<std::string>("gps_out_topic", "/dock/dock_01/gps");
    status_topic_ = this->declare_parameter<std::string>("status_topic", "/dock/dock_01/status");

    status_period_s_ = this->declare_parameter<double>("status_period_s", 1.0);
    gps_timeout_s_ = this->declare_parameter<double>("gps_timeout_s", 3.0);
    auto_ready_from_gps_ = this->declare_parameter<bool>("auto_ready_from_gps", true);

    // Publish Dock GNSS data and status.
    gps_pub_ = this->create_publisher<LinkGps>(gps_out_topic_, rclcpp::SensorDataQoS());
    status_pub_ = this->create_publisher<LinkStatus>(status_topic_, 10);

    // Subscribe to the local GNSS adapter.
    gps_sub_ = this->create_subscription<LinkGps>(
      gps_raw_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&DockCoreNode::onGpsRaw, this, std::placeholders::_1));

    // Expose a local service for setting Dock status.
    set_status_srv_ = this->create_service<SetLinkStatus>(
      "/dock/" + dock_id_ + "/set_status",
      std::bind(
        &DockCoreNode::onSetStatus,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    // Publish status every status_period_s.
    status_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(status_period_s_ * 1000.0)),
      std::bind(&DockCoreNode::publishStatus, this));

    // Set the initial node status.
    status_ = LinkStatus::DOCK_NOT_READY;
    reason_ = "boot_not_ready";

    RCLCPP_INFO(this->get_logger(), "DockCoreNode started dock_id=%s", dock_id_.c_str());
  }

private:
  std::string dock_id_;
  std::string uav_id_;
  std::string gps_raw_topic_;
  std::string gps_out_topic_;
  std::string status_topic_;

  double status_period_s_{1.0};
  double gps_timeout_s_{3.0};
  bool auto_ready_from_gps_{true};

  uint32_t status_seq_{0};
  uint8_t status_{LinkStatus::DOCK_NOT_READY};
  std::string reason_{"boot_not_ready"};

  bool gps_seen_{false};
  bool gps_ok_{false};
  std::chrono::steady_clock::time_point last_gps_rx_time_;
  rclcpp::Clock system_clock_{RCL_SYSTEM_TIME};

  rclcpp::Publisher<LinkGps>::SharedPtr gps_pub_;
  rclcpp::Publisher<LinkStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<LinkGps>::SharedPtr gps_sub_;
  rclcpp::Service<SetLinkStatus>::SharedPtr set_status_srv_;
  rclcpp::TimerBase::SharedPtr status_timer_;

private:
  void onGpsRaw(const LinkGps::SharedPtr msg)
  {
    if (msg->self_id != dock_id_ || msg->interface_version != LinkGps::INTERFACE_VERSION) {
      return;
    }

    gps_seen_ = true;
    gps_ok_ = msg->gps_ok && msg->position_valid;
    last_gps_rx_time_ = std::chrono::steady_clock::now();
    msg->dock_publish_stamp = system_clock_.now();
    gps_pub_->publish(*msg);
  }

  void onSetStatus(
    const std::shared_ptr<SetLinkStatus::Request> request,
    std::shared_ptr<SetLinkStatus::Response> response)
  {
    // Accept only valid Dock status values.
    if (
      request->status != LinkStatus::DOCK_READY &&
      request->status != LinkStatus::DOCK_NOT_READY &&
      request->status != LinkStatus::DOCK_CONTACTED)
    {
      response->accepted = false;
      response->reason = "invalid_dock_status";
      return;
    }

    // Apply the status requested by the caller.
    status_ = request->status;
    reason_ = request->reason.empty() ? "set_status" : request->reason;

    response->accepted = true;
    response->reason = "accepted";
  }

  bool gpsFresh() const
  {
    // GPS is fresh for gps_timeout_s after the last received message.
    if (!gps_seen_) {
      return false;
    }

    return std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_gps_rx_time_).count() <= gps_timeout_s_;
  }

  void publishStatus()
  {
    // Check GNSS freshness before updating Dock status.
    const bool fresh = gpsFresh();

    // With auto-ready enabled, valid fresh GPS sets READY and loss of GPS sets NOT_READY.
    // Preserve DOCK_CONTACTED during automatic status updates.
    if (auto_ready_from_gps_ && status_ != LinkStatus::DOCK_CONTACTED) {
      if (fresh && gps_ok_) {
        status_ = LinkStatus::DOCK_READY;
        reason_ = "gps_ready";
      } else {
        status_ = LinkStatus::DOCK_NOT_READY;
        reason_ = "gps_not_ready";
      }
    }

    // Build the status message for the UAV and other consumers.
    LinkStatus msg;
    msg.interface_version = LinkStatus::INTERFACE_VERSION;
    msg.self_id = dock_id_;
    msg.peer_id = uav_id_;
    msg.stamp = this->now();
    msg.seq = status_seq_++;
    msg.role = LinkStatus::ROLE_DOCK;
    msg.status = status_;
    msg.online = true;
    msg.gps_ok = fresh && gps_ok_;
    // DockCore leaves UAV peer status unset.
    msg.peer_seen = false;
    msg.peer_gps_ok = false;
    msg.peer_status_ok = false;
    msg.reason = reason_;

    // Publish status periodically on /dock/dock_01/status by default.
    status_pub_->publish(msg);
  }
};

int main(int argc, char ** argv)
{
  // Run the standard ROS 2 C++ node lifecycle.
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DockCoreNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
