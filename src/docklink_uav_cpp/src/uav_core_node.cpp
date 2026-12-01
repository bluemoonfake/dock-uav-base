#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "px4_msgs/msg/vehicle_global_position.hpp"
#include "px4_msgs/msg/vehicle_local_position.hpp"
#include "px4_msgs/msg/input_rc.hpp"

#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"

#include "docklink_interfaces/msg/link_gps.hpp"
#include "docklink_interfaces/msg/link_status.hpp"
#include "docklink_interfaces/srv/set_link_status.hpp"

namespace
{
float nanFloat()
{
  // Use NaN for unavailable float measurements.
  return std::numeric_limits<float>::quiet_NaN();
}
int64_t epochNanoseconds(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec <= 0 || stamp.nanosec >= 1000000000U) {
    return 0;
  }
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

std::array<double, 9> nedToEnu(const std::array<double, 9> & c)
{
  return {c[4], c[3], -c[5], c[1], c[0], -c[2], -c[7], -c[6], c[8]};
}
}  // namespace

class UavCoreNode : public rclcpp::Node
{
public:
  using VehicleGlobalPosition = px4_msgs::msg::VehicleGlobalPosition;
  using VehicleLocalPosition = px4_msgs::msg::VehicleLocalPosition;
  using InputRc = px4_msgs::msg::InputRc;

  using LinkGps = docklink_interfaces::msg::LinkGps;
  using LinkStatus = docklink_interfaces::msg::LinkStatus;
  using SetLinkStatus = docklink_interfaces::srv::SetLinkStatus;
  using NavSatFix = sensor_msgs::msg::NavSatFix;
  using NavSatStatus = sensor_msgs::msg::NavSatStatus;
  using TargetVelocity = geometry_msgs::msg::TwistWithCovarianceStamped;

  UavCoreNode()
  : Node("uav_core_node")
  {
    // Load parameters from YAML or launch and use the declared defaults for missing values.
    uav_id_ = this->declare_parameter<std::string>("uav_id", "uav_01");
    dock_id_ = this->declare_parameter<std::string>("dock_id", "dock_01");

    gps_topic_ = this->declare_parameter<std::string>("gps_topic", "/uav/uav_01/gps");
    status_topic_ = this->declare_parameter<std::string>("status_topic", "/uav/uav_01/status");

    dock_gps_topic_ = this->declare_parameter<std::string>("dock_gps_topic", "/dock/dock_01/gps");
    dock_status_topic_ = this->declare_parameter<std::string>("dock_status_topic", "/dock/dock_01/status");
    target_gps_topic_ = this->declare_parameter<std::string>("target_gps_topic", "/target/gps");

    const auto velocity_topic = this->declare_parameter<std::string>(
      "target_velocity_topic", "/target/velocity");
    const auto gnss_topic = this->declare_parameter<std::string>("target_gnss_topic", "/target/gnss");
    target_enu_frame_ = this->declare_parameter<std::string>("target_enu_frame", "dock_gnss_enu");
    gnss_clocks_synchronized_ = this->declare_parameter<bool>("gnss_clocks_synchronized", false);
    allow_unverified_legacy_fix_ = this->declare_parameter<bool>("allow_unverified_legacy_fix", true);
    gnss_max_age_s_ = this->declare_parameter<double>("gnss_max_age_s", 0.5);
    gnss_future_tolerance_s_ = this->declare_parameter<double>("gnss_future_tolerance_s", 0.05);
    if (!std::isfinite(gnss_max_age_s_) || gnss_max_age_s_ <= 0 ||
      !std::isfinite(gnss_future_tolerance_s_) || gnss_future_tolerance_s_ < 0)
    {
      throw std::invalid_argument("invalid GNSS age bounds");
    }

    status_period_s_ = this->declare_parameter<double>("status_period_s", 1.0);
    gps_timeout_s_ = this->declare_parameter<double>("gps_timeout_s", 3.0);
    peer_timeout_s_ = this->declare_parameter<double>("peer_timeout_s", 3.0);

    px4_global_position_topic_ =
      this->declare_parameter<std::string>("px4_global_position_topic", "/fmu/out/vehicle_global_position");

    px4_local_position_topic_ =
      this->declare_parameter<std::string>("px4_local_position_topic", "/fmu/out/vehicle_local_position_v1");

    px4_input_rc_topic_ =
      this->declare_parameter<std::string>("px4_input_rc_topic", "/fmu/out/input_rc");

    wanna_takeoff_rc_enabled_ =
      this->declare_parameter<bool>("wanna_takeoff_rc_enabled", true);

    wanna_takeoff_channel_index_ =
      this->declare_parameter<int>("wanna_takeoff_channel_index", 6);

    wanna_takeoff_pwm_threshold_ =
      this->declare_parameter<int>("wanna_takeoff_pwm_threshold", 1700);

    wanna_takeoff_require_rc_ok_ =
      this->declare_parameter<bool>("wanna_takeoff_require_rc_ok", true);

    // Publish the UAV's DockLink GNSS data and status.
    gps_pub_ = this->create_publisher<LinkGps>(gps_topic_, rclcpp::SensorDataQoS());
    status_pub_ = this->create_publisher<LinkStatus>(status_topic_, 10);
    // Expose Dock GNSS as NavSatFix for consumers that use it.
    target_gps_pub_ = this->create_publisher<NavSatFix>(target_gps_topic_, 10);
    target_velocity_pub_ = this->create_publisher<TargetVelocity>(
      velocity_topic, rclcpp::SensorDataQoS());
    target_gnss_pub_ = this->create_publisher<LinkGps>(gnss_topic, rclcpp::SensorDataQoS());

    // Read PX4 global position for /uav/uav_01/gps.
    px4_global_sub_ = this->create_subscription<VehicleGlobalPosition>(
      px4_global_position_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&UavCoreNode::onVehicleGlobalPosition, this, std::placeholders::_1));

    // Read PX4 local velocity to publish with global position.
    px4_local_sub_ = this->create_subscription<VehicleLocalPosition>(
      px4_local_position_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&UavCoreNode::onVehicleLocalPosition, this, std::placeholders::_1));

    // Read PX4 RC input to detect WANNA_TAKEOFF.
    px4_rc_sub_ = this->create_subscription<InputRc>(
      px4_input_rc_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&UavCoreNode::onInputRc, this, std::placeholders::_1));

    // Track Dock GNSS and status to report peer_seen and peer_gps_ok.
    dock_gps_sub_ = this->create_subscription<LinkGps>(
      dock_gps_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&UavCoreNode::onDockGps, this, std::placeholders::_1));

    dock_status_sub_ = this->create_subscription<LinkStatus>(
      dock_status_topic_,
      10,
      std::bind(&UavCoreNode::onDockStatus, this, std::placeholders::_1));

    // Expose a local service for setting UAV status.
    set_status_srv_ = this->create_service<SetLinkStatus>(
      "/uav/" + uav_id_ + "/set_status",
      std::bind(
        &UavCoreNode::onSetStatus,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    // Publish status every status_period_s.
    status_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(status_period_s_ * 1000.0)),
      std::bind(&UavCoreNode::publishStatus, this));

    // Set the initial node status.
    status_ = LinkStatus::UAV_DISARMED;
    reason_ = "boot_disarmed";

    RCLCPP_INFO(
      this->get_logger(),
      "UavCoreNode started uav_id=%s dock_id=%s",
      uav_id_.c_str(),
      dock_id_.c_str());
  }

private:
  std::string uav_id_;
  std::string dock_id_;

  std::string gps_topic_;
  std::string status_topic_;
  std::string dock_gps_topic_;
  std::string dock_status_topic_;
  std::string target_gps_topic_;

  std::string px4_global_position_topic_;
  std::string px4_local_position_topic_;
  std::string px4_input_rc_topic_;

  double status_period_s_{1.0};
  double gps_timeout_s_{3.0};
  double peer_timeout_s_{3.0};

  bool wanna_takeoff_rc_enabled_{true};
  int wanna_takeoff_channel_index_{8};
  int wanna_takeoff_pwm_threshold_{1700};
  bool wanna_takeoff_require_rc_ok_{true};

  uint32_t gps_seq_{0};
  uint32_t status_seq_{0};

  uint8_t status_{LinkStatus::UAV_DISARMED};
  uint8_t manual_status_{LinkStatus::UAV_DISARMED};
  std::string reason_{"boot_disarmed"};

  bool px4_global_seen_{false};
  bool px4_global_ok_{false};
  rclcpp::Time last_px4_global_rx_time_;

  bool velocity_seen_{false};
  bool velocity_valid_{false};
  float vel_n_m_s_{nanFloat()};
  float vel_e_m_s_{nanFloat()};
  float vel_d_m_s_{nanFloat()};

  bool dock_gps_seen_{false};
  bool dock_gps_ok_{false};
  std::chrono::steady_clock::time_point last_dock_gps_rx_time_;
  int64_t last_dock_measurement_ns_{0};
  double dock_gps_age_at_rx_s_{0.0};
  bool dock_gps_age_valid_{false};
  bool gnss_clocks_synchronized_{false};
  bool allow_unverified_legacy_fix_{true};
  double gnss_max_age_s_{0.5};
  double gnss_future_tolerance_s_{0.05};
  std::string target_enu_frame_;
  rclcpp::Clock system_clock_{RCL_SYSTEM_TIME};

  bool dock_status_seen_{false};
  bool dock_status_ok_{false};
  rclcpp::Time last_dock_status_rx_time_;

  bool wanna_takeoff_rc_active_{false};

  rclcpp::Publisher<LinkGps>::SharedPtr gps_pub_;
  rclcpp::Publisher<LinkStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<NavSatFix>::SharedPtr target_gps_pub_;
  rclcpp::Publisher<TargetVelocity>::SharedPtr target_velocity_pub_;
  rclcpp::Publisher<LinkGps>::SharedPtr target_gnss_pub_;

  rclcpp::Subscription<VehicleGlobalPosition>::SharedPtr px4_global_sub_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr px4_local_sub_;
  rclcpp::Subscription<InputRc>::SharedPtr px4_rc_sub_;

  rclcpp::Subscription<LinkGps>::SharedPtr dock_gps_sub_;
  rclcpp::Subscription<LinkStatus>::SharedPtr dock_status_sub_;

  rclcpp::Service<SetLinkStatus>::SharedPtr set_status_srv_;
  rclcpp::TimerBase::SharedPtr status_timer_;

private:
  void onVehicleGlobalPosition(const VehicleGlobalPosition::SharedPtr msg)
  {
    // Record PX4 global position reception for the freshness check.
    px4_global_seen_ = true;
    last_px4_global_rx_time_ = this->now();

    // Require PX4 latitude, longitude, and altitude validity and reject dead reckoning.
    px4_global_ok_ = msg->lat_lon_valid && msg->alt_valid && !msg->dead_reckoning;

    if (!px4_global_ok_) {
      return;
    }

    // Convert PX4 global position to the shared DockLink GPS message.
    LinkGps out;
    out.interface_version = LinkGps::INTERFACE_VERSION;
    out.self_id = uav_id_;
    out.frame_id = "wgs84";
    out.source = "px4_vehicle_global_position";
    out.receive_stamp = this->now();
    out.measurement_age_s = NAN;
    out.ground_speed_m_s = out.sacc_m_s = out.course_deg = out.course_accuracy_deg =
      out.heading_accuracy_deg = nanFloat();
    out.seq = gps_seq_++;
    out.gps_ok = true;
    out.position_valid = true;
    out.fix_type = LinkGps::FIX_3D;

    out.latitude_deg = msg->lat;
    out.longitude_deg = msg->lon;
    out.altitude_amsl_m = static_cast<double>(msg->alt);
    out.altitude_ellipsoid_m = static_cast<double>(msg->alt_ellipsoid);

    // Use the latest valid VehicleLocalPosition velocity.
    out.velocity_valid = velocity_valid_;
    out.horizontal_velocity_valid = velocity_valid_;
    out.vertical_velocity_valid = velocity_valid_;
    out.vel_n_m_s = velocity_valid_ ? vel_n_m_s_ : nanFloat();
    out.vel_e_m_s = velocity_valid_ ? vel_e_m_s_ : nanFloat();
    out.vel_d_m_s = velocity_valid_ ? vel_d_m_s_ : nanFloat();
    // NED down is positive, so climb rate is -vel_d.
    out.climb_m_s = velocity_valid_ ? -vel_d_m_s_ : nanFloat();

    // PX4 heading is unavailable in this path.
    out.heading_valid = false;
    out.heading_deg = nanFloat();

    // PX4 reports horizontal and vertical errors as eph and epv.
    out.eph_m = msg->eph;
    out.epv_m = msg->epv;
    out.reason = velocity_valid_ ? "px4_global_with_local_velocity" : "px4_global_no_velocity";

    // Publish UAV GPS on the configured topic, which defaults to /uav/uav_01/gps.
    gps_pub_->publish(out);
  }

  void onVehicleLocalPosition(const VehicleLocalPosition::SharedPtr msg)
  {
    // Cache velocity for publication by onVehicleGlobalPosition().
    velocity_seen_ = true;
    velocity_valid_ = msg->v_xy_valid && msg->v_z_valid;

    // Reset the velocity fields to NaN when PX4 reports invalid velocity.
    if (!velocity_valid_) {
      vel_n_m_s_ = nanFloat();
      vel_e_m_s_ = nanFloat();
      vel_d_m_s_ = nanFloat();
      return;
    }

    // PX4 local velocity uses vx north, vy east, and vz down.
    vel_n_m_s_ = msg->vx;
    vel_e_m_s_ = msg->vy;
    vel_d_m_s_ = msg->vz;
  }

  // void onInputRc(const InputRc::SharedPtr msg)
  // {
  //   // Ignore RC input when the RC takeoff request feature is disabled.
  //   if (!wanna_takeoff_rc_enabled_) {
  //     return;
  //   }

  //   // Reject RC loss or failsafe when the configuration requires valid RC.
  //   const bool rc_ok = !msg->rc_lost && !msg->rc_failsafe;

  //   if (wanna_takeoff_require_rc_ok_ && !rc_ok) {
  //     wanna_takeoff_rc_active_ = false;
  //     return;
  //   }

  //   // Check channel_index against the PX4 InputRc values array.
  //   if (wanna_takeoff_channel_index_ < 0 ||
  //     wanna_takeoff_channel_index_ >= static_cast<int>(msg->values.size()))
  //   {
  //     wanna_takeoff_rc_active_ = false;
  //     return;
  //   }

  //   // channel_count gives the number of RC channels with data.
  //   if (wanna_takeoff_channel_index_ >= static_cast<int>(msg->channel_count)) {
  //     wanna_takeoff_rc_active_ = false;
  //     return;
  //   }

  //   // Report a takeoff request when the configured channel reaches the PWM threshold.
  //   const uint16_t pwm = msg->values[static_cast<size_t>(wanna_takeoff_channel_index_)];
  //   wanna_takeoff_rc_active_ = pwm >= static_cast<uint16_t>(wanna_takeoff_pwm_threshold_);
  // }
  void onInputRc(const InputRc::SharedPtr msg)
  {
    if (!wanna_takeoff_rc_enabled_) {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "InputRc received but wanna_takeoff_rc_enabled=false");
      return;
    }

    // RCLCPP_INFO_THROTTLE(
    //   this->get_logger(), *this->get_clock(), 1000,
    //   "InputRc rx: lost=%d failsafe=%d channel_count=%u input_source=%u ch_index=%d ch1=%u ch2=%u ch3=%u ch4=%u ch5=%u ch6=%u ch7=%u",
    //   msg->rc_lost,
    //   msg->rc_failsafe,
    //   static_cast<unsigned>(msg->channel_count),
    //   static_cast<unsigned>(msg->input_source),
    //   wanna_takeoff_channel_index_,
    //   static_cast<unsigned>(msg->values[0]),
    //   static_cast<unsigned>(msg->values[1]),
    //   static_cast<unsigned>(msg->values[2]),
    //   static_cast<unsigned>(msg->values[3]),
    //   static_cast<unsigned>(msg->values[4]),
    //   static_cast<unsigned>(msg->values[5]),
    //   static_cast<unsigned>(msg->values[6]));

    const bool rc_ok = !msg->rc_lost && !msg->rc_failsafe;

    if (wanna_takeoff_require_rc_ok_ && !rc_ok) {
      wanna_takeoff_rc_active_ = false;
      return;
    }

    if (wanna_takeoff_channel_index_ < 0 ||
      wanna_takeoff_channel_index_ >= static_cast<int>(msg->values.size()))
    {
      wanna_takeoff_rc_active_ = false;
      return;
    }

    if (wanna_takeoff_channel_index_ >= static_cast<int>(msg->channel_count)) {
      // RCLCPP_WARN_THROTTLE(
      //   this->get_logger(), *this->get_clock(), 2000,
      //   "RC channel index %d out of real channel_count=%u. Note: CH6=index 5, CH7=index 6.",
      //   wanna_takeoff_channel_index_,
      //   static_cast<unsigned>(msg->channel_count));

      wanna_takeoff_rc_active_ = false;
      return;
    }

    const uint16_t pwm = msg->values[static_cast<size_t>(wanna_takeoff_channel_index_)];
    wanna_takeoff_rc_active_ = pwm >= static_cast<uint16_t>(wanna_takeoff_pwm_threshold_);

    // RCLCPP_INFO_THROTTLE(
    //   this->get_logger(), *this->get_clock(), 1000,
    //   "RC wanna_takeoff: index=%d pwm=%u threshold=%d active=%d",
    //   wanna_takeoff_channel_index_,
    //   static_cast<unsigned>(pwm),
    //   wanna_takeoff_pwm_threshold_,
    //   wanna_takeoff_rc_active_);
  }
  void onDockGps(const LinkGps::SharedPtr gps)
  {
    if (gps->self_id != dock_id_ || gps->interface_version != LinkGps::INTERFACE_VERSION) {
      return;
    }

    const auto steady_now = std::chrono::steady_clock::now();
    const auto now = system_clock_.now();
    const auto epoch = gps->timestamp_valid ? epochNanoseconds(gps->stamp) : 0;
    const double age_s = epoch > 0 ? (now.nanoseconds() - epoch) * 1e-9 : NAN;
    gps->timestamp_valid = epoch > 0;
    gps->uav_receive_stamp = now;
    gps->measurement_age_valid = gnss_clocks_synchronized_ && gps->timestamp_valid;
    gps->measurement_age_s = gps->measurement_age_valid ? age_s : NAN;
    gps->measurement_fresh = gps->measurement_age_valid &&
      age_s >= -gnss_future_tolerance_s_ && age_s <= gnss_max_age_s_;

    if (epoch > 0 && epoch <= last_dock_measurement_ns_) {
      RCLCPP_WARN_THROTTLE(get_logger(), system_clock_, 5000, "Duplicate or reordered Dock GNSS epoch");
      return;
    }
    // Future/stale samples must not establish the ordering watermark on a trusted clock.
    if (epoch > 0 && (!gnss_clocks_synchronized_ || gps->measurement_fresh)) {
      last_dock_measurement_ns_ = epoch;
    }
    const bool legacy_fix = !gnss_clocks_synchronized_ && allow_unverified_legacy_fix_ &&
      (gps->source == "gpsd" || gps->source == "fake");

    dock_gps_seen_ = true;
    last_dock_gps_rx_time_ = steady_now;
    dock_gps_age_valid_ = gps->measurement_age_valid;
    dock_gps_age_at_rx_s_ = gps->measurement_age_s;
    dock_gps_ok_ = gps->gps_ok && gps->position_valid &&
      (gps->measurement_fresh || legacy_fix);

    if (gps->measurement_age_valid) {
      const auto dock_tx = epochNanoseconds(gps->dock_publish_stamp);
      const auto dock_rx = epochNanoseconds(gps->receive_stamp);
      RCLCPP_INFO_THROTTLE(
        get_logger(), system_clock_, 5000,
        "Dock GNSS measurement age=%.1f ms fresh=%d receiver-to-Dock-publish=%.1f ms "
        "Dock-publish-to-UAV=%.1f ms",
        age_s * 1000, gps->measurement_fresh,
        dock_rx > 0 && dock_tx >= dock_rx ? (dock_tx - dock_rx) * 1e-6 : NAN,
        dock_tx > 0 ? (now.nanoseconds() - dock_tx) * 1e-6 : NAN);
    } else if (!legacy_fix) {
      RCLCPP_WARN_THROTTLE(get_logger(), system_clock_, 5000, "Dock GNSS measurement age unavailable");
    }

    target_gnss_pub_->publish(*gps);
    // The existing 3D target consumer projects altitude directly.
    if (dock_gps_ok_ && std::isfinite(gps->latitude_deg) && std::isfinite(gps->longitude_deg) &&
      std::abs(gps->latitude_deg) <= 90 && std::abs(gps->longitude_deg) <= 180 &&
      std::isfinite(gps->altitude_ellipsoid_m))
    {
      publishTargetGpsFromDock(*gps);
    }
    if (gps->measurement_fresh && gps->horizontal_velocity_valid && gps->vertical_velocity_valid &&
      std::isfinite(gps->vel_n_m_s) && std::isfinite(gps->vel_e_m_s) &&
      std::isfinite(gps->vel_d_m_s))
    {
      publishTargetVelocity(*gps);
    }
  }

  void publishTargetGpsFromDock(const LinkGps & gps)
  {
    NavSatFix out;
    out.header.stamp = gps.stamp;
    out.header.frame_id = gps.frame_id.empty() ? "wgs84" : gps.frame_id;
    out.status.status = NavSatStatus::STATUS_FIX;
    out.status.service = gps.source == "gpsd" ? NavSatStatus::SERVICE_GPS : 0;
    out.latitude = gps.latitude_deg;
    out.longitude = gps.longitude_deg;
    out.altitude = gps.altitude_ellipsoid_m;
    out.position_covariance_type = NavSatFix::COVARIANCE_TYPE_UNKNOWN;
    if (gps.position_covariance_valid) {
      out.position_covariance = nedToEnu(gps.position_covariance);
      out.position_covariance_type = NavSatFix::COVARIANCE_TYPE_KNOWN;
    }
    target_gps_pub_->publish(out);
  }

  void publishTargetVelocity(const LinkGps & gps)
  {
    TargetVelocity out;
    out.header.stamp = gps.stamp;
    out.header.frame_id = target_enu_frame_;
    out.twist.twist.linear.x = gps.vel_e_m_s;
    out.twist.twist.linear.y = gps.vel_n_m_s;
    out.twist.twist.linear.z = -gps.vel_d_m_s;
    out.twist.twist.angular.x = NAN;
    out.twist.twist.angular.y = NAN;
    out.twist.twist.angular.z = NAN;
    out.twist.covariance.fill(NAN);
    if (gps.velocity_covariance_valid) {
      const auto linear = nedToEnu(gps.velocity_covariance);
      for (size_t row = 0; row < 3; ++row) {
        for (size_t col = 0; col < 3; ++col) {
          out.twist.covariance[row * 6 + col] = linear[row * 3 + col];
        }
      }
    }
    target_velocity_pub_->publish(out);
  }

  void onDockStatus(const LinkStatus::SharedPtr msg)
  {
    // Accept status only from the configured Dock.
    if (msg->self_id != dock_id_) {
      return;
    }

    // Save Dock online status for peer_status_ok.
    dock_status_seen_ = true;
    dock_status_ok_ = msg->online;
    last_dock_status_rx_time_ = this->now();
  }

  void onSetStatus(
    const std::shared_ptr<SetLinkStatus::Request> request,
    std::shared_ptr<SetLinkStatus::Response> response)
  {
    // Accept only valid UAV status values.
    if (
      request->status != LinkStatus::UAV_APPROACHING &&
      request->status != LinkStatus::UAV_DISARMED &&
      request->status != LinkStatus::UAV_WANNA_TAKEOFF)
    {
      response->accepted = false;
      response->reason = "invalid_uav_status";
      return;
    }

    // Use manual_status_ as the base status, with a temporary override for an RC takeoff request.
    manual_status_ = request->status;
    status_ = request->status;
    reason_ = request->reason.empty() ? "set_status" : request->reason;

    response->accepted = true;
    response->reason = "accepted";
  }

  bool px4GlobalFresh() const
  {
    // UAV GPS is fresh when the last PX4 global position arrived within the timeout.
    if (!px4_global_seen_) {
      return false;
    }
    return (this->now() - last_px4_global_rx_time_).seconds() <= gps_timeout_s_;
  }

  bool dockGpsFresh() const
  {
    // Dock GPS reception is fresh for peer_timeout_s after the last /dock/.../gps message.
    if (!dock_gps_seen_) {
      return false;
    }
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_dock_gps_rx_time_).count() <= peer_timeout_s_;
  }

  bool dockStatusFresh() const
  {
    // Dock status is fresh for peer_timeout_s after the last /dock/.../status message.
    if (!dock_status_seen_) {
      return false;
    }
    return (this->now() - last_dock_status_rx_time_).seconds() <= peer_timeout_s_;
  }

  void publishStatus()
  {
    // An active RC takeoff request takes priority over manual status.
    if (wanna_takeoff_rc_active_) {
      status_ = LinkStatus::UAV_WANNA_TAKEOFF;
      reason_ = "rc_wanna_takeoff";
    } else {
      status_ = manual_status_;
      if (reason_ == "rc_wanna_takeoff") {
        reason_ = "manual_status";
      }
    }

    // Build the UAV status message with Dock peer health.
    LinkStatus msg;
    msg.interface_version = LinkStatus::INTERFACE_VERSION;
    msg.self_id = uav_id_;
    msg.peer_id = dock_id_;
    msg.stamp = this->now();
    msg.seq = status_seq_++;
    msg.role = LinkStatus::ROLE_UAV;
    msg.status = status_;
    msg.online = true;
    msg.gps_ok = px4GlobalFresh() && px4_global_ok_;
    msg.peer_seen = dockStatusFresh() || dockGpsFresh();
    const double since_dock_gps_rx = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_dock_gps_rx_time_).count();
    msg.peer_gps_ok = dockGpsFresh() && dock_gps_ok_ &&
      (!dock_gps_age_valid_ || dock_gps_age_at_rx_s_ + since_dock_gps_rx <= gnss_max_age_s_);
    msg.peer_status_ok = dockStatusFresh() && dock_status_ok_;
    msg.reason = reason_;

    // Publish status periodically on /uav/uav_01/status by default.
    status_pub_->publish(msg);
  }
};

int main(int argc, char ** argv)
{
  // Run the standard ROS 2 C++ node lifecycle.
  rclcpp::init(argc, argv);
  auto node = std::make_shared<UavCoreNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
