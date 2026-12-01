#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <limits>
#include <memory>
#include <regex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "docklink_interfaces/msg/link_gps.hpp"

namespace
{
using LinkGps = docklink_interfaces::msg::LinkGps;

std::chrono::milliseconds ms(int value)
{
  // Express timer intervals in milliseconds.
  return std::chrono::milliseconds(value);
}

double nanDouble()
{
  // Use NaN when GPSD omits a double-valued field.
  return std::numeric_limits<double>::quiet_NaN();
}

bool extractNumber(const std::string & line, const std::string & key, double & value)
{
  // Read a numeric field such as "lat":10.762622 from the GPSD JSON.
  const std::regex re("\"" + key + "\"\\s*:\\s*(-?\\d+(?:\\.\\d+)?(?:[eE][+-]?\\d+)?)");
  std::smatch match;
  if (!std::regex_search(line, match, re)) {
    return false;
  }

  try {
    const double parsed = std::stod(match[1].str());
    if (!std::isfinite(parsed) || std::abs(parsed) > std::numeric_limits<float>::max()) {
      return false;
    }
    value = parsed;
    return true;
  } catch (...) {
    return false;
  }
}

bool extractInt(const std::string & line, const std::string & key, int & value)
{
  // Reuse the numeric parser to read the integer GPSD mode.
  double tmp = 0.0;
  if (!extractNumber(line, key, tmp)) {
    return false;
  }
  if (std::trunc(tmp) != tmp || tmp < std::numeric_limits<int>::min() ||
    tmp > std::numeric_limits<int>::max())
  {
    return false;
  }
  value = static_cast<int>(tmp);
  return true;
}

bool measurementTime(const std::string & line, builtin_interfaces::msg::Time & out)
{
  static const std::regex pattern(
    R"regex("time"\s*:\s*"([0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2})(?:\.([0-9]{1,9}))?Z")regex");
  std::smatch match;
  if (!std::regex_search(line, match, pattern)) {
    return false;
  }
  std::tm utc{};
  const auto text = match[1].str();
  if (!strptime(text.c_str(), "%Y-%m-%dT%H:%M:%S", &utc) || utc.tm_sec > 59) {
    return false;
  }
  const auto sec = timegm(&utc);
  char normalized[24]{};
  std::strftime(normalized, sizeof(normalized), "%Y-%m-%dT%H:%M:%S", &utc);
  if (text != normalized || sec <= 0 || sec > std::numeric_limits<int32_t>::max()) {
    return false;
  }
  auto frac = match[2].str();
  frac.resize(9, '0');
  out.sec = static_cast<int32_t>(sec);
  out.nanosec = static_cast<uint32_t>(std::stoul(frac));
  return true;
}

bool hasTpvClass(const std::string & line)
{
  // TPV reports contain the position and velocity used by this bridge.
  return line.find("\"class\":\"TPV\"") != std::string::npos ||
         line.find("\"class\": \"TPV\"") != std::string::npos;
}

}  // namespace

class DockGpsdBridgeNode : public rclcpp::Node
{
public:
  DockGpsdBridgeNode() 
  : Node("dock_gpsd_bridge_node")
  {
    // Load parameters from YAML or launch and use the declared defaults for missing values.
    dock_id_ = this->declare_parameter<std::string>("dock_id", "dock_01");
    gpsd_host_ = this->declare_parameter<std::string>("gpsd_host", "127.0.0.1");
    gpsd_port_ = this->declare_parameter<int>("gpsd_port", 2947);
    gps_raw_topic_ = this->declare_parameter<std::string>("gps_raw_topic", "/dock/dock_01/gps_raw");
    min_fix_type_ = this->declare_parameter<int>("min_fix_type", 2);
    frame_id_ = this->declare_parameter<std::string>("frame_id", "wgs84");

    gps_pub_ = this->create_publisher<LinkGps>(gps_raw_topic_, rclcpp::SensorDataQoS());

    // Check the GPSD connection or read new data every 100 ms.
    timer_ = this->create_wall_timer(ms(100), std::bind(&DockGpsdBridgeNode::tick, this));

    RCLCPP_INFO(
      this->get_logger(),
      "DockGpsdBridgeNode started host=%s port=%d topic=%s",
      gpsd_host_.c_str(),
      gpsd_port_,
      gps_raw_topic_.c_str());
  }

  ~DockGpsdBridgeNode() override
  {
    // Close the GPSD TCP socket when the node exits.
    closeSocket();
  }

private:
  std::string dock_id_;
  std::string gpsd_host_;
  int gpsd_port_{2947};
  std::string gps_raw_topic_;
  int min_fix_type_{2};
  std::string frame_id_;
  builtin_interfaces::msg::Time last_stamp_;
  rclcpp::Clock system_clock_{RCL_SYSTEM_TIME};

  int sock_{-1};
  std::string rx_buffer_;
  uint32_t seq_{0};

  rclcpp::Publisher<LinkGps>::SharedPtr gps_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

private:
  void tick()
  {
    // Reconnect to GPSD when the socket is unavailable.
    if (sock_ < 0) {
      connectGpsd();
      return;
    }

    // Read available GPSD data when connected.
    readGpsd();
  }

  void connectGpsd()
  {
    // Close the previous socket before opening a new connection.
    closeSocket();

    sock_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (sock_ < 0) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "socket() failed");
      return;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(gpsd_port_));

    // gpsd_host accepts an IPv4 address such as 127.0.0.1.
    if (::inet_pton(AF_INET, gpsd_host_.c_str(), &addr.sin_addr) != 1) {
      RCLCPP_WARN(this->get_logger(), "Only IPv4 gpsd_host is supported in this MVP");
      closeSocket();
      return;
    }

    if (::connect(sock_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        3000,
        "connect gpsd failed: %s",
        std::strerror(errno));
      closeSocket();
      return;
    }

    // Use a nonblocking socket so the ROS timer can run while GPSD is idle.
    const int flags = ::fcntl(sock_, F_GETFL, 0);
    if (flags >= 0) {
      ::fcntl(sock_, F_SETFL, flags | O_NONBLOCK);
    }

    // Enable GPSD JSON streaming.
    const char * watch = "?WATCH={\"enable\":true,\"json\":true};\n";
    if (::send(sock_, watch, std::strlen(watch), MSG_NOSIGNAL) !=
      static_cast<ssize_t>(std::strlen(watch)))
    {
      closeSocket();
      return;
    }

    RCLCPP_INFO(this->get_logger(), "Connected to gpsd");
  }

  void readGpsd()
  {
    // Read available chunks from the nonblocking socket.
    char buffer[4096];

    for (int chunk = 0; chunk < 16; ++chunk) {
      const ssize_t n = ::recv(sock_, buffer, sizeof(buffer), 0);

      if (n > 0) {
        // Accumulate partial GPSD lines in rx_buffer_.
        rx_buffer_.append(buffer, static_cast<size_t>(n));
        processLines();
      } else if (n == 0) {
        RCLCPP_WARN(this->get_logger(), "gpsd closed connection");
        closeSocket();
        return;
      } else {
        if (errno == EWOULDBLOCK || errno == EAGAIN) {
          break;
        }

        RCLCPP_WARN(this->get_logger(), "gpsd recv error: %s", std::strerror(errno));
        closeSocket();
        return;
      }
    }

    processLines();
  }

  void processLines()
  {
    // GPSD sends one JSON object per line, separated by '\n'.
    size_t pos = 0;
    while ((pos = rx_buffer_.find('\n')) != std::string::npos) {
      const std::string line = rx_buffer_.substr(0, pos);
      rx_buffer_.erase(0, pos + 1);

      // Parse TPV reports and skip other GPSD messages.
      if (hasTpvClass(line)) {
        parseTpv(line);
      }
    }

    // Bound the buffer if the stream stops sending newlines.
    if (rx_buffer_.size() > 16384) {
      rx_buffer_.clear();
    }
  }

  void parseTpv(const std::string & line)
  {
    // A usable position requires TPV mode, latitude, and longitude.
    int mode = 0;
    double lat = nanDouble();
    double lon = nanDouble();

    if (!extractInt(line, "mode", mode)) {
      return;
    }

    LinkGps msg;
    msg.latitude_deg = msg.longitude_deg = msg.altitude_amsl_m =
      msg.altitude_ellipsoid_m = msg.measurement_age_s = nanDouble();
    msg.vel_n_m_s = msg.vel_e_m_s = msg.vel_d_m_s = msg.climb_m_s =
      msg.ground_speed_m_s = msg.eph_m = msg.epv_m = msg.sacc_m_s = msg.course_deg =
      msg.course_accuracy_deg = msg.heading_deg = msg.heading_accuracy_deg =
      std::numeric_limits<float>::quiet_NaN();
    msg.interface_version = LinkGps::INTERFACE_VERSION;
    msg.self_id = dock_id_;
    msg.frame_id = frame_id_;
    msg.source = "gpsd";
    msg.receive_stamp = system_clock_.now();
    msg.timestamp_valid = measurementTime(line, msg.stamp);
    msg.seq = seq_++;
    msg.gps_ok = mode >= min_fix_type_ && (mode == 2 || mode == 3);
    msg.fix_type = msg.gps_ok ? mode : LinkGps::FIX_NONE;
    msg.position_valid = msg.gps_ok && extractNumber(line, "lat", lat) &&
      extractNumber(line, "lon", lon) && std::abs(lat) <= 90 && std::abs(lon) <= 180;
    int status = 0;
    if (msg.gps_ok && extractInt(line, "status", status)) {
      msg.rtk_status = status == 3 ? LinkGps::RTK_FIXED :
        status == 4 ? LinkGps::RTK_FLOAT :
        status == 0 ? LinkGps::RTK_UNKNOWN : LinkGps::RTK_NONE;
    }
    if (msg.position_valid) {
      msg.latitude_deg = lat;
      msg.longitude_deg = lon;
      if (mode == 3) {
        extractNumber(line, "altMSL", msg.altitude_amsl_m);
        extractNumber(line, "altHAE", msg.altitude_ellipsoid_m);
      }
    }

    double speed = nanDouble();
    double track = nanDouble();
    double climb = nanDouble();
    const bool has_speed = extractNumber(line, "speed", speed) && speed >= 0;
    const bool has_track = extractNumber(line, "track", track) && track >= 0 && track < 360;
    msg.horizontal_velocity_valid = msg.gps_ok && has_speed && has_track;
    msg.vertical_velocity_valid = msg.fix_type == LinkGps::FIX_3D &&
      extractNumber(line, "climb", climb);
    msg.velocity_valid = msg.horizontal_velocity_valid && msg.vertical_velocity_valid;
    if (msg.gps_ok && has_speed) {
      msg.ground_speed_m_s = static_cast<float>(speed);
    }
    if (msg.horizontal_velocity_valid) {
      const double rad = track * M_PI / 180.0;
      msg.vel_n_m_s = static_cast<float>(speed * std::cos(rad));
      msg.vel_e_m_s = static_cast<float>(speed * std::sin(rad));
      msg.course_valid = speed > 0;
      if (msg.course_valid) {
        msg.course_deg = static_cast<float>(track);
      }
    }
    if (msg.vertical_velocity_valid) {
      msg.climb_m_s = static_cast<float>(climb);
      msg.vel_d_m_s = static_cast<float>(-climb);
    }

    double epx = nanDouble();
    double epy = nanDouble();
    double epv = nanDouble();
    double eps = nanDouble();
    if (msg.position_valid && extractNumber(line, "epx", epx) &&
      extractNumber(line, "epy", epy) && std::min(epx, epy) >= 0)
    {
      msg.eph_m = static_cast<float>(std::max(epx, epy));
    }
    if (msg.fix_type == LinkGps::FIX_3D && extractNumber(line, "epv", epv) && epv >= 0) {
      msg.epv_m = static_cast<float>(epv);
    }
    if (msg.horizontal_velocity_valid && extractNumber(line, "eps", eps) && eps >= 0) {
      msg.sacc_m_s = static_cast<float>(eps);
    }
    msg.reason = msg.gps_ok ? "gpsd_tpv" : "gpsd_no_fix";

    // GPSD may emit supplemental TPVs at the same UTC epoch without a position.
    if (msg.gps_ok && !msg.position_valid) {
      return;
    }
    if (msg.timestamp_valid) {
      if (rclcpp::Time(msg.stamp) <= rclcpp::Time(last_stamp_)) {
        return;
      }
      last_stamp_ = msg.stamp;
    }
    // Publish raw GPS for dock_core_node to check freshness and forward.
    gps_pub_->publish(msg);
  }

  void closeSocket()
  {
    // A socket value of -1 tells tick() to reconnect.
    rx_buffer_.clear();
    if (sock_ >= 0) {
      ::close(sock_);
      sock_ = -1;
    }
  }
};

int main(int argc, char ** argv)
{
  // Run the standard ROS 2 C++ node lifecycle.
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DockGpsdBridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
