#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <cmath>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/msg/waypoint.hpp>
#include <mavros_msgs/msg/command_code.hpp>

#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <mavros_msgs/srv/waypoint_push.hpp>

using namespace std::chrono_literals;

// Helper: tracks FCU state in a PX4‑friendly way
class FlightStateTracker
{
public:
  explicit FlightStateTracker(rclcpp::Node* node)
  {
    // PX4 + MAVROS2 with namespace "hexapod" → /hexapod/mavros/state
    state_sub_ = node->create_subscription<mavros_msgs::msg::State>(
      "/hexapod/mavros/state", 10,
      std::bind(&FlightStateTracker::stateCallback, this, std::placeholders::_1));
  }

  void stateCallback(const mavros_msgs::msg::State::SharedPtr msg)
  {
    last_state_ = *msg;
    received_state_ = true;
  }

  bool hasReceivedState() const { return received_state_; }
  bool isArmed() const { return last_state_.armed; }
  bool isInMode(const std::string& mode) const { return last_state_.mode == mode; }

  // PX4: use "connected" flag from MAVROS state
  bool isFCUReady() const { return last_state_.connected; }

  void printDebug(const rclcpp::Logger& logger) const
  {
    RCLCPP_INFO(logger,
                "FCU State: armed=%d mode=%s connected=%d",
                last_state_.armed,
                last_state_.mode.c_str(),
                last_state_.connected);
  }

private:
  mavros_msgs::msg::State last_state_;
  bool received_state_{false};

  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
};

class RTABMapNavNode : public rclcpp::Node
{
public:
  RTABMapNavNode()
  : Node("rtabmap_nav"),
    fcu_state_(this)
  {
    // World origin (from your SDF / simulation setup)
    home_lat_ = 56.1629;
    home_lon_ = 10.2039;
    home_alt_ = 0.0;

    // Parameters
    this->declare_parameter<double>("scan_width", 20.0);
    this->declare_parameter<double>("scan_height", 20.0);
    this->declare_parameter<double>("scan_step", 2.0);
    this->declare_parameter<double>("scan_altitude", 50.0);
    this->declare_parameter<double>("takeoff_altitude", 50.0);

    scan_width_       = this->get_parameter("scan_width").as_double();
    scan_height_      = this->get_parameter("scan_height").as_double();
    scan_step_        = this->get_parameter("scan_step").as_double();
    scan_altitude_    = this->get_parameter("scan_altitude").as_double();
    takeoff_altitude_ = this->get_parameter("takeoff_altitude").as_double();

    // MAVROS interfaces (PX4 via MAVROS2, namespace "hexapod")
    arming_client_ = this->create_client<mavros_msgs::srv::CommandBool>("/hexapod/mavros/cmd/arming");
    mode_client_   = this->create_client<mavros_msgs::srv::SetMode>("/hexapod/mavros/set_mode");
    wp_push_client_= this->create_client<mavros_msgs::srv::WaypointPush>("/hexapod/mavros/mission/push");

    // Build mission (VTOL-style: vertical takeoff, then waypoints)
    generateMission();

    RCLCPP_INFO(this->get_logger(),
      "Mission generated: %zu waypoints around (%.5f, %.5f).",
      mission_.size(), home_lat_, home_lon_);

    // State machine timer
    timer_ = this->create_wall_timer(
      200ms, std::bind(&RTABMapNavNode::stateMachine, this));
  }

private:
  enum class NavState {
    WAIT_FOR_FCU,
    ARMING,
    WAIT_FOR_ARMED,
    UPLOAD_MISSION,
    WAIT_FOR_UPLOAD,
    SET_AUTO_TAKEOFF,
    WAIT_FOR_AUTO_TAKEOFF,
    SET_AUTO_MISSION,
    WAIT_FOR_AUTO_MISSION,
    FINISHED
  };

  // Convert meters → degrees
  double metersToLat(double meters) {
    return meters / 111111.0;
  }

  double metersToLon(double meters) {
    double lat_rad = home_lat_ * M_PI / 180.0;
    return meters / (111111.0 * std::cos(lat_rad));
  }

  void generateMission()
  {
    mission_.clear();

    // --- VTOL-style TAKEOFF waypoint (PX4 multirotor) ---
    mavros_msgs::msg::Waypoint takeoff;
    takeoff.frame        = mavros_msgs::msg::Waypoint::FRAME_GLOBAL_REL_ALT;
    takeoff.command      = mavros_msgs::msg::CommandCode::NAV_TAKEOFF;
    takeoff.is_current   = true;
    takeoff.autocontinue = true;
    takeoff.x_lat        = home_lat_;
    takeoff.y_long       = home_lon_;
    takeoff.z_alt        = takeoff_altitude_;
    mission_.push_back(takeoff);

    // --- Lawn‑mower pattern at scan_altitude_ ---
    bool left_to_right = true;

    for (double y = 0.0; y <= scan_height_; y += scan_step_) {
      double lat_offset = metersToLat(y);

      double x1 = left_to_right ? 0.0 : scan_width_;
      double x2 = left_to_right ? scan_width_ : 0.0;

      double lon_offset1 = metersToLon(x1);
      double lon_offset2 = metersToLon(x2);

      mavros_msgs::msg::Waypoint wp1;
      wp1.frame        = mavros_msgs::msg::Waypoint::FRAME_GLOBAL_REL_ALT;
      wp1.command      = mavros_msgs::msg::CommandCode::NAV_WAYPOINT;
      wp1.autocontinue = true;
      wp1.x_lat        = home_lat_ + lat_offset;
      wp1.y_long       = home_lon_ + lon_offset1;
      wp1.z_alt        = scan_altitude_;
      mission_.push_back(wp1);

      mavros_msgs::msg::Waypoint wp2 = wp1;
      wp2.y_long = home_lon_ + lon_offset2;
      mission_.push_back(wp2);

      left_to_right = !left_to_right;
    }
  }

  void stateMachine()
  {
    switch (state_) {
      case NavState::WAIT_FOR_FCU:
        // PX4: use "connected" flag + service availability as FCU ready
        if (fcu_state_.isFCUReady() &&
            arming_client_->wait_for_service(1s))
        {
          RCLCPP_INFO(this->get_logger(), "FCU ready. Current state:");
          fcu_state_.printDebug(this->get_logger());
          RCLCPP_INFO(this->get_logger(), "Proceeding to ARMING...");
          state_ = NavState::ARMING;
        }
        break;

      case NavState::ARMING:
        {
          auto req = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
          req->value = true;
          arming_client_->async_send_request(req);
          RCLCPP_INFO(this->get_logger(), "Arm request sent.");
          state_ = NavState::WAIT_FOR_ARMED;
        }
        break;

      case NavState::WAIT_FOR_ARMED:
        if (fcu_state_.isArmed()) {
          RCLCPP_INFO(this->get_logger(), "Armed (or already armed). Uploading mission...");
          state_ = NavState::UPLOAD_MISSION;
        }
        break;

      case NavState::UPLOAD_MISSION:
        if (!wp_push_client_->wait_for_service(1s)) return;
        {
          auto req = std::make_shared<mavros_msgs::srv::WaypointPush::Request>();
          req->start_index = 0;
          req->waypoints   = mission_;
          wp_push_future_ = wp_push_client_->async_send_request(req);
          RCLCPP_INFO(this->get_logger(), "Mission upload requested (%zu waypoints).", mission_.size());
          state_ = NavState::WAIT_FOR_UPLOAD;
        }
        break;

      case NavState::WAIT_FOR_UPLOAD:
        if (wp_push_future_.valid() &&
            wp_push_future_.wait_for(0s) == std::future_status::ready)
        {
          auto resp = wp_push_future_.get();
          if (resp->success) {
            RCLCPP_INFO(this->get_logger(),
                        "Mission uploaded. %u waypoints transferred. Switching to AUTO.TAKEOFF...",
                        resp->wp_transfered);
            state_ = NavState::SET_AUTO_TAKEOFF;
          } else {
            RCLCPP_WARN(this->get_logger(), "Mission upload failed.");
          }
        }
        break;

      case NavState::SET_AUTO_TAKEOFF:
        if (!mode_client_->wait_for_service(1s)) return;
        {
          auto req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
          // PX4 multirotor: AUTO.TAKEOFF for vertical takeoff
          req->custom_mode = "AUTO.TAKEOFF";
          mode_client_->async_send_request(req);
          RCLCPP_INFO(this->get_logger(), "AUTO.TAKEOFF mode request sent.");
          state_ = NavState::WAIT_FOR_AUTO_TAKEOFF;
        }
        break;

      case NavState::WAIT_FOR_AUTO_TAKEOFF:
        if (fcu_state_.isInMode("AUTO.TAKEOFF")) {
          RCLCPP_INFO(this->get_logger(), "AUTO.TAKEOFF active. Switching to AUTO.MISSION...");
          state_ = NavState::SET_AUTO_MISSION;
        }
        break;

      case NavState::SET_AUTO_MISSION:
        if (!mode_client_->wait_for_service(1s)) return;
        {
          auto req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
          // PX4 mission mode
          req->custom_mode = "AUTO.MISSION";
          mode_client_->async_send_request(req);
          RCLCPP_INFO(this->get_logger(), "AUTO.MISSION mode request sent.");
          state_ = NavState::WAIT_FOR_AUTO_MISSION;
        }
        break;

      case NavState::WAIT_FOR_AUTO_MISSION:
        if (fcu_state_.isInMode("AUTO.MISSION")) {
          RCLCPP_INFO(this->get_logger(), "AUTO.MISSION active. Mission running.");
          state_ = NavState::FINISHED;
        }
        break;

      case NavState::FINISHED:
        // Mission is running; nothing more to do here for now.
        break;
    }
  }

  // Home location
  double home_lat_, home_lon_, home_alt_;

  // Mission parameters
  double scan_width_, scan_height_, scan_step_;
  double scan_altitude_, takeoff_altitude_;

  // Mission
  std::vector<mavros_msgs::msg::Waypoint> mission_;

  // State machine
  NavState state_{NavState::WAIT_FOR_FCU};

  // FCU state tracker
  FlightStateTracker fcu_state_;

  // ROS interfaces
  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arming_client_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr mode_client_;
  rclcpp::Client<mavros_msgs::srv::WaypointPush>::SharedPtr wp_push_client_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Client<mavros_msgs::srv::WaypointPush>::SharedFuture wp_push_future_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RTABMapNavNode>());
  rclcpp::shutdown();
  return 0;
}
