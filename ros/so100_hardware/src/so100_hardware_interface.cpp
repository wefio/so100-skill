// Copyright (c) 2026 LeRobot Project
// SO100 ros2_control Hardware Interface
//
// Bridges ros2_control with the lerobot Python API via Unix socket.
// ros2_control_node loads this plugin; it communicates with the
// so100_hardware_bridge.py (runs in conda env) via /tmp/so100_hardware.sock

#include <cstring>
#include <iostream>
#include <sstream>
#include <vector>
#include <chrono>
#include <thread>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/select.h>

#include "rclcpp/rclcpp.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "pluginlib/class_list_macros.hpp"

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace so100_hardware
{

class SO100HardwareInterface : public hardware_interface::SystemInterface
{
public:
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override
  {
    RCLCPP_INFO(rclcpp::get_logger("SO100HardwareInterface"), "Initializing SO100 hardware interface");

    // Get parameters from YAML config
    socket_path_ = "/tmp/so100_hardware.sock";
    if (info.hardware_parameters.count("socket_path") > 0) {
      socket_path_ = info.hardware_parameters.at("socket_path");
    }

    // Collect joint names from URDF info
    for (const auto & joint : info.joints) {
      joint_names_.push_back(joint.name);
      RCLCPP_INFO(rclcpp::get_logger("SO100HardwareInterface"), "Joint: %s", joint.name.c_str());
    }

    num_joints_ = joint_names_.size();

    // Initialize state and command vectors
    hw_positions_.resize(num_joints_, 0.0);
    hw_velocities_.resize(num_joints_, 0.0);
    hw_commands_.resize(num_joints_, 0.0);

    // Pre-fill position state (will be updated by read())
    for (size_t i = 0; i < num_joints_; ++i) {
      (void)i; // suppress unused warning
    }

    socket_fd_ = -1;
    connected_ = false;

    RCLCPP_INFO(rclcpp::get_logger("SO100HardwareInterface"),
                "SO100 hardware interface initialized, %zu joints", num_joints_);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    RCLCPP_INFO(rclcpp::get_logger("SO100HardwareInterface"), "Configuring...");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    disconnect();
    std::fill(hw_positions_.begin(), hw_positions_.end(), 0.0);
    std::fill(hw_velocities_.begin(), hw_velocities_.end(), 0.0);
    std::fill(hw_commands_.begin(), hw_commands_.end(), 0.0);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    disconnect();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    RCLCPP_INFO(rclcpp::get_logger("SO100HardwareInterface"), "Activating... connecting to bridge");
    // Retry connection for up to 10 seconds (bridge may still be starting)
    for (int attempt = 0; attempt < 50; ++attempt) {
      connect();
      if (connected_) break;
      if (attempt == 0) {
        RCLCPP_INFO(rclcpp::get_logger("SO100HardwareInterface"),
                    "Bridge not ready, retrying connection for up to 10s...");
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    if (!connected_) {
      RCLCPP_WARN(rclcpp::get_logger("SO100HardwareInterface"),
                  "Could not connect to bridge — read() will retry");
    }
    // Request initial state and initialize commands to current position (prevent movement on first write)
    if (connected_) {
      std::string response = send_and_receive("STATE\n");
      if (!response.empty()) {
        parse_state_response(response);
        std::ostringstream oss;
        for (size_t i = 0; i < num_joints_; ++i) {
          if (i > 0) oss << ", ";
          oss << joint_names_[i] << "=" << hw_positions_[i] << "rad";
        }
        RCLCPP_INFO(rclcpp::get_logger("SO100HardwareInterface"), "Initial state: %s", oss.str().c_str());
      } else {
        RCLCPP_WARN(rclcpp::get_logger("SO100HardwareInterface"), "Could not read initial state from bridge!");
      }
      // Commands start at current position so the arm doesn't jump to zero
      hw_commands_ = hw_positions_;
      std::ostringstream oss2;
      for (size_t i = 0; i < num_joints_; ++i) {
        if (i > 0) oss2 << ", ";
        oss2 << joint_names_[i] << "=" << hw_commands_[i] << "rad";
      }
      RCLCPP_INFO(rclcpp::get_logger("SO100HardwareInterface"), "Initial hw_commands_: %s", oss2.str().c_str());

      // Query hardware connection status
      std::string hw_status = send_and_receive("HW_STATUS\n");
      if (hw_status.find("HW_CONNECTED") != std::string::npos) {
        RCLCPP_INFO(rclcpp::get_logger("SO100HardwareInterface"), "Hardware status: REAL ROBOT CONNECTED");
      } else if (hw_status.find("HW_SIM_FALLBACK") != std::string::npos) {
        RCLCPP_WARN(rclcpp::get_logger("SO100HardwareInterface"),
                    "Hardware status: BRIDGE IN SIM FALLBACK — no real robot detected. Check serial port and robot power.");
      } else {
        RCLCPP_WARN(rclcpp::get_logger("SO100HardwareInterface"),
                    "Hardware status: no response (bridge may not support HW_STATUS)");
      }
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    RCLCPP_INFO(rclcpp::get_logger("SO100HardwareInterface"), "Deactivating...");
    disconnect();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_error(const rclcpp_lifecycle::State &) override
  {
    disconnect();
    return CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> state_interfaces;

    for (size_t i = 0; i < num_joints_; ++i) {
      // Position interface
      state_interfaces.emplace_back(
        joint_names_[i],
        hardware_interface::HW_IF_POSITION,
        &hw_positions_[i]
      );

      // Velocity interface
      state_interfaces.emplace_back(
        joint_names_[i],
        hardware_interface::HW_IF_VELOCITY,
        &hw_velocities_[i]
      );
    }

    return state_interfaces;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    std::vector<hardware_interface::CommandInterface> command_interfaces;

    for (size_t i = 0; i < num_joints_; ++i) {
      command_interfaces.emplace_back(
        joint_names_[i],
        hardware_interface::HW_IF_POSITION,
        &hw_commands_[i]
      );
    }

    return command_interfaces;
  }

  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    if (!connected_) {
      // Try to reconnect
      connect();
      if (!connected_) {
        // No connection: keep last known state
        return hardware_interface::return_type::OK;
      }
    }

    // Send STATE request to bridge
    std::string response = send_and_receive("STATE\n");
    if (response.empty()) {
      RCLCPP_WARN(rclcpp::get_logger("SO100HardwareInterface"), "No response from bridge on read()");
      return hardware_interface::return_type::OK;
    }

    // Store previous positions for velocity estimation
    std::vector<double> prev_positions = hw_positions_;
    parse_state_response(response);
    double dt = std::max(period.seconds(), 1e-4);  // avoid div-by-zero
    for (size_t i = 0; i < num_joints_; ++i) {
      hw_velocities_[i] = (hw_positions_[i] - prev_positions[i]) / dt;
    }

    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (!connected_) {
      return hardware_interface::return_type::OK;
    }

    // Build command string: "CMD pos0 pos1 ... posN\n"
    std::ostringstream oss;
    oss << "CMD";
    for (size_t i = 0; i < num_joints_; ++i) {
      oss << " " << hw_commands_[i];
    }
    oss << "\n";

    write_count_++;
    // Log every 100 cycles (~1s at 100Hz)
    bool loud = (write_count_ % 100 == 1);
    if (loud) {
      RCLCPP_INFO(rclcpp::get_logger("SO100HardwareInterface"),
                  "write() #%zu CMD: %s", write_count_, oss.str().c_str());
    }

    std::string response = send_and_receive(oss.str());
    if (response.empty()) {
      RCLCPP_WARN(rclcpp::get_logger("SO100HardwareInterface"),
                  "write() #%zu — bridge TIMEOUT (no response). CMD was: %s", write_count_, oss.str().c_str());
      // Return OK (not ERROR) to avoid controller deactivation — read() will retry
      return hardware_interface::return_type::OK;
    }

    if (loud) {
      RCLCPP_INFO(rclcpp::get_logger("SO100HardwareInterface"),
                  "write() #%zu bridge response: '%s'", write_count_, response.c_str());
    }
    return hardware_interface::return_type::OK;
  }

private:
  void connect()
  {
    if (connected_) return;

    socket_fd_ = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (socket_fd_ < 0) {
      RCLCPP_ERROR(rclcpp::get_logger("SO100HardwareInterface"),
                   "Failed to create socket: %s", strerror(errno));
      return;
    }

    struct sockaddr_un addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, socket_path_.c_str(), sizeof(addr.sun_path) - 1);

    if (::connect(socket_fd_, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
      RCLCPP_WARN(rclcpp::get_logger("SO100HardwareInterface"),
                  "Cannot connect to bridge at %s (is so100_hardware_bridge.py running?): %s",
                  socket_path_.c_str(), strerror(errno));
      ::close(socket_fd_);
      socket_fd_ = -1;
      return;
    }

    connected_ = true;
    RCLCPP_INFO(rclcpp::get_logger("SO100HardwareInterface"),
                "Connected to lerobot bridge at %s", socket_path_.c_str());
  }

  void disconnect()
  {
    if (socket_fd_ >= 0) {
      ::close(socket_fd_);
      socket_fd_ = -1;
      connected_ = false;
    }
  }

  std::string send_and_receive(const std::string & msg)
  {
    if (socket_fd_ < 0) return "";

    ssize_t sent = ::send(socket_fd_, msg.c_str(), msg.size(), 0);
    if (sent < 0) {
      RCLCPP_WARN(rclcpp::get_logger("SO100HardwareInterface"),
                  "Send failed: %s", strerror(errno));
      disconnect();
      return "";
    }

    // Read response (blocking with timeout)
    char buf[512];
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(socket_fd_, &fds);
    struct timeval tv = {0, 50000};  // 50ms timeout (was 1s, too slow for 100Hz control loop)

    int ret = select(socket_fd_ + 1, &fds, nullptr, nullptr, &tv);
    if (ret <= 0) {
      return "";  // timeout or error
    }

    ssize_t n = ::recv(socket_fd_, buf, sizeof(buf) - 1, 0);
    if (n <= 0) {
      disconnect();
      return "";
    }

    buf[n] = '\0';
    return std::string(buf);
  }

  void request_state()
  {
    std::string response = send_and_receive("STATE\n");
    if (!response.empty()) {
      RCLCPP_INFO(rclcpp::get_logger("SO100HardwareInterface"),
                  "Initial state from bridge: %s", response.c_str());
    }
  }

  void parse_state_response(const std::string & response)
  {
    std::istringstream iss(response);
    std::string token;
    std::vector<double> new_positions(num_joints_, 0.0);
    std::vector<double> new_velocities(num_joints_, 0.0);

    if (!(iss >> token)) return;

    if (token == "POS") {
      for (size_t i = 0; i < num_joints_; ++i) {
        if (!(iss >> new_positions[i])) break;
      }
      if (iss >> token && token == "VEL") {
        for (size_t i = 0; i < num_joints_; ++i) {
          if (!(iss >> new_velocities[i])) break;
        }
      }
    }

    // Update state
    for (size_t i = 0; i < num_joints_; ++i) {
      hw_positions_[i] = new_positions[i];
      hw_velocities_[i] = new_velocities[i];
    }
  }

  std::string socket_path_;
  int socket_fd_;
  bool connected_;
  size_t num_joints_;
  size_t write_count_ = 0;
  std::vector<std::string> joint_names_;

  // State and command storage (exported to ros2_control)
  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;
  std::vector<double> hw_commands_;
};

}  // namespace so100_hardware

// Register as ros2_control plugin
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(so100_hardware::SO100HardwareInterface, hardware_interface::SystemInterface)
