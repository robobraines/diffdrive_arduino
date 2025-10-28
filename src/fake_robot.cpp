#include "diffdrive_arduino/fake_robot.h"
#include "rclcpp/logging.hpp"
#include "rclcpp/clock.hpp"

#include "hardware_interface/types/hardware_interface_type_values.hpp"


FakeRobot::FakeRobot()
  : logger_(rclcpp::get_logger("FakeRobot"))
{}


hardware_interface::CallbackReturn FakeRobot::on_init(const hardware_interface::HardwareInfo & info)
{
  RCLCPP_INFO(rclcpp::get_logger("FakeRobot"), "Starting initialization...");
  
  // Store the info first
  info_ = info;
  
  // Initialize the base class components manually
  // This avoids calling the problematic SystemInterface::init() method
  auto logger = rclcpp::get_logger("FakeRobot");
  clock_ = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  
  RCLCPP_INFO(logger, "Parsing hardware parameters...");
  
  // Validate all required parameters exist first
  std::vector<std::string> required_params = {
    "left_wheel_name", "right_wheel_name"
  };
  
  for (const auto& param : required_params) {
    if (info_.hardware_parameters.find(param) == info_.hardware_parameters.end()) {
      RCLCPP_ERROR(logger, "Missing required parameter: %s", param.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  
  try {
    // Parse parameters
    cfg_.left_wheel_name = info_.hardware_parameters.at("left_wheel_name");
    cfg_.right_wheel_name = info_.hardware_parameters.at("right_wheel_name");
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger, "Error parsing parameters: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  
  time_ = std::chrono::system_clock::now();

  // Set up the wheels
  // Note: It doesn't matter that we haven't set encoder counts per rev
  // since the fake robot bypasses the encoder code completely

  l_wheel_.setup(cfg_.left_wheel_name, cfg_.enc_counts_per_rev);
  r_wheel_.setup(cfg_.right_wheel_name, cfg_.enc_counts_per_rev);

  RCLCPP_INFO(rclcpp::get_logger("FakeRobot"), "Initialization Complete...");

  //status_ = hardware_interface::status::CONFIGURED;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn FakeRobot::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // CONFIGURE: Establish hardware communication and verify connectivity
  
  RCLCPP_INFO(rclcpp::get_logger("FakeRobot"), "Configuring Fake Robot hardware interface...");

  // Reset encoder values to start fresh
  l_wheel_.pos = 0.0;
  r_wheel_.pos = 0.0;
  l_wheel_.vel = 0.0;
  r_wheel_.vel = 0.0;
  l_wheel_.cmd = 0.0;
  r_wheel_.cmd = 0.0;

  l_wheel_.enc = 0;
  r_wheel_.enc = 0;

  RCLCPP_INFO(rclcpp::get_logger("FakeRobot"), "Fake Robot Hardware configured successfully");
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> FakeRobot::export_state_interfaces()
{
  // We need to set up a position and a velocity interface for each wheel

  std::vector<hardware_interface::StateInterface> state_interfaces;

  state_interfaces.emplace_back(hardware_interface::StateInterface(l_wheel_.name, hardware_interface::HW_IF_VELOCITY, &l_wheel_.vel));
  state_interfaces.emplace_back(hardware_interface::StateInterface(l_wheel_.name, hardware_interface::HW_IF_POSITION, &l_wheel_.pos));
  state_interfaces.emplace_back(hardware_interface::StateInterface(r_wheel_.name, hardware_interface::HW_IF_VELOCITY, &r_wheel_.vel));
  state_interfaces.emplace_back(hardware_interface::StateInterface(r_wheel_.name, hardware_interface::HW_IF_POSITION, &r_wheel_.pos));

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> FakeRobot::export_command_interfaces()
{
  // We need to set up a velocity command interface for each wheel

  std::vector<hardware_interface::CommandInterface> command_interfaces;

  command_interfaces.emplace_back(hardware_interface::CommandInterface(l_wheel_.name, hardware_interface::HW_IF_VELOCITY, &l_wheel_.cmd));
  command_interfaces.emplace_back(hardware_interface::CommandInterface(r_wheel_.name, hardware_interface::HW_IF_VELOCITY, &r_wheel_.cmd));

  return command_interfaces;
}


hardware_interface::CallbackReturn FakeRobot::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(rclcpp::get_logger("FakeRobot"), "Starting Controller...");
  //status_ = hardware_interface::status::STARTED;

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn FakeRobot::on_deactivate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(rclcpp::get_logger("FakeRobot"), "Stopping Controller...");
  //status_ = hardware_interface::status::STOPPED;

  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type FakeRobot::read(const rclcpp::Time & time, const rclcpp::Duration & period)
{

  // TODO fix chrono duration

  (void)time;
  (void)period;
  // Calculate time delta
  auto new_time = std::chrono::system_clock::now();
  std::chrono::duration<double> diff = new_time - time_;
  double deltaSeconds = diff.count();
  time_ = new_time;


  // Force the wheel position
  l_wheel_.pos = l_wheel_.pos + l_wheel_.vel * deltaSeconds;
  r_wheel_.pos = r_wheel_.pos + r_wheel_.vel * deltaSeconds;

  return hardware_interface::return_type::OK;
  
}

hardware_interface::return_type FakeRobot::write(const rclcpp::Time & time, const rclcpp::Duration & period)
{

  // Set the wheel velocities to directly match what is commanded
  (void)time;
  (void)period;

  l_wheel_.vel = l_wheel_.cmd;
  r_wheel_.vel = r_wheel_.cmd;

  return hardware_interface::return_type::OK;
}

hardware_interface::CallbackReturn FakeRobot::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("FakeRobot"), "Cleaning up fake robot...");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn FakeRobot::on_shutdown(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("FakeRobot"), "Shutting down fake robot...");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn FakeRobot::on_error(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_ERROR(rclcpp::get_logger("FakeRobot"), "Fake robot entered error state!");
  
  // Reset to safe state
  l_wheel_.cmd = 0.0;
  r_wheel_.cmd = 0.0;
  
  return hardware_interface::CallbackReturn::SUCCESS;
}



#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  FakeRobot,
  hardware_interface::SystemInterface
)
