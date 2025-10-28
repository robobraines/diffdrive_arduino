#include "diffdrive_arduino/diffdrive_arduino.h"
#include "rclcpp/logging.hpp"
#include "rclcpp/clock.hpp"

#include "hardware_interface/types/hardware_interface_type_values.hpp"


DiffDriveArduino::DiffDriveArduino()
    : logger_(rclcpp::get_logger("DiffDriveArduino"))
{}

hardware_interface::CallbackReturn DiffDriveArduino::on_init(const hardware_interface::HardwareInfo & info)
{
 RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduino"), "Starting initialization...");
  
  // Store the info first
  info_ = info;
  
  // Initialize the base class components manually
  // This avoids calling the problematic SystemInterface::init() method
  auto logger = rclcpp::get_logger("DiffDriveArduino");
  clock_ = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  
  RCLCPP_INFO(logger, "Parsing hardware parameters...");
  
  // Validate all required parameters exist first
  std::vector<std::string> required_params = {
    "left_wheel_name", "right_wheel_name", "loop_rate", 
    "device", "baud_rate", "timeout", "enc_counts_per_rev"
  };
  
  r_wheel_.invert_encoder = info_.hardware_parameters["right_wheel_invert_encoder"] == "true";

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
    cfg_.loop_rate = std::stof(info_.hardware_parameters.at("loop_rate"));
    cfg_.device = info_.hardware_parameters.at("device");
    cfg_.baud_rate = std::stoi(info_.hardware_parameters.at("baud_rate"));
    cfg_.timeout = std::stoi(info_.hardware_parameters.at("timeout"));
    cfg_.enc_counts_per_rev = std::stoi(info_.hardware_parameters.at("enc_counts_per_rev"));
    
    RCLCPP_INFO(logger, "Configuration loaded - Device: %s, Baud: %d", 
                cfg_.device.c_str(), cfg_.baud_rate);
    
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger, "Error parsing parameters: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  
  time_ = std::chrono::system_clock::now();
  
  // Set up the wheels
  l_wheel_.setup(cfg_.left_wheel_name, cfg_.enc_counts_per_rev);
  r_wheel_.setup(cfg_.right_wheel_name, cfg_.enc_counts_per_rev);
  
  // Uncomment when ready to test Arduino connection
  // arduino_.setup(cfg_.device, cfg_.baud_rate, cfg_.timeout);  
  
  RCLCPP_INFO(logger, "DiffDriveArduino initialization complete!");
  
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveArduino::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // CONFIGURE: Establish hardware communication and verify connectivity
  
  RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduino"), "Configuring hardware interface...");
  
  // Establish connection to Arduino (actual hardware communication)
  arduino_.setup(cfg_.device, cfg_.baud_rate, cfg_.timeout); 

  // Verify hardware is responding
  if (!arduino_.connected()) {
    RCLCPP_ERROR(rclcpp::get_logger("DiffDriveArduino"), 
                 "Arduino not responding after setup at %s", cfg_.device.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Reset encoder values to start fresh
  arduino_.readEncoderValues(l_wheel_.enc, r_wheel_.enc);
  l_wheel_.pos = 0.0;
  r_wheel_.pos = 0.0;
  l_wheel_.vel = 0.0;
  r_wheel_.vel = 0.0;
  l_wheel_.cmd = 0.0;
  r_wheel_.cmd = 0.0;

  RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduino"), "Hardware configured successfully");
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> DiffDriveArduino::export_state_interfaces()
{
  // We need to set up a position and a velocity interface for each wheel

  std::vector<hardware_interface::StateInterface> state_interfaces;

  state_interfaces.emplace_back(hardware_interface::StateInterface(l_wheel_.name, hardware_interface::HW_IF_VELOCITY, &l_wheel_.vel));
  state_interfaces.emplace_back(hardware_interface::StateInterface(l_wheel_.name, hardware_interface::HW_IF_POSITION, &l_wheel_.pos));
  state_interfaces.emplace_back(hardware_interface::StateInterface(r_wheel_.name, hardware_interface::HW_IF_VELOCITY, &r_wheel_.vel));
  state_interfaces.emplace_back(hardware_interface::StateInterface(r_wheel_.name, hardware_interface::HW_IF_POSITION, &r_wheel_.pos));

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> DiffDriveArduino::export_command_interfaces()
{
  // We need to set up a velocity command interface for each wheel

  std::vector<hardware_interface::CommandInterface> command_interfaces;

  command_interfaces.emplace_back(hardware_interface::CommandInterface(l_wheel_.name, hardware_interface::HW_IF_VELOCITY, &l_wheel_.cmd));
  command_interfaces.emplace_back(hardware_interface::CommandInterface(r_wheel_.name, hardware_interface::HW_IF_VELOCITY, &r_wheel_.cmd));

  return command_interfaces;
}


hardware_interface::CallbackReturn DiffDriveArduino::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduino"), "Starting Controller...");

  arduino_.sendEmptyMsg();
  // arduino.setPidValues(9,7,0,100);
  // arduino.setPidValues(14,7,0,100);
  // arduino_.setPidValues(50, 12, 10, 50);

  //status_ = hardware_interface::status::STARTED;

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveArduino::on_deactivate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduino"), "Stopping Controller...");
  //status_ = hardware_interface::status::STOPPED;

  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type DiffDriveArduino::read(const rclcpp::Time & time, const rclcpp::Duration & period)
{

  // TODO fix chrono duration

  (void)time;
  (void)period;
  // Calculate time delta
  auto new_time = std::chrono::system_clock::now();
  std::chrono::duration<double> diff = new_time - time_;
  double deltaSeconds = diff.count();
  time_ = new_time;


  if (!arduino_.connected())
  {
    return hardware_interface::return_type::ERROR;
  }

  arduino_.readEncoderValues(l_wheel_.enc, r_wheel_.enc);

  double pos_prev = l_wheel_.pos;
  l_wheel_.pos = l_wheel_.calcEncAngle();
  l_wheel_.vel = (l_wheel_.pos - pos_prev) / deltaSeconds;

  pos_prev = r_wheel_.pos;
  r_wheel_.pos = r_wheel_.calcEncAngle();
  r_wheel_.vel = (r_wheel_.pos - pos_prev) / deltaSeconds;

  RCLCPP_INFO(logger_, "L: cmd=%.3f rad/s, pos=%.3f rad, vel=%.3f rad/s", 
            l_wheel_.cmd, l_wheel_.pos, l_wheel_.vel);

  RCLCPP_INFO(logger_, "R: cmd=%.3f rad/s, pos=%.3f rad, vel=%.3f rad/s", 
            r_wheel_.cmd, r_wheel_.pos, r_wheel_.vel);

  return hardware_interface::return_type::OK;

  
}

hardware_interface::return_type DiffDriveArduino::write(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  
  (void)time;
  (void)period;

  if (!arduino_.connected())
  {
    return hardware_interface::return_type::ERROR;
  }

  arduino_.setMotorValues(l_wheel_.cmd / l_wheel_.rads_per_count / cfg_.loop_rate, r_wheel_.cmd / r_wheel_.rads_per_count / cfg_.loop_rate);




  return hardware_interface::return_type::OK;


  
}


hardware_interface::CallbackReturn DiffDriveArduino::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduino"), "Cleaning up hardware interface...");
  
  // Close Arduino connection if it's open
  // (assuming your ArduinoComms class has a disconnect/close method)
  // If not, this method can just return SUCCESS
  
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveArduino::on_shutdown(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduino"), "Shutting down hardware interface...");
  
  // Perform any final cleanup before shutdown
  // Stop motors, close connections, etc.
  
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveArduino::on_error(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_ERROR(rclcpp::get_logger("DiffDriveArduino"), "Hardware interface entered error state!");
  
  // Handle error state - stop motors, reset connections, etc.
  // Set safe default values
  l_wheel_.cmd = 0.0;
  r_wheel_.cmd = 0.0;
  
  return hardware_interface::CallbackReturn::SUCCESS;
}



#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  DiffDriveArduino,
  hardware_interface::SystemInterface
)
