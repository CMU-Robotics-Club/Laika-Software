#include "laika_hardware_interface/laika_usb_hardware_interface.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <random>
#include <set>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"

namespace laika_hardware_interface
{

namespace
{
const rclcpp::Logger kLogger = rclcpp::get_logger("LaikaUsbHardwareInterface");

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

// STATE comes every 10 ms, so this is 10 missed reports. Same limit as the firmware
// uses for CMD_JOINTS.
constexpr double kStateTimeoutS = 0.1;

const char * sys_state_name(uint8_t s)
{
  switch (s) {  // firmware SystemState_t (joint_interface.h)
    case 0: return "INIT";
    case 1: return "WAIT_CAN (waiting for the ODrives; are they powered?)";
    case 2: return "CLEAR_ERRORS";
    case 3: return "ARM_MOTORS";
    case 4: return "CALIBRATE_OFFSETS";
    case quads_usb::kSysRunning: return "RUNNING";
    case quads_usb::kSysFault: return "FAULT";
    default: return "unknown";
  }
}

// std::stod / std::stoi throw on bad text, and an exception from on_init takes down
// the whole controller manager. These return false instead, so on_init can log which
// parameter is wrong and return ERROR. The whole string must be a number ("12abc"
// and "1.5" for an int are rejected), and NaN/inf are rejected for doubles.
bool parse_double(const std::string & text, double & out)
{
  try {
    size_t used = 0;
    const double value = std::stod(text, &used);
    if (used != text.size() || !std::isfinite(value)) {
      return false;
    }
    out = value;
    return true;
  } catch (const std::exception &) {  // invalid_argument or out_of_range
    return false;
  }
}

bool parse_int(const std::string & text, int & out)
{
  try {
    size_t used = 0;
    const int value = std::stoi(text, &used);
    if (used != text.size()) {
      return false;
    }
    out = value;
    return true;
  } catch (const std::exception &) {
    return false;
  }
}
}  // namespace

////////////////////// on_init: read and check parameters /////////////////////////
CallbackReturn LaikaUsbHardwareInterface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  const auto & hw = info_.hardware_parameters;
  if (!hw.count("serial_port")) {
    RCLCPP_FATAL(kLogger, "[PARAM] Hardware parameter 'serial_port' is required");
    return CallbackReturn::ERROR;
  }
  serial_port_ = hw.at("serial_port");

  double send_rate_hz = 100.0;
  if (hw.count("send_rate_hz") && !parse_double(hw.at("send_rate_hz"), send_rate_hz)) {
    RCLCPP_FATAL(kLogger, "[PARAM] send_rate_hz = '%s' is not a number",
      hw.at("send_rate_hz").c_str());
    return CallbackReturn::ERROR;
  }
  // Protocol: CMD_JOINTS at 50-200 Hz
  if (!(send_rate_hz >= 50.0 && send_rate_hz <= 200.0)) {
    RCLCPP_FATAL(kLogger, "[PARAM] send_rate_hz = %.1f, must be 50-200", send_rate_hz);
    return CallbackReturn::ERROR;
  }
  send_period_s_ = 1.0 / send_rate_hz;
  RCLCPP_INFO(kLogger, "[PARAM] serial_port: %s, send_rate_hz: %.1f",
    serial_port_.c_str(), send_rate_hz);

  std::set<size_t> used_indices;
  for (const auto & joint_info : info_.joints) {
    Joint joint;
    joint.name = joint_info.name;

    // usb_index decides the slot in CMD_JOINTS, independent of the joint order here.
    // It must match the firmware's joint index (joint_interface.h).
    if (!joint_info.parameters.count("usb_index")) {
      RCLCPP_FATAL(kLogger, "[PARAM] Joint '%s': parameter 'usb_index' is required",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    int idx = 0;
    if (!parse_int(joint_info.parameters.at("usb_index"), idx)) {
      RCLCPP_FATAL(kLogger, "[PARAM] Joint '%s': usb_index '%s' is not an integer",
        joint.name.c_str(), joint_info.parameters.at("usb_index").c_str());
      return CallbackReturn::ERROR;
    }
    if (idx < 0 || static_cast<size_t>(idx) >= quads_usb::kMaxJoints ||
      !used_indices.insert(static_cast<size_t>(idx)).second)
    {
      RCLCPP_FATAL(kLogger, "[PARAM] Joint '%s': usb_index %d is out of range 0-11 or used twice",
        joint.name.c_str(), idx);
      return CallbackReturn::ERROR;
    }
    joint.usb_index = static_cast<size_t>(idx);

    // Optional position clamp from <command_interface name="position"><param name="min"/max>
    for (const auto & ci : joint_info.command_interfaces) {
      if (ci.name == "position") {
        if ((!ci.min.empty() && !parse_double(ci.min, joint.min_position)) ||
          (!ci.max.empty() && !parse_double(ci.max, joint.max_position)))
        {
          RCLCPP_FATAL(kLogger, "[PARAM] Joint '%s': position min '%s' / max '%s' is not a number",
            joint.name.c_str(), ci.min.c_str(), ci.max.c_str());
          return CallbackReturn::ERROR;
        }
      }
    }

    RCLCPP_INFO(kLogger, "[PARAM] Joint '%s': usb_index %zu, position limits [%.3f, %.3f] rad",
      joint.name.c_str(), joint.usb_index, joint.min_position, joint.max_position);
    joints_.push_back(joint);
  }
  return CallbackReturn::SUCCESS;
}

////////////////////// lifecycle: open / close the port /////////////////////////
CallbackReturn LaikaUsbHardwareInterface::on_configure(const rclcpp_lifecycle::State &)
{
  std::string error;
  if (!serial_.open(serial_port_, error)) {
    RCLCPP_FATAL(kLogger, "Cannot open serial port: %s", error.c_str());
    return CallbackReturn::ERROR;
  }
  reader_.reset();
  state_ = {};
  have_state_ = false;
  RCLCPP_INFO(kLogger, "Opened %s", serial_port_.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn LaikaUsbHardwareInterface::on_activate(const rclcpp_lifecycle::State &)
{
  // Random start seq, like quads_host.py, so a restart does not reuse old numbers
  std::random_device rd;
  seq_ = static_cast<uint16_t>(rd() & 0xFFFF);

  // Nothing is sent until a controller writes a real position target
  for (auto & joint : joints_) {
    joint.position_command = kNaN;
    joint.velocity_command = 0.0;
    joint.effort_command = 0.0;
  }
  have_sent_ = false;
  frames_sent_ = 0;
  frames_dropped_ = 0;
  state_timer_started_ = false;
  active_ = true;
  RCLCPP_INFO(kLogger, "Activated, start seq %u. Waiting for position targets.", seq_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn LaikaUsbHardwareInterface::on_deactivate(const rclcpp_lifecycle::State &)
{
  // Stop streaming. Nothing is sent to tell the STM32 to stop: it relies on its own
  // command timeout (quads_firmware branch feat/usb-cmd-timeout: no CMD_JOINTS for
  // 100 ms -> FAULT, motors IDLE). Older firmware has no such timeout.
  active_ = false;
  RCLCPP_INFO(kLogger, "Deactivated. Frames sent: %lu, dropped: %lu, bad received: %lu",
    static_cast<unsigned long>(frames_sent_), static_cast<unsigned long>(frames_dropped_),
    static_cast<unsigned long>(reader_.bad_frames()));
  return CallbackReturn::SUCCESS;
}

CallbackReturn LaikaUsbHardwareInterface::on_cleanup(const rclcpp_lifecycle::State &)
{
  active_ = false;
  serial_.close();
  return CallbackReturn::SUCCESS;
}

CallbackReturn LaikaUsbHardwareInterface::on_shutdown(const rclcpp_lifecycle::State &)
{
  active_ = false;
  serial_.close();
  return CallbackReturn::SUCCESS;
}

// Called after read() returned ERROR. Nothing more is sent, so the firmware's command
// timeout stops the motors if it has not already. SUCCESS = back to "unconfigured",
// so the hardware can be configured again without restarting the controller manager.
CallbackReturn LaikaUsbHardwareInterface::on_error(const rclcpp_lifecycle::State &)
{
  active_ = false;
  serial_.close();
  return CallbackReturn::SUCCESS;
}

////////////////////// interfaces /////////////////////////
std::vector<hardware_interface::StateInterface>
LaikaUsbHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (auto & joint : joints_) {
    state_interfaces.emplace_back(joint.name, "position", &joint.position_state);
    state_interfaces.emplace_back(joint.name, "velocity", &joint.velocity_state);
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
LaikaUsbHardwareInterface::export_command_interfaces()
{
  // position -> q_des, velocity -> qd_des, effort -> tau_ff
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (auto & joint : joints_) {
    command_interfaces.emplace_back(joint.name, "position", &joint.position_command);
    command_interfaces.emplace_back(joint.name, "velocity", &joint.velocity_command);
    command_interfaces.emplace_back(joint.name, "effort", &joint.effort_command);
  }
  return command_interfaces;
}

////////////////////// read: joint state from the STATE reports /////////////////////////
bool LaikaUsbHardwareInterface::receive(bool & got_state)
{
  got_state = false;
  uint8_t buf[512];
  // Normally one pass (~80 bytes per 200 Hz cycle). The limit keeps this loop short even
  // if something floods the port; the rest is read in the next cycle.
  for (int pass = 0; pass < 16; ++pass) {
    const long n = serial_.read_some(buf, sizeof(buf));
    if (n < 0) {
      return false;
    }
    if (n == 0) {
      break;
    }
    for (long i = 0; i < n; ++i) {
      if (!reader_.push(buf[i]) || reader_.type() != quads_usb::kState) {
        continue;  // frame not finished, broken, or not for us (e.g. ACK)
      }
      const uint8_t old_sys_state = state_.sys_state;
      if (!quads_usb::unpack_state(reader_.payload(), reader_.payload_size(), state_)) {
        RCLCPP_WARN_THROTTLE(kLogger, throttle_clock_, 1000,
          "Ignored a STATE report with a wrong length or NaN (%zu bytes, expected %zu)",
          reader_.payload_size(), quads_usb::kStatePayloadSize);
        continue;
      }
      if (!have_state_ || state_.sys_state != old_sys_state) {
        RCLCPP_INFO(kLogger, "STM32 state: %u %s", state_.sys_state,
          sys_state_name(state_.sys_state));
      }
      have_state_ = true;
      got_state = true;
    }
  }
  if (got_state) {
    for (auto & joint : joints_) {
      joint.position_state = state_.joints[joint.usb_index].q;
      joint.velocity_state = state_.joints[joint.usb_index].qd;
    }
  }
  return true;
}

return_type LaikaUsbHardwareInterface::read(const rclcpp::Time & time, const rclcpp::Duration &)
{
  bool got_state = false;
  if (!receive(got_state)) {
    RCLCPP_ERROR(kLogger, "Lost the serial port: %s. Unplugged, or the board was reset?",
      std::strerror(errno));
    return return_type::ERROR;
  }
  if (!active_) {
    return return_type::OK;  // nothing is being driven: keep the values fresh, judge nothing
  }

  // Checked after receiving, so a stall of our own loop is not blamed on the board:
  // its reports are then waiting in the OS buffer.
  if (got_state || !state_timer_started_) {
    last_state_time_ = time;
    state_timer_started_ = true;
  } else if ((time - last_state_time_).seconds() > kStateTimeoutS) {
    RCLCPP_ERROR(kLogger, "No STATE report from the STM32 for %.0f ms%s",
      (time - last_state_time_).seconds() * 1000.0,
      have_state_ ? "" : ". None received at all: does the firmware send STATE (0x84)?");
    return return_type::ERROR;
  }

  if (have_state_ && state_.sys_state == quads_usb::kSysFault) {
    RCLCPP_ERROR(kLogger, "STM32 is in FAULT, motors are off. The reason is in its RTT log. "
      "Reset the board, then start again.");
    return return_type::ERROR;
  }
  return return_type::OK;
}

////////////////////// write: one CMD_JOINTS frame per send period /////////////////////////
return_type LaikaUsbHardwareInterface::write(const rclcpp::Time & time, const rclcpp::Duration &)
{
  if (!active_) {
    return return_type::OK;
  }

  // The controller manager may run faster (e.g. 1 kHz); send at send_rate_hz only
  if (have_sent_ && (time - last_send_time_).seconds() < send_period_s_) {
    return return_type::OK;
  }

  // Unused slots stay 0. Every slot must be finite: the firmware drops the whole
  // frame (silently, no ACK for CMD_JOINTS) if any value is NaN/inf.
  quads_usb::JointsCommand cmd{};
  for (const auto & joint : joints_) {
    if (!std::isfinite(joint.position_command)) {
      return return_type::OK;  // no target yet for this joint: send nothing
    }
    auto & sp = cmd[joint.usb_index];
    sp.q_des = static_cast<float>(
      std::clamp(joint.position_command, joint.min_position, joint.max_position));
    sp.qd_des = std::isfinite(joint.velocity_command) ? static_cast<float>(joint.velocity_command) : 0.0f;
    sp.tau_ff = std::isfinite(joint.effort_command) ? static_cast<float>(joint.effort_command) : 0.0f;
  }

  uint8_t payload[quads_usb::kJointsPayloadSize];
  quads_usb::pack_joints(cmd, payload);
  const size_t n = quads_usb::build_frame(
    quads_usb::kCmdJoints, seq_, payload, sizeof(payload), frame_, sizeof(frame_));

  const long w = serial_.write_some(frame_, n);
  // Step the send time by exactly one period instead of using `time`: with
  // `last_send_time_ = time`, a call that comes a little late moves the whole
  // schedule later, the next call then looks too early and a cycle is skipped
  // (measured ~78 Hz instead of 100 Hz). After a long gap (first frame, or no
  // target for a while) restart from now, so missed frames are not sent in a burst.
  const auto period = rclcpp::Duration::from_seconds(send_period_s_);
  if (!have_sent_ || time - last_send_time_ > period * 2) {
    last_send_time_ = time;
  } else {
    last_send_time_ = last_send_time_ + period;
  }
  have_sent_ = true;
  seq_ = static_cast<uint16_t>(seq_ + 1);  // the firmware counts gaps, so bump even on a drop

  if (w == static_cast<long>(n)) {
    ++frames_sent_;
    return return_type::OK;
  }

  ++frames_dropped_;
  if (w < 0) {
    // e.g. the board was unplugged. Keep the controller manager running; the
    // firmware's command timeout must stop the motors (feat/usb-cmd-timeout, 100 ms).
    RCLCPP_ERROR_THROTTLE(kLogger, throttle_clock_, 1000,
      "Serial write failed: %s (dropped %lu frames)", std::strerror(errno),
      static_cast<unsigned long>(frames_dropped_));
  } else if (w > 0) {
    // Partial frame on the wire: end it with 0x00 so the next frame starts clean.
    // The STM32 rejects the broken piece by its CRC.
    const uint8_t delim = 0x00;
    serial_.write_some(&delim, 1);
  }
  return return_type::OK;
}

}  // namespace laika_hardware_interface

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  laika_hardware_interface::LaikaUsbHardwareInterface, hardware_interface::SystemInterface)
