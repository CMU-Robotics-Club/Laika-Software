// Framing for the Quads USB protocol (Jetson <-> STM32 over USB CDC).
//
// Wire format (see quads_firmware doc/usb_protocol.md, branch feat/usb):
//   COBS( type u8 | seq u16 | len u8 | payload | crc16 u16 ) 0x00
// Little-endian. CRC16-CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflect, no xorout.
//
// Must stay in sync with quads_firmware Core/Inc/usb/usb_msgs.h, usb_state.h and
// scripts/quads_host.py. No ROS and no heap use, so this is safe to call from the
// ros2_control read() / write() loop.
#ifndef LAIKA_HARDWARE_INTERFACE__QUADS_USB_PROTOCOL_HPP_
#define LAIKA_HARDWARE_INTERFACE__QUADS_USB_PROTOCOL_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

namespace laika_hardware_interface::quads_usb
{

// Message types (type byte on the wire)
constexpr uint8_t kCmdJoints = 0x01;
constexpr uint8_t kState = 0x84;  // STM32 -> host, every 10 ms

// The protocol always carries 12 joints; unused ones are sent as 0
constexpr size_t kMaxJoints = 12;

constexpr size_t kHeaderSize = 4;    // type(1) + seq(2) + len(1)
constexpr size_t kCrcSize = 2;
constexpr size_t kMaxPayload = 255;  // len is one byte
constexpr size_t kJointsPayloadSize = kMaxJoints * 3 * sizeof(float);  // 144
constexpr size_t kStatePayloadSize = kMaxJoints * 3 * sizeof(float) + 1;  // 145

// COBS adds at most one byte per 254 input bytes (plus one), then the 0x00 delimiter
constexpr size_t cobs_max_encoded_size(size_t n) {return n + n / 254 + 1;}
constexpr size_t kMaxFrameSize =
  cobs_max_encoded_size(kHeaderSize + kMaxPayload + kCrcSize) + 1;  // 264

// One joint's setpoint, joint side: rad, rad/s, N*m
struct JointSetpoint
{
  float q_des = 0.0f;
  float qd_des = 0.0f;
  float tau_ff = 0.0f;
};

using JointsCommand = std::array<JointSetpoint, kMaxJoints>;

// One joint in STATE, joint side: rad, rad/s, N*m
struct JointState
{
  float q = 0.0f;
  float qd = 0.0f;
  float tau_cmd = 0.0f;  // torque the STM32 commanded, NOT a measurement
};

// StateReport::sys_state (firmware SystemState_t, joint_interface.h).
// 0-4 are startup stages; joint values are 0 until RUNNING and freeze after FAULT.
constexpr uint8_t kSysRunning = 5;
constexpr uint8_t kSysFault = 6;

struct StateReport
{
  std::array<JointState, kMaxJoints> joints{};
  uint8_t sys_state = 0;
};

// CRC16-CCITT-FALSE over `n` bytes
uint16_t crc16(const uint8_t * data, size_t n);

// COBS-encode `n` bytes into `out` (no trailing 0x00).
// `out` must hold cobs_max_encoded_size(n) bytes. Returns the encoded length.
size_t cobs_encode(const uint8_t * in, size_t n, uint8_t * out);

// COBS-decode `n` bytes (without the trailing 0x00) into `out` (at least n bytes).
// Returns the decoded length, or 0 if the input is not valid COBS.
size_t cobs_decode(const uint8_t * in, size_t n, uint8_t * out);

// Build a complete frame, including the trailing 0x00, into `out`.
// Returns the frame length, or 0 if `len` > kMaxPayload or `out_cap` is too small.
size_t build_frame(
  uint8_t type, uint16_t seq, const uint8_t * payload, size_t len,
  uint8_t * out, size_t out_cap);

// Pack 12 x (q_des, qd_des, tau_ff) as little-endian f32 into a 144-byte payload
void pack_joints(const JointsCommand & cmd, uint8_t * out);

// Unpack a STATE payload. Returns false and leaves `out` alone if the length is wrong
// or any value is NaN/inf.
bool unpack_state(const uint8_t * payload, size_t len, StateReport & out);

// Finds frames in a byte stream. A read() from the port can return half a frame or
// several frames, so the bytes of an unfinished frame are kept here between calls.
class FrameReader
{
public:
  // Add one received byte. Returns true when it completes a good frame (COBS, length
  // and CRC are right); type() and payload() are then valid until the next push().
  // Broken frames are counted and skipped; reading resumes after the next 0x00.
  bool push(uint8_t byte);

  uint8_t type() const {return raw_[0];}
  const uint8_t * payload() const {return &raw_[kHeaderSize];}
  size_t payload_size() const {return raw_[3];}
  uint64_t bad_frames() const {return bad_frames_;}

  // Forget a half-received frame and the counter (call after opening the port)
  void reset();

private:
  bool decode();

  uint8_t encoded_[kMaxFrameSize - 1] = {};  // without the 0x00
  uint8_t raw_[kMaxFrameSize - 1] = {};      // decoding never makes it longer
  size_t size_ = 0;
  bool overflow_ = false;  // too long for any frame: skip to the next 0x00
  uint64_t bad_frames_ = 0;
};

}  // namespace laika_hardware_interface::quads_usb

#endif  // LAIKA_HARDWARE_INTERFACE__QUADS_USB_PROTOCOL_HPP_
