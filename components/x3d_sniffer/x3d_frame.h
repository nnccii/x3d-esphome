#pragma once
// X3D frame helpers (no ESPHome dependency, unit-tested on the host against captured frames).
// Layout, anti-replay ("magic id") cipher and header checksum from mr-sven/x3d-rfm-esp32 (x3d-lib-2),
// checked against a Tydom Home and its RF 4890 receivers.

#include <cstdint>
#include <cstring>

namespace esphome {
namespace x3d_sniffer {
namespace frame {

static const uint8_t IDX_LEN = 0, IDX_MSG_NO = 2, IDX_MSG_TYPE = 3, IDX_HEADER_LEN = 4, IDX_DEVICE_ID = 5,
                     IDX_NETWORK = 8, IDX_STATUS = 9, IDX_MAGIC = 12, IDX_HEADER_CHECK = 14, IDX_PAYLOAD = 16;
static const uint8_t HEADER_LEN = 0x0c;  // controller header: id, network, 3 status bytes, magic id, check
static const uint8_t MAX_LEN = 64;

// Payload offsets (relative to IDX_PAYLOAD)
static const uint8_t P_PASS = 0, P_TRANSFER = 1, P_TRANSFER_ACK = 3, P_TARGET = 5, P_ACTION = 7, P_REGISTER = 8,
                     P_TARGET_ACK = 10, P_DATA = 12;
// Pairing payload
static const uint8_t P_PAIR_SLOT = 7, P_PAIR_TOKEN = 9, P_PAIR_STATE = 11;

static const uint8_t MSG_TYPE_DATA = 0x01, MSG_TYPE_PAIR = 0x02;
static const uint8_t STATUS_DATA = 0x05, STATUS_PAIR = 0x85;
static const uint8_t ACTION_RESET = 0x00, ACTION_READ = 0x01, ACTION_WRITE = 0x09;
static const uint8_t PAIR_OPEN = 0xe0, PAIR_CONFIRM = 0xe5;

inline uint16_t crc16_xmodem(const uint8_t *data, int len) {
  uint16_t crc = 0x0000;
  for (int i = 0; i < len; i++) {
    crc ^= (uint16_t) data[i] << 8;
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}

// Device id as a number, little endian (the 3 bytes as they appear in the frame give the "raw" id).
inline uint32_t le_id(uint32_t raw_id) {
  return ((raw_id >> 16) & 0xff) | (raw_id & 0xff00) | ((raw_id & 0xff) << 16);
}

inline uint16_t apply_sbox(uint16_t value, uint8_t count) {
  static const uint8_t SBOX[16] = {0x1, 0x0, 0xC, 0x8, 0xA, 0x9, 0xE, 0x7, 0x3, 0x5, 0x4, 0xB, 0x2, 0xF, 0x6, 0xD};
  return (value & ((0xf << count) ^ 0xffff)) | (SBOX[(value >> count) & 0xf] << count);
}

inline uint16_t magic_key(uint32_t le_device_id) {
  return ((le_device_id & 0xff) ^ ((le_device_id >> 16) & 0xff)) | (le_device_id & 0xff00);
}

inline uint16_t encrypt_magic(uint16_t magic, uint32_t le_device_id) {
  uint16_t key = magic_key(le_device_id);
  for (int i = 0; i < 32; i++)
    magic = apply_sbox(magic, i % 13) ^ key;
  return magic;
}

inline uint16_t decrypt_magic(uint16_t magic, uint32_t le_device_id) {
  uint16_t key = magic_key(le_device_id);
  for (int i = 31; i >= 0; i--)
    magic = apply_sbox(magic ^ key, i % 13);
  return magic;
}

inline int16_t header_check(const uint8_t *frame) {
  int16_t res = 0;
  int n = (frame[IDX_HEADER_LEN] & 0x1f) - 3;  // header without its length byte and the check itself
  for (int i = 0; i < n; i++)
    res -= frame[IDX_DEVICE_ID + i];
  return res;
}

inline void put_le16(uint8_t *p, uint16_t v) {
  p[0] = v & 0xff;
  p[1] = v >> 8;
}
inline uint16_t get_le16(const uint8_t *p) { return p[0] | p[1] << 8; }

// Sets the pass counter (low 3 bits of the first payload byte) and the CRC.
inline void set_pass(uint8_t *frame, uint8_t pass) {
  uint8_t len = frame[IDX_LEN];
  uint8_t p = IDX_HEADER_LEN + (frame[IDX_HEADER_LEN] & 0x1f);
  frame[p] = (frame[p] & 0xf8) | (pass & 0x07);
  uint16_t crc = crc16_xmodem(frame, len - 2);
  frame[len - 2] = crc >> 8;
  frame[len - 1] = crc & 0xff;
}

// Builds a controller frame with a 12-byte header (as sent by a Tydom Home). Returns its length,
// 0 if it would not fit. The pass counter is set to 4 (5 copies) and the CRC is computed.
inline uint8_t build(uint8_t *frame, uint32_t raw_id, uint8_t network, uint8_t msg_no, uint16_t magic,
                     uint8_t msg_type, uint8_t status0, const uint8_t *payload, uint8_t payload_len) {
  uint8_t len = IDX_PAYLOAD + payload_len + 2;
  if (len > MAX_LEN || payload_len < 1)
    return 0;
  frame[IDX_LEN] = len;
  frame[1] = 0xff;
  frame[IDX_MSG_NO] = msg_no;
  frame[IDX_MSG_TYPE] = msg_type;
  frame[IDX_HEADER_LEN] = HEADER_LEN;
  frame[IDX_DEVICE_ID] = (raw_id >> 16) & 0xff;
  frame[IDX_DEVICE_ID + 1] = (raw_id >> 8) & 0xff;
  frame[IDX_DEVICE_ID + 2] = raw_id & 0xff;
  frame[IDX_NETWORK] = 0x80 | (network & 0x0f);
  frame[IDX_STATUS] = status0;
  frame[IDX_STATUS + 1] = 0x98;
  frame[IDX_STATUS + 2] = 0x00;
  put_le16(&frame[IDX_MAGIC], encrypt_magic(magic, le_id(raw_id)));
  int16_t check = header_check(frame);
  frame[IDX_HEADER_CHECK] = (uint16_t) check >> 8;
  frame[IDX_HEADER_CHECK + 1] = (uint16_t) check & 0xff;
  memcpy(&frame[IDX_PAYLOAD], payload, payload_len);
  set_pass(frame, 4);
  return len;
}

inline int highest_bit(uint16_t v) {
  int b = -1;
  while (v) {
    b++;
    v >>= 1;
  }
  return b;
}

// Read / write / reset payload: <pass> <transfer> <transfer ack> <target> <action> <register> <target ack> <slots>
// slots: one 16-bit value per slot up to the highest target; value written to every target slot.
inline uint8_t register_payload(uint8_t *p, uint16_t transfer, uint16_t target, uint8_t action, uint16_t reg,
                                uint16_t value) {
  int slots = highest_bit(target) + 1;
  memset(p, 0, P_DATA);
  p[P_PASS] = 0x04;
  put_le16(&p[P_TRANSFER], transfer);
  put_le16(&p[P_TARGET], target);
  p[P_REGISTER] = reg >> 8;
  p[P_REGISTER + 1] = reg & 0xff;
  if (action == ACTION_RESET) {  // unpair: no data slots (as sent by the Tydom)
    p[P_ACTION] = ACTION_RESET;
    return P_DATA;
  }
  p[P_ACTION] = ((slots - 1) << 4) | action;
  for (int i = 0; i < slots; i++)
    put_le16(&p[P_DATA + 2 * i], (action == ACTION_WRITE && (target & (1 << i))) ? value : 0);
  return P_DATA + 2 * slots;
}

// Pairing payload, as sent by a Tydom Home: target ff1f, slot, token, state, then 8 zero bytes.
inline uint8_t pair_payload(uint8_t *p, uint16_t transfer, uint8_t slot, uint16_t token, uint8_t state) {
  memset(p, 0, 20);
  p[P_PASS] = 0x04;
  put_le16(&p[P_TRANSFER], transfer);
  put_le16(&p[P_TARGET], 0xff1f);
  p[P_PAIR_SLOT] = slot;
  put_le16(&p[P_PAIR_TOKEN], token);
  p[P_PAIR_STATE] = state;
  return 20;
}

// --- receiver role: answers of an RF 4890 to its thermostat ---------------------------------------------
// The sender repeats its message 5 times (pass 04 to 00), one copy every ~18 ms, then every receiver of its network
// sends the frame back in its own time slot: 3 rounds, pass <round><slot>, slots in ascending, descending, then
// ascending order, with its acknowledge bits set and, for a read, its data filled in.

inline uint8_t payload_index(const uint8_t *frame) { return IDX_HEADER_LEN + (frame[IDX_HEADER_LEN] & 0x1f); }

inline void set_crc(uint8_t *frame) {
  uint8_t len = frame[IDX_LEN];
  uint16_t crc = crc16_xmodem(frame, len - 2);
  frame[len - 2] = crc >> 8;
  frame[len - 1] = crc & 0xff;
}

// Position of an answer after the last copy: 0 = right after it, 1 = one slot later...
inline int answer_position(uint8_t round, uint8_t slot, uint8_t devices) {
  return round == 1 ? slot : round == 2 ? 2 * devices - 1 - slot : 2 * devices + slot;
}

// Turns the received message into our answer. processed: also acknowledge the content (a real receiver only passes on
// what it does not know, such as registers 2b 06 and 2b 09). data: 2 bytes for a read, nullptr otherwise.
inline void make_answer(uint8_t *frame, uint8_t round, uint8_t slot, bool processed, const uint8_t *data) {
  uint8_t *p = &frame[payload_index(frame)];
  uint16_t bit = 1 << slot;
  p[P_PASS] = round << 4 | slot;
  put_le16(&p[P_TRANSFER_ACK], get_le16(&p[P_TRANSFER_ACK]) | bit);
  if (processed) {
    put_le16(&p[P_TARGET_ACK], get_le16(&p[P_TARGET_ACK]) | bit);
    if (data != nullptr && &p[P_DATA + 2 * slot + 2] <= &frame[frame[IDX_LEN] - 2]) {
      p[P_DATA + 2 * slot] = data[0];
      p[P_DATA + 2 * slot + 1] = data[1];
    }
  }
  set_crc(frame);
}

// Answer of a receiver in pairing mode: its token, then the same token confirmed.
inline void make_pair_answer(uint8_t *frame, uint8_t slot, uint16_t token) {
  uint8_t *p = &frame[payload_index(frame)];
  p[P_PASS] = 0x40 | slot;
  put_le16(&p[P_TRANSFER_ACK], get_le16(&p[P_TRANSFER_ACK]) | 1 << slot);
  put_le16(&p[P_PAIR_TOKEN], token);
  set_crc(frame);
}

// Writes and notifications acknowledged by a receiver: setpoint, on / off, timer; 00 01 = room temperature.
// Not the unpairing (00, e0 00): transfer acknowledged only.
inline bool receiver_accepts(uint8_t action, uint16_t reg) {
  return action == ACTION_WRITE ? (reg == 0x1631 || reg == 0x1641 || reg == 0x1661) : action == 0x00 && reg == 0x0001;
}

// Registers read by the thermostat when it wakes up. Returns false for a register we do not know.
inline bool receiver_register(uint16_t reg, bool on, uint8_t setpoint2, uint8_t *data) {
  data[0] = data[1] = 0;
  switch (reg) {
    case 0x1601:
      data[0] = data[1] = 0x01;
      return true;
    case 0x1641:
      data[0] = 0x01;
      return true;
    case 0x1611:  // setpoint x 2 + status, f5 21 when off
      data[0] = on ? setpoint2 : 0xf5;
      data[1] = on ? 0x00 : 0x21;
      return true;
    default:
      return false;
  }
}

}  // namespace frame
}  // namespace x3d_sniffer
}  // namespace esphome
