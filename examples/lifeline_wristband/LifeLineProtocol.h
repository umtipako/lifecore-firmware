#pragma once

// Hardware-independent core of the phone <-> wristband BLE protocol.
//
// This file must not depend on Arduino, the radio, BLE or the mesh: it is
// compiled both into the nRF52 firmware and into the native unit tests
// (pio test -e native_lifeline).
//
// The contract is defined in the LifeLine repo:
//   refs/adrs/2026-09-28-wristband-ble-contract-and-simulator.md
//   (Dart reference: packages/lifeline_protocol/lib/src/frames.dart)
// The byte layouts implemented here are documented in README.md next to this
// file, together with the assumptions that still have to be checked against
// that ADR.

#include <stddef.h>
#include <stdint.h>

// ---- command codes (phone -> wristband) -----------------------------------
// 0x01 and 0x14 share their codes and layouts with the MeshCore companion
// protocol (CMD_APP_START, CMD_GET_BATT_AND_STORAGE); 0xF0..0xF3 are LifeLine
// extensions.
#define LL_CMD_APP_START          0x01
#define LL_CMD_GET_BATT           0x14
#define LL_CMD_SET_LOCATION       0xF0
#define LL_CMD_SOS_ACK            0xF1
#define LL_CMD_SOS_RESULT         0xF2
#define LL_CMD_SOS_CANCEL         0xF3

// ---- response codes (wristband -> phone) ----------------------------------
#define LL_RESP_OK                0x00
#define LL_RESP_ERR               0x01
#define LL_RESP_SELF_INFO         0x05
#define LL_RESP_BATT              0x0C

// ---- error codes (second byte of an LL_RESP_ERR frame) ---------------------
#define LL_ERR_UNSUPPORTED_CMD    1
#define LL_ERR_ILLEGAL_ARG        6

// Largest frame either side may send. Equal to MAX_FRAME_SIZE of the BLE
// transport (src/helpers/BaseSerialInterface.h).
#define LL_MAX_FRAME_SIZE         176

#define LL_PUB_KEY_SIZE           32
#define LL_MAX_NAME_LEN           32   // bytes of node name copied into SELF_INFO

// Fixed frame sizes / offsets
#define LL_SET_LOCATION_MIN_LEN   9    // code + lat(4) + lon(4)
#define LL_BATT_FRAME_LEN         11   // code + mv(2) + used_kb(4) + total_kb(4)
#define LL_SELF_INFO_FIXED_LEN    58   // everything before the node name

#define LL_LAT_LIMIT_E6           90000000L
#define LL_LON_LIMIT_E6           180000000L

// What the wristband reports about itself in reply to APP_START.
struct LifeLineSelfInfo {
  uint8_t  adv_type;          // ADV_TYPE_* of this node (1 = chat)
  int8_t   tx_power_dbm;
  int8_t   max_tx_power_dbm;
  uint8_t  pub_key[LL_PUB_KEY_SIZE];
  uint32_t freq_khz;          // LoRa frequency, kHz (869.618 MHz -> 869618)
  uint32_t bw_hz;             // LoRa bandwidth, Hz (62.5 kHz -> 62500)
  uint8_t  sf;
  uint8_t  cr;
  const char* name;           // NUL terminated, truncated to LL_MAX_NAME_LEN
};

// Everything the protocol needs from the rest of the firmware. The firmware
// implements it on top of MyMesh + MainBoard; the unit tests use a fake.
class LifeLineHost {
public:
  virtual ~LifeLineHost() { }

  virtual void getSelfInfo(LifeLineSelfInfo& info) = 0;
  virtual uint16_t getBattMilliVolts() = 0;
  virtual void getStorageKb(uint32_t& used_kb, uint32_t& total_kb) { used_kb = total_kb = 0; }

  // Notifications. `payload` points at the bytes after the command code.
  virtual void onAppStart(const uint8_t* /*payload*/, size_t /*len*/) { }
  virtual void onPhoneLocation(int32_t /*lat_e6*/, int32_t /*lon_e6*/) { }

  // SOS commands: return 0 to answer OK, or an LL_ERR_* code to answer ERR.
  // The default is "not supported" so a host has to opt in explicitly.
  virtual uint8_t onSosAck(const uint8_t* /*payload*/, size_t /*len*/) { return LL_ERR_UNSUPPORTED_CMD; }
  virtual uint8_t onSosResult(const uint8_t* /*payload*/, size_t /*len*/) { return LL_ERR_UNSUPPORTED_CMD; }
  virtual uint8_t onSosCancel(const uint8_t* /*payload*/, size_t /*len*/) { return LL_ERR_UNSUPPORTED_CMD; }
};

class LifeLineProtocol {
  LifeLineHost& _host;
  int32_t _phone_lat, _phone_lon;   // last SET_LOCATION, x1e6, RAM only
  bool _has_location;

  size_t writeOk(uint8_t* out, size_t out_max);
  size_t writeErr(uint8_t* out, size_t out_max, uint8_t code);
  size_t writeSelfInfo(uint8_t* out, size_t out_max);
  size_t writeBattery(uint8_t* out, size_t out_max);
  size_t handleSetLocation(const uint8_t* frame, size_t len, uint8_t* out, size_t out_max);

public:
  explicit LifeLineProtocol(LifeLineHost& host);

  // Processes one complete request frame and writes the reply into `out`.
  // Returns the reply length, or 0 when there is nothing to send (empty
  // frame, or `out` too small to hold any reply).
  size_t handleFrame(const uint8_t* frame, size_t len, uint8_t* out, size_t out_max);

  bool hasPhoneLocation() const { return _has_location; }
  int32_t getPhoneLat() const { return _phone_lat; }
  int32_t getPhoneLon() const { return _phone_lon; }
  void clearPhoneLocation();
};
