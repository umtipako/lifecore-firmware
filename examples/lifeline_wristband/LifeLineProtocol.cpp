#include "LifeLineProtocol.h"

#include <string.h>

// All multi-byte integers on the wire are little-endian. They are encoded
// byte by byte so the result does not depend on the host CPU.
static void putU16(uint8_t* dst, uint16_t v) {
  dst[0] = (uint8_t)(v & 0xFF);
  dst[1] = (uint8_t)(v >> 8);
}

static void putU32(uint8_t* dst, uint32_t v) {
  dst[0] = (uint8_t)(v & 0xFF);
  dst[1] = (uint8_t)((v >> 8) & 0xFF);
  dst[2] = (uint8_t)((v >> 16) & 0xFF);
  dst[3] = (uint8_t)(v >> 24);
}

static int32_t getI32(const uint8_t* src) {
  uint32_t v = (uint32_t)src[0] | ((uint32_t)src[1] << 8) | ((uint32_t)src[2] << 16) | ((uint32_t)src[3] << 24);
  return (int32_t)v;
}

LifeLineProtocol::LifeLineProtocol(LifeLineHost& host) : _host(host) {
  clearPhoneLocation();
}

void LifeLineProtocol::clearPhoneLocation() {
  _phone_lat = 0;
  _phone_lon = 0;
  _has_location = false;
}

size_t LifeLineProtocol::writeOk(uint8_t* out, size_t out_max) {
  if (out_max < 1) return 0;
  out[0] = LL_RESP_OK;
  return 1;
}

size_t LifeLineProtocol::writeErr(uint8_t* out, size_t out_max, uint8_t code) {
  if (out_max < 2) return 0;
  out[0] = LL_RESP_ERR;
  out[1] = code;
  return 2;
}

// Layout is identical to the MeshCore companion RESP_CODE_SELF_INFO frame,
// so existing companion parsers can read it. Fields the wristband has no use
// for (multi_acks, advert_loc_policy, telemetry modes, manual_add_contacts)
// are sent as 0.
size_t LifeLineProtocol::writeSelfInfo(uint8_t* out, size_t out_max) {
  if (out_max < LL_SELF_INFO_FIXED_LEN) return writeErr(out, out_max, LL_ERR_ILLEGAL_ARG);

  LifeLineSelfInfo info;
  memset(&info, 0, sizeof(info));
  _host.getSelfInfo(info);

  size_t i = 0;
  out[i++] = LL_RESP_SELF_INFO;
  out[i++] = info.adv_type;
  out[i++] = (uint8_t)info.tx_power_dbm;
  out[i++] = (uint8_t)info.max_tx_power_dbm;
  memcpy(&out[i], info.pub_key, LL_PUB_KEY_SIZE); i += LL_PUB_KEY_SIZE;
  putU32(&out[i], (uint32_t)_phone_lat); i += 4;
  putU32(&out[i], (uint32_t)_phone_lon); i += 4;
  out[i++] = 0;   // multi_acks
  out[i++] = 0;   // advert_loc_policy
  out[i++] = 0;   // telemetry modes
  out[i++] = 0;   // manual_add_contacts
  putU32(&out[i], info.freq_khz); i += 4;
  putU32(&out[i], info.bw_hz); i += 4;
  out[i++] = info.sf;
  out[i++] = info.cr;

  if (info.name) {
    size_t n = strlen(info.name);
    if (n > LL_MAX_NAME_LEN) n = LL_MAX_NAME_LEN;
    if (n > out_max - i) n = out_max - i;
    memcpy(&out[i], info.name, n);
    i += n;
  }
  return i;
}

size_t LifeLineProtocol::writeBattery(uint8_t* out, size_t out_max) {
  if (out_max < LL_BATT_FRAME_LEN) return writeErr(out, out_max, LL_ERR_ILLEGAL_ARG);

  uint32_t used_kb = 0, total_kb = 0;
  _host.getStorageKb(used_kb, total_kb);

  out[0] = LL_RESP_BATT;
  putU16(&out[1], _host.getBattMilliVolts());
  putU32(&out[3], used_kb);
  putU32(&out[7], total_kb);
  return LL_BATT_FRAME_LEN;
}

size_t LifeLineProtocol::handleSetLocation(const uint8_t* frame, size_t len, uint8_t* out, size_t out_max) {
  if (len < LL_SET_LOCATION_MIN_LEN) return writeErr(out, out_max, LL_ERR_ILLEGAL_ARG);

  int32_t lat = getI32(&frame[1]);
  int32_t lon = getI32(&frame[5]);
  // any bytes after lon (e.g. altitude) are reserved and ignored
  if (lat > LL_LAT_LIMIT_E6 || lat < -LL_LAT_LIMIT_E6 || lon > LL_LON_LIMIT_E6 || lon < -LL_LON_LIMIT_E6) {
    return writeErr(out, out_max, LL_ERR_ILLEGAL_ARG);
  }

  _phone_lat = lat;
  _phone_lon = lon;
  _has_location = true;
  _host.onPhoneLocation(lat, lon);
  return writeOk(out, out_max);
}

size_t LifeLineProtocol::handleFrame(const uint8_t* frame, size_t len, uint8_t* out, size_t out_max) {
  if (frame == NULL || len == 0 || out == NULL) return 0;

  const uint8_t* payload = &frame[1];
  size_t payload_len = len - 1;

  switch (frame[0]) {
    case LL_CMD_APP_START:
      // Companion apps send [01][app_ver][6 reserved][app name]; LifeLine only
      // needs the code, so shorter frames are accepted too.
      _host.onAppStart(payload, payload_len);
      return writeSelfInfo(out, out_max);

    case LL_CMD_GET_BATT:
      return writeBattery(out, out_max);

    case LL_CMD_SET_LOCATION:
      return handleSetLocation(frame, len, out, out_max);

    case LL_CMD_SOS_ACK:
    case LL_CMD_SOS_RESULT:
    case LL_CMD_SOS_CANCEL: {
      uint8_t err;
      if (frame[0] == LL_CMD_SOS_ACK) {
        err = _host.onSosAck(payload, payload_len);
      } else if (frame[0] == LL_CMD_SOS_RESULT) {
        err = _host.onSosResult(payload, payload_len);
      } else {
        err = _host.onSosCancel(payload, payload_len);
      }
      return err == 0 ? writeOk(out, out_max) : writeErr(out, out_max, err);
    }

    default:
      return writeErr(out, out_max, LL_ERR_UNSUPPORTED_CMD);
  }
}
