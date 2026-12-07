#include "LifeLineBle.h"

#include <Utils.h>
#include <helpers/AdvertDataHelpers.h>

static_assert(LL_MAX_FRAME_SIZE == MAX_FRAME_SIZE, "LifeLine frame size must match the BLE transport");

LifeLineBle::LifeLineBle(MyMesh& mesh, mesh::MainBoard& board)
  : _mesh(mesh), _board(board), _proto(*this)
{
  _name[0] = 0;
}

void LifeLineBle::begin(uint32_t pin_code) {
  // BLE name = "LifeLine-" + first 2 bytes of the public key, e.g. LifeLine-A1B2
  mesh::Utils::toHex(_name, _mesh.self_id.pub_key, 2);
  _ble.begin(LIFELINE_BLE_NAME_PREFIX, _name, pin_code);
  _ble.enable();
}

void LifeLineBle::loop() {
  size_t len = _ble.checkRecvFrame(_in);
  if (len == 0) return;

  size_t out_len = _proto.handleFrame(_in, len, _out, sizeof(_out));
  if (out_len > 0) {
    _ble.writeFrame(_out, out_len);
  }
}

void LifeLineBle::getSelfInfo(LifeLineSelfInfo& info) {
  const WristbandPrefs& prefs = _mesh.getPrefs();
  info.adv_type = ADV_TYPE_CHAT;
  info.tx_power_dbm = prefs.tx_power_dbm;
  info.max_tx_power_dbm = MAX_LORA_TX_POWER;
  memcpy(info.pub_key, _mesh.self_id.pub_key, LL_PUB_KEY_SIZE);
  info.freq_khz = (uint32_t)(prefs.freq * 1000.0f + 0.5f);
  info.bw_hz = (uint32_t)(prefs.bw * 1000.0f + 0.5f);
  info.sf = prefs.sf;
  info.cr = prefs.cr;
  info.name = _mesh.getNodeName();
}

uint16_t LifeLineBle::getBattMilliVolts() {
  return _board.getBattMilliVolts();
}

void LifeLineBle::onAppStart(const uint8_t* payload, size_t len) {
  MESH_DEBUG_PRINTLN("LifeLine app connected");
}

void LifeLineBle::onPhoneLocation(int32_t lat_e6, int32_t lon_e6) {
  MESH_DEBUG_PRINTLN("phone location: %d, %d", lat_e6, lon_e6);
}

uint8_t LifeLineBle::onSosAck(const uint8_t* payload, size_t len) {
  _mesh.recordSosEvent(LL_CMD_SOS_ACK, payload, len);
  return 0;
}

uint8_t LifeLineBle::onSosResult(const uint8_t* payload, size_t len) {
  _mesh.recordSosEvent(LL_CMD_SOS_RESULT, payload, len);
  return 0;
}

uint8_t LifeLineBle::onSosCancel(const uint8_t* payload, size_t len) {
  _mesh.recordSosEvent(LL_CMD_SOS_CANCEL, payload, len);
  return 0;
}
