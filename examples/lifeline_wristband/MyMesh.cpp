#include "MyMesh.h"

#include <helpers/AdvertDataHelpers.h>
#include <helpers/StaticPoolPacketManager.h>
#include <target.h>

#define PREFS_FILE  "/ll_prefs"

MyMesh::MyMesh(mesh::Radio& radio, mesh::RNG& rng, mesh::RTCClock& rtc, mesh::MeshTables& tables)
  : mesh::Mesh(radio, *new ArduinoMillis(), rng, rtc, *new StaticPoolPacketManager(16), tables)
{
  _fs = NULL;
  memset(&_prefs, 0, sizeof(_prefs));
  _prefs.freq = LORA_FREQ;
  _prefs.bw = LORA_BW;
  _prefs.sf = LORA_SF;
  _prefs.cr = LORA_CR;
  _prefs.tx_power_dbm = LORA_TX_POWER;
  memset(&_last_sos, 0, sizeof(_last_sos));
}

void MyMesh::begin(FILESYSTEM& fs) {
  _fs = &fs;
  mesh::Mesh::begin();

#if defined(NRF52_PLATFORM)
  IdentityStore store(fs, "");
#else
  IdentityStore store(fs, "/identity");
  store.begin();
#endif
  if (!store.load("_main", self_id)) {
    self_id = radio_new_identity();
    int count = 0;
    while (count < 10 && (self_id.pub_key[0] == 0x00 || self_id.pub_key[0] == 0xFF)) {  // reserved id hashes
      self_id = radio_new_identity();
      count++;
    }
    store.save("_main", self_id);
  }

  // default name: hex of first 4 bytes of the public key (same as companion)
  mesh::Utils::toHex(_prefs.node_name, self_id.pub_key, 4);

  loadPrefs();
}

void MyMesh::loadPrefs() {
  if (!_fs->exists(PREFS_FILE)) return;
#if defined(RP2040_PLATFORM)
  File file = _fs->open(PREFS_FILE, "r");
#else
  File file = _fs->open(PREFS_FILE);
#endif
  if (file) {
    WristbandPrefs loaded;
    if (file.read((uint8_t *)&loaded, sizeof(loaded)) == sizeof(loaded)) {
      loaded.node_name[sizeof(loaded.node_name) - 1] = 0;
      _prefs = loaded;
    }
    file.close();
  }
}

void MyMesh::savePrefs() {
#if defined(NRF52_PLATFORM)
  _fs->remove(PREFS_FILE);
  File file = _fs->open(PREFS_FILE, FILE_O_WRITE);
#elif defined(RP2040_PLATFORM)
  File file = _fs->open(PREFS_FILE, "w");
#else
  File file = _fs->open(PREFS_FILE, "w", true);
#endif
  if (file) {
    file.write((const uint8_t *)&_prefs, sizeof(_prefs));
    file.close();
  }
}

void MyMesh::applyRadioPrefs() {
  radio_driver.setParams(_prefs.freq, _prefs.bw, _prefs.sf, _prefs.cr);
  radio_driver.setTxPower(_prefs.tx_power_dbm);
}

void MyMesh::sendSelfAdvert(uint32_t delay_millis) {
  uint8_t app_data[MAX_ADVERT_DATA_SIZE];
  uint8_t app_data_len;
  {
    AdvertDataBuilder builder(ADV_TYPE_CHAT, _prefs.node_name);
    app_data_len = builder.encodeTo(app_data);
  }
  mesh::Packet* pkt = createAdvert(self_id, app_data, app_data_len);
  if (pkt) {
    sendFlood(pkt, delay_millis);
  }
}

void MyMesh::recordSosEvent(uint8_t cmd, const uint8_t* payload, size_t len) {
  _last_sos.cmd = cmd;
  _last_sos.received_at = getRTCClock()->getCurrentTime();
  if (len > sizeof(_last_sos.payload)) len = sizeof(_last_sos.payload);
  _last_sos.payload_len = (uint8_t)len;
  if (len > 0) memcpy(_last_sos.payload, payload, len);
  MESH_DEBUG_PRINTLN("SOS cmd 0x%02X from phone (%d bytes)", (uint32_t)cmd, (uint32_t)len);
}
