#pragma once

#include <Arduino.h>
#include <Mesh.h>
#include <helpers/ArduinoHelpers.h>
#include <helpers/IdentityStore.h>
#include <helpers/SimpleMeshTables.h>

#ifndef LORA_FREQ
  #define LORA_FREQ   869.618
#endif
#ifndef LORA_BW
  #define LORA_BW     62.5
#endif
#ifndef LORA_SF
  #define LORA_SF     8
#endif
#ifndef LORA_CR
  #define LORA_CR     5
#endif
#ifndef LORA_TX_POWER
  #define LORA_TX_POWER  20
#endif
#ifndef MAX_LORA_TX_POWER
  #define MAX_LORA_TX_POWER  LORA_TX_POWER
#endif

struct WristbandPrefs {   // persisted to /ll_prefs
  char node_name[32];
  float freq;             // MHz
  float bw;               // kHz
  uint8_t sf;
  uint8_t cr;
  int8_t tx_power_dbm;
  uint8_t reserved;
};

// Last SOS command received from the phone. The firmware only records it for
// now; what the wristband does with it (LED, haptics, mesh relay) depends on
// the LifeLine ADR and is not implemented yet.
struct SosEvent {
  uint8_t cmd;            // LL_CMD_SOS_*, 0 = none yet
  uint32_t received_at;   // RTC seconds
  uint8_t payload_len;
  uint8_t payload[32];
};

// Minimal mesh node for the wristband: it owns the identity and radio
// settings and announces itself with an advert. It does not repeat packets
// (mesh::Mesh::allowPacketForward() returns false) to save power.
class MyMesh : public mesh::Mesh {
  FILESYSTEM* _fs;
  WristbandPrefs _prefs;
  SosEvent _last_sos;

  void loadPrefs();

public:
  MyMesh(mesh::Radio& radio, mesh::RNG& rng, mesh::RTCClock& rtc, mesh::MeshTables& tables);

  void begin(FILESYSTEM& fs);
  void savePrefs();
  void applyRadioPrefs();
  void sendSelfAdvert(uint32_t delay_millis);
  bool hasPendingWork() const { return _mgr->getOutboundTotal() > 0; }

  const WristbandPrefs& getPrefs() const { return _prefs; }
  const char* getNodeName() const { return _prefs.node_name; }

  void recordSosEvent(uint8_t cmd, const uint8_t* payload, size_t len);
  const SosEvent& getLastSosEvent() const { return _last_sos; }
};
