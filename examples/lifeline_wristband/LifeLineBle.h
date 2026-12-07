#pragma once

#include <Arduino.h>
#include <helpers/nrf52/SerialBLEInterface.h>
#include "LifeLineProtocol.h"
#include "MyMesh.h"

// Phone <-> wristband BLE link. The contract is defined in the LifeLine repo:
// refs/adrs/2026-09-28-wristband-ble-contract-and-simulator.md
// (Dart reference: packages/lifeline_protocol/lib/src/frames.dart)
//
// This class is only the nRF52 glue: it moves frames between the Nordic UART
// service and LifeLineProtocol, and answers the protocol's questions from
// MyMesh and the board. The frame logic itself lives in LifeLineProtocol.

#define LIFELINE_BLE_NAME_PREFIX  "LifeLine-"

class LifeLineBle : public LifeLineHost {
  SerialBLEInterface _ble;
  MyMesh& _mesh;
  mesh::MainBoard& _board;
  LifeLineProtocol _proto;
  char _name[16];             // id part of the BLE name, e.g. "A1B2"
  uint8_t _in[MAX_FRAME_SIZE];
  uint8_t _out[MAX_FRAME_SIZE];

public:
  LifeLineBle(MyMesh& mesh, mesh::MainBoard& board);

  void begin(uint32_t pin_code);
  void loop();
  bool isConnected() const { return _ble.isConnected(); }

  // LifeLineHost
  void getSelfInfo(LifeLineSelfInfo& info) override;
  uint16_t getBattMilliVolts() override;
  void onAppStart(const uint8_t* payload, size_t len) override;
  void onPhoneLocation(int32_t lat_e6, int32_t lon_e6) override;
  uint8_t onSosAck(const uint8_t* payload, size_t len) override;
  uint8_t onSosResult(const uint8_t* payload, size_t len) override;
  uint8_t onSosCancel(const uint8_t* payload, size_t len) override;
};
