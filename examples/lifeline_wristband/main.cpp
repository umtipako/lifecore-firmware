#include <Arduino.h>   // needed for PlatformIO
#include <Mesh.h>

#if !defined(NRF52_PLATFORM)
  #error "lifeline_wristband currently supports nRF52 boards only (uses helpers/nrf52/SerialBLEInterface)"
#endif

#ifndef BLE_PIN_CODE
  #error "BLE_PIN_CODE must be defined for the wristband build"
#endif

#include <InternalFileSystem.h>
#include <helpers/ArduinoHelpers.h>
#include <helpers/SimpleMeshTables.h>
#include <target.h>

#include "MyMesh.h"
#include "LifeLineBle.h"

/* GLOBAL OBJECTS */
StdRNG fast_rng;
SimpleMeshTables tables;
MyMesh the_mesh(radio_driver, fast_rng, rtc_clock, tables);
LifeLineBle lifeline(the_mesh, board);
/* END GLOBAL OBJECTS */

void halt() {
  while (1) ;
}

void setup() {
  Serial.begin(115200);
  board.begin();

#ifdef HAS_EXTERNAL_WATCHDOG
  external_watchdog.begin();
#endif

  if (!radio_init()) { halt(); }

  fast_rng.begin(radio_driver.getRngSeed());

  InternalFS.begin();
  the_mesh.begin(InternalFS);
  the_mesh.applyRadioPrefs();

  lifeline.begin(BLE_PIN_CODE);

#if ENABLE_ADVERT_ON_BOOT == 1
  the_mesh.sendSelfAdvert(1200);   // slight delay so the radio settles
#endif

  board.onBootComplete();
}

void loop() {
  the_mesh.loop();
  lifeline.loop();
  rtc_clock.tick();
#ifdef HAS_EXTERNAL_WATCHDOG
  external_watchdog.loop();
#endif

  if (!the_mesh.hasPendingWork()) {
    board.sleep(0);   // nrf52 ignores the seconds param, sleeps until the next event
  }
}
