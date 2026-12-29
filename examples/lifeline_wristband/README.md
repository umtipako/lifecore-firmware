# LifeLine wristband firmware

Firmware for the LifeLine wristband: an nRF52 MeshCore node that talks to the
LifeLine phone app over BLE (Nordic UART service).

The BLE contract is defined in the LifeLine repo:
`refs/adrs/2026-09-28-wristband-ble-contract-and-simulator.md`
(Dart reference: `packages/lifeline_protocol/lib/src/frames.dart`).
That ADR is not in this repository, nor in the public `Seray-D/LifeLineWear`
repository (as of 2026-12-29 that one only has a README and a backlog). The
layouts below are what the firmware
implements today; see **Open questions** for the parts still to be checked
against the ADR.

## Layout

| File | Role |
|------|------|
| `LifeLineProtocol.h/.cpp` | Frame parsing and encoding. No Arduino, radio or BLE dependency, so it is unit tested on the PC. |
| `LifeLineBle.h/.cpp` | nRF52 glue: moves frames between `SerialBLEInterface` and `LifeLineProtocol`, and answers the protocol from `MyMesh` and the board. |
| `MyMesh.h/.cpp` | Minimal mesh node: identity, radio prefs, self advert. Does not repeat packets. |
| `main.cpp` | Entry point. |
| `tools/lifeline_sim.py` | Python reference model, golden vector generator and BLE conformance client. |
| `tools/lifeline_vectors.txt` | Golden request/reply vectors, replayed by both the Python model and the C++ tests. |

## Frames

All integers are little-endian. Every request gets exactly one reply, except an
empty frame, which gets none.

### Phone -> wristband

| Code | Name | Layout | Reply |
|------|------|--------|-------|
| `0x01` | APP_START | `[01]`, or companion style `[01][app_ver][6 reserved][app name]` | SELF_INFO |
| `0x14` | GET_BATT | `[14]` (extra bytes ignored) | BATT |
| `0xF0` | SET_LOCATION | `[F0][lat i32][lon i32]` (+ optional bytes, e.g. altitude, ignored). Values in degrees x 1e6. | OK, or ERR ILLEGAL_ARG if shorter than 9 bytes or outside ±90 / ±180 |
| `0xF1` | SOS_ACK | `[F1][payload...]` | OK |
| `0xF2` | SOS_RESULT | `[F2][payload...]` | OK |
| `0xF3` | SOS_CANCEL | `[F3][payload...]` | OK |
| other | | | ERR UNSUPPORTED_CMD |

The phone location is kept in RAM only. A rejected SET_LOCATION leaves the
previous value unchanged.

### Wristband -> phone

| Code | Name | Layout |
|------|------|--------|
| `0x00` | OK | `[00]` |
| `0x01` | ERR | `[01][err]`, with `err` = 1 (UNSUPPORTED_CMD) or 6 (ILLEGAL_ARG) |
| `0x05` | SELF_INFO | `[05][adv_type][tx_dbm][max_tx_dbm][pub_key 32][lat i32][lon i32][0][0][0][0][freq_khz u32][bw_hz u32][sf][cr][name...]` (58 bytes + name of up to 32 bytes) |
| `0x0C` | BATT | `[0C][batt_mv u16][storage_used_kb u32][storage_total_kb u32]` (11 bytes) |

`0x01`/`0x14` and `0x05`/`0x0C` use the same codes and byte layouts as the
MeshCore companion protocol (`CMD_APP_START`, `CMD_GET_BATT_AND_STORAGE`,
`RESP_CODE_SELF_INFO`, `RESP_CODE_BATT_AND_STORAGE`). Existing companion
parsers can therefore read them. In SELF_INFO, lat/lon are the last location the
phone sent (0 until then). The four companion-only bytes (multi_acks,
advert_loc_policy, telemetry modes, manual_add_contacts) are always 0.

The BLE device name is `LifeLine-` followed by the first 2 bytes of the node's
public key in hex, e.g. `LifeLine-A1B2`. Pairing uses `BLE_PIN_CODE`.

## Building

```sh
pio run -e Heltec_t114_lifeline_wristband             # firmware for the Heltec T114
pio run -e Heltec_t114_lifeline_wristband -t upload   # flash
```

To add another nRF52 board, copy the `Heltec_t114_lifeline_wristband` env
from `variants/heltec_t114/platformio.ini` into that board's `platformio.ini`.

## Testing without hardware

```sh
pio test -e native_lifeline                               # C++ unit tests + golden vectors
python3 examples/lifeline_wristband/tools/lifeline_sim.py check     # Python model vs. vectors
python3 examples/lifeline_wristband/tools/lifeline_sim.py vectors   # regenerate vectors after a protocol change
```

The golden vectors are generated from the Python model and replayed by
`test/test_lifeline_protocol`. When the two implementations disagree, the C++
test fails. The same file can be fed to the Dart `frames.dart` tests to check
the phone side.

## Testing against a real wristband

```sh
pip install bleak
python3 examples/lifeline_wristband/tools/lifeline_sim.py ble            # scans for LifeLine-*
python3 examples/lifeline_wristband/tools/lifeline_sim.py ble --address AA:BB:CC:DD:EE:FF
```

This command runs the same command set over BLE. It checks the reply structure,
because a real device has its own key, name and battery reading.

## Open questions (check against the ADR)

1. **SOS payloads.** SOS_ACK / SOS_RESULT / SOS_CANCEL accept any payload and
   always reply OK. The firmware records the last one (`MyMesh::recordSosEvent`)
   and does nothing else yet. What each command carries, and what the
   wristband must do (LED, haptics, mesh relay), has to come from the ADR.
2. **Wristband-initiated SOS.** No frame for "wristband raised SOS" is defined
   yet, so a button press cannot be reported to the phone.
3. **APP_START length.** A bare `[01]` is accepted. The companion protocol
   requires at least 8 bytes.
4. **SELF_INFO layout.** It reuses the companion layout. If the ADR defines a
   shorter LifeLine-specific layout, only `LifeLineProtocol::writeSelfInfo`,
   the Python model and the regenerated vectors need to change.
