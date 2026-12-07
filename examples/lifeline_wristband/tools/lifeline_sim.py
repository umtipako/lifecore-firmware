#!/usr/bin/env python3
"""LifeLine wristband BLE protocol simulator / conformance tool.

Contains a pure-Python reference model of the wristband side of the phone
<-> wristband protocol (see ../README.md) and three commands:

  vectors [PATH]   write the golden request/response vectors produced by the
                   reference model (default: lifeline_vectors.txt next to
                   this script). The C++ unit tests replay the same file
                   against LifeLineProtocol, so both implementations must
                   agree byte for byte.
  check [PATH]     replay a vectors file against the reference model.
  ble [--address ADDR] [--name-prefix LifeLine-]
                   connect to a real wristband over BLE (Nordic UART
                   service) and run a structural conformance suite. Needs
                   `pip install bleak`; no hardware is needed for the other
                   two commands.

Only the Python standard library is used, apart from bleak for `ble`.
"""

from __future__ import annotations

import argparse
import asyncio
import os
import struct
import sys
from dataclasses import dataclass, field
from typing import Iterable, List, Optional, Tuple

# ---- protocol constants (keep in sync with LifeLineProtocol.h) -------------

CMD_APP_START = 0x01
CMD_GET_BATT = 0x14
CMD_SET_LOCATION = 0xF0
CMD_SOS_ACK = 0xF1
CMD_SOS_RESULT = 0xF2
CMD_SOS_CANCEL = 0xF3

RESP_OK = 0x00
RESP_ERR = 0x01
RESP_SELF_INFO = 0x05
RESP_BATT = 0x0C

ERR_UNSUPPORTED_CMD = 1
ERR_ILLEGAL_ARG = 6

MAX_FRAME_SIZE = 176
PUB_KEY_SIZE = 32
MAX_NAME_LEN = 32
SELF_INFO_FIXED_LEN = 58
BATT_FRAME_LEN = 11
LAT_LIMIT_E6 = 90_000_000
LON_LIMIT_E6 = 180_000_000

NUS_SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"   # phone writes here
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   # wristband notifies here

DEFAULT_VECTORS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "lifeline_vectors.txt")


# ---- frame builders (what a phone sends) ------------------------------------

def app_start(app_name: str = "", app_ver: int = 3) -> bytes:
    if not app_name:
        return bytes([CMD_APP_START])
    return bytes([CMD_APP_START, app_ver]) + bytes(6) + app_name.encode("utf-8")


def get_batt() -> bytes:
    return bytes([CMD_GET_BATT])


def set_location(lat_e6: int, lon_e6: int, alt: Optional[int] = None) -> bytes:
    frame = bytes([CMD_SET_LOCATION]) + struct.pack("<ii", lat_e6, lon_e6)
    if alt is not None:
        frame += struct.pack("<i", alt)
    return frame


def sos(cmd: int, payload: bytes = b"") -> bytes:
    return bytes([cmd]) + payload


# ---- frame parsers (what a phone receives) ----------------------------------

@dataclass
class SelfInfo:
    adv_type: int
    tx_power_dbm: int
    max_tx_power_dbm: int
    pub_key: bytes
    lat_e6: int
    lon_e6: int
    freq_khz: int
    bw_hz: int
    sf: int
    cr: int
    name: str


def parse_self_info(frame: bytes) -> SelfInfo:
    if len(frame) < SELF_INFO_FIXED_LEN or frame[0] != RESP_SELF_INFO:
        raise ValueError(f"not a SELF_INFO frame: {frame.hex()}")
    adv_type, tx, max_tx = frame[1], struct.unpack("<b", frame[2:3])[0], struct.unpack("<b", frame[3:4])[0]
    pub_key = frame[4:36]
    lat, lon = struct.unpack("<ii", frame[36:44])
    freq, bw = struct.unpack("<II", frame[48:56])
    sf, cr = frame[56], frame[57]
    name = frame[58:].decode("utf-8", errors="replace")
    return SelfInfo(adv_type, tx, max_tx, pub_key, lat, lon, freq, bw, sf, cr, name)


def parse_batt(frame: bytes) -> Tuple[int, int, int]:
    if len(frame) != BATT_FRAME_LEN or frame[0] != RESP_BATT:
        raise ValueError(f"not a BATT frame: {frame.hex()}")
    return struct.unpack("<HII", frame[1:])


# ---- reference wristband model ---------------------------------------------

@dataclass
class FakeWristbandConfig:
    """Fixed values used for the golden vectors. The C++ test fixture
    (test/test_lifeline_protocol) uses exactly the same numbers."""
    adv_type: int = 1
    tx_power_dbm: int = 22
    max_tx_power_dbm: int = 22
    pub_key: bytes = bytes(range(PUB_KEY_SIZE))
    freq_khz: int = 869618
    bw_hz: int = 62500
    sf: int = 8
    cr: int = 5
    name: str = "LifeLine-TEST"
    batt_mv: int = 3950
    storage_used_kb: int = 12
    storage_total_kb: int = 256


@dataclass
class WristbandModel:
    cfg: FakeWristbandConfig = field(default_factory=FakeWristbandConfig)
    lat_e6: int = 0
    lon_e6: int = 0
    has_location: bool = False
    sos_log: List[Tuple[int, bytes]] = field(default_factory=list)

    @staticmethod
    def _err(code: int) -> bytes:
        return bytes([RESP_ERR, code])

    def handle(self, frame: bytes) -> bytes:
        """Returns the reply frame; b"" means no reply."""
        if not frame:
            return b""
        cmd, payload = frame[0], frame[1:]

        if cmd == CMD_APP_START:
            c = self.cfg
            name = c.name.encode("utf-8")[:MAX_NAME_LEN]
            return (bytes([RESP_SELF_INFO, c.adv_type])
                    + struct.pack("<bb", c.tx_power_dbm, c.max_tx_power_dbm)
                    + c.pub_key
                    + struct.pack("<ii", self.lat_e6, self.lon_e6)
                    + bytes(4)                      # multi_acks, loc policy, telemetry, manual add
                    + struct.pack("<II", c.freq_khz, c.bw_hz)
                    + bytes([c.sf, c.cr])
                    + name)

        if cmd == CMD_GET_BATT:
            c = self.cfg
            return bytes([RESP_BATT]) + struct.pack("<HII", c.batt_mv, c.storage_used_kb, c.storage_total_kb)

        if cmd == CMD_SET_LOCATION:
            if len(frame) < 9:
                return self._err(ERR_ILLEGAL_ARG)
            lat, lon = struct.unpack("<ii", frame[1:9])
            if not (-LAT_LIMIT_E6 <= lat <= LAT_LIMIT_E6 and -LON_LIMIT_E6 <= lon <= LON_LIMIT_E6):
                return self._err(ERR_ILLEGAL_ARG)
            self.lat_e6, self.lon_e6, self.has_location = lat, lon, True
            return bytes([RESP_OK])

        if cmd in (CMD_SOS_ACK, CMD_SOS_RESULT, CMD_SOS_CANCEL):
            self.sos_log.append((cmd, bytes(payload)))
            return bytes([RESP_OK])

        return self._err(ERR_UNSUPPORTED_CMD)


# ---- golden vectors ----------------------------------------------------------

def golden_cases() -> List[Tuple[str, bytes]]:
    """Ordered (comment, request) pairs. Order matters: the model is stateful."""
    return [
        ("APP_START, bare command code, no location yet", app_start()),
        ("APP_START, companion style [01][ver][6 reserved][name]", app_start("LifeLine")),
        ("GET_BATT", get_batt()),
        ("GET_BATT with trailing bytes (ignored)", get_batt() + b"\x00\x00"),
        ("SET_LOCATION Ankara 39.925533, 32.866287", set_location(39_925_533, 32_866_287)),
        ("APP_START reports the phone location", app_start()),
        ("SET_LOCATION with altitude, southern/eastern hemisphere", set_location(-33_868_820, 151_209_296, alt=58)),
        ("SET_LOCATION too short (8 bytes)", set_location(1, 2)[:8]),
        ("SET_LOCATION lat out of range (+90.000001)", set_location(90_000_001, 0)),
        ("SET_LOCATION lon out of range (-180.000001)", set_location(0, -180_000_001)),
        ("APP_START: rejected frames left the location unchanged", app_start()),
        ("SET_LOCATION edge values +90 / -180", set_location(90_000_000, -180_000_000)),
        ("APP_START reports the edge location", app_start()),
        ("SOS_ACK, no payload", sos(CMD_SOS_ACK)),
        ("SOS_ACK with payload", sos(CMD_SOS_ACK, bytes.fromhex("0102030405"))),
        ("SOS_RESULT", sos(CMD_SOS_RESULT, b"\x01")),
        ("SOS_CANCEL", sos(CMD_SOS_CANCEL)),
        ("unknown command 0x02 (companion SEND_TXT_MSG is not supported)", bytes([0x02, 0x00])),
        ("unknown command 0x00", bytes([0x00])),
        ("unknown command 0xFF", bytes([0xFF, 0x01, 0x02])),
        ("empty frame: no reply", b""),
    ]


def _hex(b: bytes) -> str:
    return " ".join(f"{x:02x}" for x in b)


def write_vectors(path: str) -> None:
    model = WristbandModel()
    lines = [
        "# LifeLine wristband BLE protocol golden vectors.",
        "# Generated by tools/lifeline_sim.py from the Python reference model; do not edit by hand.",
        "# Replayed in order against one fresh protocol instance (the protocol is stateful).",
        "# '>' = phone -> wristband request, '<' = expected reply (empty = no reply). Hex, little-endian fields.",
        "# Fixture: pub_key=00..1f, name='LifeLine-TEST', adv_type=1, tx=22, max_tx=22,",
        "#          freq=869618 kHz, bw=62500 Hz, sf=8, cr=5, batt=3950 mV, storage 12/256 kB,",
        "#          all SOS commands accepted.",
        "",
    ]
    for comment, req in golden_cases():
        resp = model.handle(req)
        lines += [f"# {comment}", f"> {_hex(req)}".rstrip(), f"< {_hex(resp)}".rstrip(), ""]
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines))
    print(f"wrote {len(golden_cases())} vectors to {path}")


def read_vectors(path: str) -> List[Tuple[bytes, bytes]]:
    pairs: List[Tuple[bytes, bytes]] = []
    pending: Optional[bytes] = None
    with open(path, encoding="utf-8") as f:
        for lineno, raw in enumerate(f, 1):
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            kind, data = line[0], bytes.fromhex(line[1:].replace(" ", ""))
            if kind == ">" and pending is None:
                pending = data
            elif kind == "<" and pending is not None:
                pairs.append((pending, data))
                pending = None
            else:
                raise ValueError(f"{path}:{lineno}: unexpected '{line}'")
    if pending is not None:
        raise ValueError(f"{path}: request without reply at end of file")
    return pairs


def check_vectors(path: str) -> int:
    model = WristbandModel()
    failures = 0
    pairs = read_vectors(path)
    for i, (req, expected) in enumerate(pairs):
        got = model.handle(req)
        if got != expected:
            failures += 1
            print(f"vector {i}: request {_hex(req)}\n  expected {_hex(expected)}\n  got      {_hex(got)}")
    print(f"{len(pairs) - failures}/{len(pairs)} vectors OK")
    return 1 if failures else 0


# ---- BLE conformance against real hardware -----------------------------------

async def _ble_suite(address: Optional[str], name_prefix: str, timeout: float) -> int:
    try:
        from bleak import BleakClient, BleakScanner
    except ImportError:
        print("the 'ble' command needs bleak: pip install bleak")
        return 2

    if address is None:
        print(f"scanning for '{name_prefix}*' ...")
        devices = await BleakScanner.discover(timeout=timeout)
        matches = [d for d in devices if (d.name or "").startswith(name_prefix)]
        if not matches:
            print("no wristband found")
            return 2
        address = matches[0].address
        print(f"found {matches[0].name} ({address})")

    replies: asyncio.Queue = asyncio.Queue()

    async with BleakClient(address) as client:
        await client.start_notify(NUS_TX, lambda _h, data: replies.put_nowait(bytes(data)))

        async def xfer(req: bytes) -> bytes:
            await client.write_gatt_char(NUS_RX, req, response=True)
            return await asyncio.wait_for(replies.get(), timeout)

        results: List[Tuple[str, bool, str]] = []

        def expect(name: str, ok: bool, detail: str = "") -> None:
            results.append((name, ok, detail))
            print(f"[{'PASS' if ok else 'FAIL'}] {name}{(': ' + detail) if detail else ''}")

        r = await xfer(app_start("lifeline_sim"))
        try:
            info = parse_self_info(r)
            expect("APP_START -> SELF_INFO", True, f"name={info.name!r} freq={info.freq_khz}kHz sf={info.sf}")
            expect("SELF_INFO name is LifeLine node name", len(info.name) > 0)
        except ValueError as e:
            expect("APP_START -> SELF_INFO", False, str(e))

        r = await xfer(get_batt())
        try:
            mv, used, total = parse_batt(r)
            expect("GET_BATT -> BATT", 2500 <= mv <= 4500, f"{mv} mV, storage {used}/{total} kB")
        except ValueError as e:
            expect("GET_BATT -> BATT", False, str(e))

        r = await xfer(set_location(39_925_533, 32_866_287))
        expect("SET_LOCATION valid -> OK", r == bytes([RESP_OK]), _hex(r))
        r = await xfer(app_start())
        try:
            info = parse_self_info(r)
            expect("SELF_INFO echoes phone location", (info.lat_e6, info.lon_e6) == (39_925_533, 32_866_287),
                   f"{info.lat_e6}, {info.lon_e6}")
        except ValueError as e:
            expect("SELF_INFO echoes phone location", False, str(e))

        r = await xfer(set_location(1, 2)[:8])
        expect("SET_LOCATION short -> ERR ILLEGAL_ARG", r == bytes([RESP_ERR, ERR_ILLEGAL_ARG]), _hex(r))
        r = await xfer(set_location(90_000_001, 0))
        expect("SET_LOCATION out of range -> ERR ILLEGAL_ARG", r == bytes([RESP_ERR, ERR_ILLEGAL_ARG]), _hex(r))

        for cmd, label in ((CMD_SOS_ACK, "SOS_ACK"), (CMD_SOS_RESULT, "SOS_RESULT"), (CMD_SOS_CANCEL, "SOS_CANCEL")):
            r = await xfer(sos(cmd))
            expect(f"{label} -> OK", r == bytes([RESP_OK]), _hex(r))

        r = await xfer(bytes([0xEE]))
        expect("unknown command -> ERR UNSUPPORTED_CMD", r == bytes([RESP_ERR, ERR_UNSUPPORTED_CMD]), _hex(r))

        failed = sum(1 for _, ok, _ in results if not ok)
        print(f"{len(results) - failed}/{len(results)} checks passed")
        return 1 if failed else 0


# ---- CLI ---------------------------------------------------------------------

def main(argv: Optional[Iterable[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="command", required=True)

    p = sub.add_parser("vectors", help="write golden vectors from the reference model")
    p.add_argument("path", nargs="?", default=DEFAULT_VECTORS)

    p = sub.add_parser("check", help="replay a vectors file against the reference model")
    p.add_argument("path", nargs="?", default=DEFAULT_VECTORS)

    p = sub.add_parser("ble", help="run the conformance suite against a real wristband")
    p.add_argument("--address", help="BLE address; scans by name prefix when omitted")
    p.add_argument("--name-prefix", default="LifeLine-")
    p.add_argument("--timeout", type=float, default=5.0)

    args = ap.parse_args(argv)
    if args.command == "vectors":
        write_vectors(args.path)
        return 0
    if args.command == "check":
        return check_vectors(args.path)
    return asyncio.run(_ble_suite(args.address, args.name_prefix, args.timeout))


if __name__ == "__main__":
    sys.exit(main())
