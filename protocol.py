"""
KADRAX serial wire protocol.

Every packet is a single line of JSON, newline-terminated, ending in
`,"crc":<uint16>}`. The CRC is a CRC-16/CCITT-FALSE checksum computed over
the EXACT BYTES actually transmitted for the JSON body (everything up to,
but not including, that trailing `,"crc":N}` suffix) — never over a
reconstructed/re-serialized version of the parsed object.

This matters because Python's json.dumps and the Arduino sketch's
ArduinoJson serializer can format values (especially floats/timestamps)
differently. Checksumming a "logically equivalent" re-serialization risks
spurious CRC mismatches that have nothing to do with real link corruption.
Byte-slicing the literal transmitted prefix instead makes the scheme
language-agnostic: both this file and arduino/kadrax_nano/comms.cpp
implement the identical crc16_ccitt_false() and the identical
slice-off-the-crc-suffix framing, so a packet's CRC only ever needs to
match the bytes that actually crossed the wire.

Frame on the wire:  <json-body-without-crc-minus-trailing-brace>,"crc":<uint16>}\n
"""
import json
import time

CRC_MARKER = ',"crc":'


def crc16_ccitt_false(data: bytes, poly: int = 0x1021, init: int = 0xFFFF) -> int:
    crc = init
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ poly) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def encode_packet(payload: dict) -> bytes:
    """Add timestamp (if missing) + CRC, return the newline-terminated wire frame."""
    body = dict(payload)
    body.setdefault("timestamp", time.time())
    base = json.dumps(body, separators=(",", ":"))
    assert base.endswith("}"), "encode_packet expects a JSON object"
    crc = crc16_ccitt_false(base.encode("utf-8"))
    line = base[:-1] + f'{CRC_MARKER}{crc}}}'
    return (line + "\n").encode("utf-8")


class PacketIntegrityError(Exception):
    pass


def decode_packet(line: bytes | str) -> dict:
    """Verify a wire frame's CRC against its literal transmitted bytes, then parse it."""
    if isinstance(line, bytes):
        line = line.decode("utf-8", errors="replace")
    line = line.strip()
    if not line:
        raise PacketIntegrityError("empty line")
    if not line.endswith("}"):
        raise PacketIntegrityError("malformed frame (does not end with '}')")

    marker_idx = line.rfind(CRC_MARKER)
    if marker_idx == -1:
        raise PacketIntegrityError("missing crc field")

    base = line[:marker_idx] + "}"
    crc_str = line[marker_idx + len(CRC_MARKER):-1]
    try:
        received_crc = int(crc_str)
    except ValueError:
        raise PacketIntegrityError(f"invalid crc value: {crc_str!r}")

    expected_crc = crc16_ccitt_false(base.encode("utf-8"))
    if expected_crc != received_crc:
        raise PacketIntegrityError(f"crc mismatch: expected {expected_crc}, got {received_crc}")

    return json.loads(base)
