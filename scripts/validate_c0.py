#!/usr/bin/env python3
"""Minimal validator for the yue / PHYS-AUDIO C0 impulse-event contract.

This script is deliberately dependency-free (Python 3.11+ standard library only)
so it can be dropped into any repository as a conformance check. It parses a
`manifest.json` plus a JSONL event stream, verifies the SHA-256 checksum over
the *raw* event bytes, and rejects anything the C0 contract rejects.

Usage:
    python3 validate_c0.py <manifest.json> <events.jsonl>
    python3 validate_c0.py --self-test <golden-dir>

Exit codes:
    0  accepted (prints `ok: <n> events`)
    1  rejected (prints `reject: <reason>` on stderr)
    2  usage / IO error

C0 is a *data* contract only: this script validates events and never renders
audio. See `yue-c0.md` for the field definitions and the normative rules.
"""

from __future__ import annotations

import hashlib
import json
import math
import sys
from pathlib import Path

NORMAL_UNIT_TOLERANCE = 1e-6
MAX_SAMPLE_RATE = 192_000
MAX_RENDER_FRAMES = 10_000_000

MANIFEST_KNOWN = {
    "v",
    "sample_rate",
    "channels",
    "frame_count",
    "source",
    "checksum",
    "delay_samples",
}
EVENT_KNOWN = {"v", "frame", "position", "normal", "energy", "material"}


class Reject(Exception):
    """A contract violation with a stable, machine-readable reason code."""

    def __init__(self, code: str) -> None:
        super().__init__(code)
        self.code = code


def _reject_constant(token: str) -> None:
    # JSON does not allow NaN/Infinity tokens; the contract requires finite values.
    raise Reject(f"malformed-json:{token}")


def _object_pairs(pairs, known: set[str]) -> dict:
    out: dict = {}
    seen: set[str] = set()
    for key, value in pairs:
        if key in known:
            if key in seen:
                raise Reject(f"duplicate-field:{key}")
            seen.add(key)
        out[key] = value
    return out


def _parse_object(text: str, known: set[str]) -> dict:
    try:
        value = json.loads(
            text,
            object_pairs_hook=lambda pairs: _object_pairs(pairs, known),
            parse_constant=_reject_constant,
        )
    except Reject:
        raise
    except Exception as exc:  # noqa: BLE001 - any parser failure is malformed JSON
        raise Reject("malformed-json") from exc
    if not isinstance(value, dict):
        raise Reject("malformed-json")
    return value


def _is_int(value: object) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _is_finite_number(value: object) -> bool:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(float(value))
    )


def _require(obj: dict, key: str) -> object:
    if key not in obj:
        raise Reject(f"missing-field:{key}")
    return obj[key]


def validate_manifest_text(text: str) -> dict:
    """Parse and validate a C0 manifest. Returns a normalized dict."""
    obj = _parse_object(text, MANIFEST_KNOWN)
    version = _require(obj, "v")
    if not _is_int(version) or not 0 <= version <= 0xFFFFFFFF:
        raise Reject("invalid-number:v")
    if version != 1:
        raise Reject(f"unsupported-version:{version}")

    sample_rate = _require(obj, "sample_rate")
    if not _is_int(sample_rate):
        raise Reject("invalid-number:sample_rate")
    if not 1 <= sample_rate <= MAX_SAMPLE_RATE:
        raise Reject("invalid-config:sample_rate")

    channels = _require(obj, "channels")
    if not _is_int(channels):
        raise Reject("invalid-number:channels")
    if channels != 1:
        raise Reject("invalid-config:channels")

    frame_count = _require(obj, "frame_count")
    if not _is_int(frame_count) or frame_count < 0:
        raise Reject("invalid-number:frame_count")
    if frame_count > MAX_RENDER_FRAMES:
        raise Reject("invalid-config:frame_count")

    source = _require(obj, "source")
    if not isinstance(source, str):
        raise Reject("wrong-field-type:source")

    checksum_text = _require(obj, "checksum")
    if not isinstance(checksum_text, str):
        raise Reject("wrong-field-type:checksum")
    if len(checksum_text) != 64 or any(c not in "0123456789abcdefABCDEF" for c in checksum_text):
        raise Reject("bad-checksum-field")

    delay_samples = obj.get("delay_samples", 0)
    if not _is_int(delay_samples) or delay_samples < 0:
        raise Reject("invalid-number:delay_samples")

    return {
        "version": version,
        "sample_rate": sample_rate,
        "channels": channels,
        "frame_count": frame_count,
        "source": source,
        "checksum": bytes.fromhex(checksum_text),
        "delay_samples": delay_samples,
    }


def _vec3(value: object, name: str) -> tuple[float, float, float]:
    if not isinstance(value, list):
        raise Reject(f"wrong-field-type:{name}")
    if len(value) != 3:
        raise Reject(f"invalid-number:{name}")
    if not all(_is_finite_number(item) for item in value):
        raise Reject(f"non-finite:{name}")
    return (float(value[0]), float(value[1]), float(value[2]))


def validate_events_text(text: str, frame_count: int) -> int:
    """Parse and validate a C0 JSONL event stream. Returns accepted event count."""
    previous_frame: int | None = None
    count = 0
    for line_no, raw_line in enumerate(text.splitlines(), start=1):
        line = raw_line.strip()
        if not line:
            continue
        obj = _parse_object(line, EVENT_KNOWN)
        version = _require(obj, "v")
        if not _is_int(version) or not 0 <= version <= 0xFFFFFFFF:
            raise Reject(f"invalid-number:v (line {line_no})")
        if version != 1:
            raise Reject(f"unsupported-version:{version} (line {line_no})")

        frame = _require(obj, "frame")
        if not _is_int(frame) or frame < 0:
            raise Reject(f"invalid-number:frame (line {line_no})")
        if frame >= frame_count:
            raise Reject(f"frame-out-of-range:{frame} (line {line_no})")

        position = _vec3(_require(obj, "position"), "position")
        normal = _vec3(_require(obj, "normal"), "normal")
        del position  # position is only validated for type/finiteness in C0

        energy = _require(obj, "energy")
        if not _is_finite_number(energy):
            raise Reject(f"non-finite:energy (line {line_no})")
        energy_value = float(energy)
        if not 0.0 <= energy_value <= 1.0:
            raise Reject(f"energy-out-of-range:{energy_value} (line {line_no})")

        length = math.sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2])
        if abs(length - 1.0) > NORMAL_UNIT_TOLERANCE:
            raise Reject(f"normal-not-unit:{length} (line {line_no})")

        material = _require(obj, "material")
        if not isinstance(material, str):
            raise Reject(f"wrong-field-type:material (line {line_no})")

        if previous_frame is not None and frame < previous_frame:
            raise Reject(f"not-sorted:{previous_frame}->{frame} (line {line_no})")
        previous_frame = frame
        count += 1
    return count


def validate_bundle(manifest_text: str, events_text: str) -> int:
    """Validate manifest, raw-byte SHA-256 checksum, then events. Returns count."""
    manifest = validate_manifest_text(manifest_text)
    actual = hashlib.sha256(events_text.encode("utf-8")).digest()
    if actual != manifest["checksum"]:
        raise Reject("checksum-mismatch")
    return validate_events_text(events_text, manifest["frame_count"])


def _run_file(manifest_path: str, events_path: str) -> int:
    try:
        manifest_text = Path(manifest_path).read_text(encoding="utf-8")
        events_text = Path(events_path).read_text(encoding="utf-8")
    except OSError as exc:
        print(f"io-error: {exc}", file=sys.stderr)
        return 2
    try:
        count = validate_bundle(manifest_text, events_text)
    except Reject as exc:
        print(f"reject: {exc.code}", file=sys.stderr)
        return 1
    print(f"ok: {count} events")
    return 0


def _run_self_test(golden_dir: str) -> int:
    root = Path(golden_dir)
    expectations = {
        "impulse_unit": None,
        "impulse_delayed": None,
        "impulse_double": None,
        "impulse_silent": None,
        "impulse_bad_normal": "normal-not-unit",
    }
    failed = 0
    for name, expected_reason in expectations.items():
        path = root / f"{name}.jsonl"
        try:
            events_text = path.read_text(encoding="utf-8")
        except OSError as exc:
            print(f"self-test io-error {name}: {exc}", file=sys.stderr)
            failed += 1
            continue
        checksum = hashlib.sha256(events_text.encode("utf-8")).hexdigest()
        manifest_text = json.dumps(
            {
                "v": 1,
                "sample_rate": 48000,
                "channels": 1,
                "frame_count": 48000,
                "source": "phys-audio",
                "checksum": checksum,
            },
            separators=(",", ":"),
        )
        try:
            count = validate_bundle(manifest_text, events_text)
            if expected_reason is None:
                print(f"self-test ok {name}: {count} events")
            else:
                print(
                    f"self-test FAIL {name}: expected reject {expected_reason}, got ok",
                    file=sys.stderr,
                )
                failed += 1
        except Reject as exc:
            if expected_reason is not None and exc.code.startswith(expected_reason):
                print(f"self-test ok {name}: rejected ({exc.code})")
            else:
                print(
                    f"self-test FAIL {name}: expected {expected_reason!r}, got reject {exc.code}",
                    file=sys.stderr,
                )
                failed += 1
    if failed:
        print(f"self-test FAILED: {failed} case(s)", file=sys.stderr)
        return 1
    print("self-test passed")
    return 0


def main(argv: list[str]) -> int:
    if len(argv) == 2 and argv[0] == "--self-test":
        return _run_self_test(argv[1])
    if len(argv) == 2 and argv[0] != "--self-test":
        return _run_file(argv[0], argv[1])
    print(
        "usage: validate_c0.py <manifest.json> <events.jsonl>\n"
        "       validate_c0.py --self-test <golden-dir>",
        file=sys.stderr,
    )
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
