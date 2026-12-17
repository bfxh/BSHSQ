#!/usr/bin/env python3
"""Minimal C0 impulse-event reference renderer for the yue / PHYS-AUDIO C1 bridge.

This is the BSHSQ-side C0 -> WAV entry point. It reuses `validate_c0.py` for the
normative manifest/checksum/event validation, then renders each accepted event
with the same Q31 reference-pulse scaling as yue's `yue-phys::render_impulses`:
`energy * 0.25` at `frame`, same-frame events accumulated in Q31, clipped to
PCM16. It is a deterministic reference bridge, not an acoustic propagation model.

Usage:
    python3 render_c0.py <manifest.json> <events.jsonl> <out.wav>
    python3 render_c0.py --self-test <golden-dir>

Exit codes:
    0 accepted and rendered (stdout `ok: ...`)
    1 rejected by the C0 contract (stderr `reject: ...`)
    2 usage or IO error
"""

from __future__ import annotations

import hashlib
import json
import math
import struct
import sys
from pathlib import Path

from validate_c0 import Reject, validate_bundle

Q31_ONE = 1 << 30
REFERENCE_PEAK = 0.25
DEFAULT_SAMPLE_RATE = 48_000
DEFAULT_FRAME_COUNT = 48_000


def _f32(value: float) -> float:
    return struct.unpack("<f", struct.pack("<f", value))[0]


def _q31_from_f32(value: float) -> int:
    scaled = math.floor(value * Q31_ONE + 0.5)
    return max(-Q31_ONE, min(Q31_ONE, scaled))


def _parse_events(events_text: str) -> list[tuple[int, float]]:
    """Read already-validated events into `(frame, energy)` pairs."""
    events: list[tuple[int, float]] = []
    for raw_line in events_text.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        obj = json.loads(line)
        events.append((int(obj["frame"]), float(obj["energy"])))
    return events


def render_pcm16(events: list[tuple[int, float]], frame_count: int) -> list[int]:
    """Render accepted C0 events to PCM16 samples (exact yue reference scaling)."""
    acc = [0] * frame_count
    for frame, energy in events:
        value = _f32(_f32(energy) * REFERENCE_PEAK)
        acc[frame] += _q31_from_f32(value)
    out: list[int] = []
    for total in acc:
        q = max(-Q31_ONE, min(Q31_ONE, total))
        out.append(max(-32_768, min(32_767, q >> 15)))
    return out


def wav_bytes(samples: list[int], sample_rate: int) -> bytes:
    """Build a canonical 44-byte-header mono PCM16 WAV."""
    data_len = len(samples) * 2
    out = bytearray(44 + data_len)
    out[0:4] = b"RIFF"
    struct.pack_into("<I", out, 4, 36 + data_len)
    out[8:12] = b"WAVE"
    out[12:16] = b"fmt "
    struct.pack_into("<IHHIIHH", out, 16, 16, 1, 1, sample_rate, sample_rate * 2, 2, 16)
    out[36:40] = b"data"
    struct.pack_into("<I", out, 40, data_len)
    for offset in range(0, len(samples), 4096):
        chunk = samples[offset : offset + 4096]
        struct.pack_into(f"<{len(chunk)}h", out, 44 + offset * 2, *chunk)
    return bytes(out)


def render_bundle(manifest_text: str, events_text: str) -> tuple[int, int, bytes]:
    """Validate a C0 bundle and render it. Returns `(event_count, sample_rate, wav)`."""
    count = validate_bundle(manifest_text, events_text)
    manifest = json.loads(manifest_text)
    sample_rate = int(manifest["sample_rate"])
    frame_count = int(manifest["frame_count"])
    events = _parse_events(events_text)
    return count, sample_rate, wav_bytes(render_pcm16(events, frame_count), sample_rate)


def _run_file(manifest_path: str, events_path: str, out_path: str) -> int:
    try:
        manifest_text = Path(manifest_path).read_text(encoding="utf-8")
        events_text = Path(events_path).read_text(encoding="utf-8")
    except OSError as exc:
        print(f"io-error: {exc}", file=sys.stderr)
        return 2
    try:
        count, sample_rate, wav = render_bundle(manifest_text, events_text)
    except Reject as exc:
        print(f"reject: {exc.code}", file=sys.stderr)
        return 1
    try:
        Path(out_path).write_bytes(wav)
    except OSError as exc:
        print(f"io-error: {exc}", file=sys.stderr)
        return 2
    frames = (len(wav) - 44) // 2
    print(f"ok: {count} events -> {out_path} ({frames} frames, {sample_rate} Hz)")
    return 0


def _self_test(golden_dir: str) -> int:
    root = Path(golden_dir)
    expectations = {
        "impulse_unit": (None, 0, 8192),
        "impulse_delayed": (None, 480, 8192),
        "impulse_double": (None, 0, 16384),
        "impulse_silent": (None, 0, 0),
        "impulse_bad_normal": ("normal-not-unit", None, None),
    }
    failed = 0
    for name, (reason, peak_index, peak_value) in expectations.items():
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
                "sample_rate": DEFAULT_SAMPLE_RATE,
                "channels": 1,
                "frame_count": DEFAULT_FRAME_COUNT,
                "source": "phys-audio",
                "checksum": checksum,
            },
            separators=(",", ":"),
        )
        try:
            count, _, wav = render_bundle(manifest_text, events_text)
            if reason is not None:
                print(f"self-test FAIL {name}: expected reject", file=sys.stderr)
                failed += 1
                continue
            sample = struct.unpack_from("<h", wav, 44 + int(peak_index) * 2)[0]
            if sample != peak_value:
                print(
                    f"self-test FAIL {name}: sample[{peak_index}]={sample}, want {peak_value}",
                    file=sys.stderr,
                )
                failed += 1
            else:
                print(f"self-test ok {name}: {count} events, peak at {peak_index} = {sample}")
        except Reject as exc:
            if reason is not None and exc.code.startswith(reason):
                print(f"self-test ok {name}: rejected ({exc.code})")
            else:
                print(f"self-test FAIL {name}: unexpected reject {exc.code}", file=sys.stderr)
                failed += 1
    if failed:
        print(f"self-test FAILED: {failed} case(s)", file=sys.stderr)
        return 1
    print("self-test passed")
    return 0


def main(argv: list[str]) -> int:
    if len(argv) == 2 and argv[0] == "--self-test":
        return _self_test(argv[1])
    if len(argv) == 3 and argv[0] != "--self-test":
        return _run_file(argv[0], argv[1], argv[2])
    print(
        "usage: render_c0.py <manifest.json> <events.jsonl> <out.wav>\n"
        "       render_c0.py --self-test <golden-dir>",
        file=sys.stderr,
    )
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))