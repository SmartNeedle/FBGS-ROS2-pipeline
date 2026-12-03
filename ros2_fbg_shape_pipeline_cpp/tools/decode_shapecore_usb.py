#!/usr/bin/env python3
"""Decode offline ShapeCore USB spectra and optionally compare paired TCP captures."""

import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import struct
import sys

import numpy as np


PIXELS = 512
RECORD_BYTES = (PIXELS + 1) * 2
GROUP_RECORDS = 5
LAYOUT_VERSION = 1


def pcapng(path):
    """Yield link type, capture time, captured packet and original length."""
    with path.open("rb") as file:
        interfaces = []
        while header := file.read(8):
            if len(header) != 8:
                raise ValueError("Truncated pcapng block header")
            kind, size = struct.unpack("<II", header)
            if size < 12 or size % 4:
                raise ValueError("Invalid pcapng block size")
            body = file.read(size - 8)
            if len(body) != size - 8 or struct.unpack_from("<I", body, size - 12)[0] != size:
                raise ValueError("Truncated or inconsistent pcapng block")
            if kind == 0x0A0D0D0A:
                if body[:4] != b"\x4d\x3c\x2b\x1a":
                    raise ValueError("Only little-endian pcapng sections are supported")
                interfaces = []
            elif kind == 1:
                link, = struct.unpack_from("<H", body)
                unit = 1e-6
                offset = 8
                while offset + 4 <= len(body) - 4:
                    tag, length = struct.unpack_from("<HH", body, offset)
                    if not tag:
                        break
                    if tag == 9 and length == 1:
                        value = body[offset + 4]
                        unit = (2 if value & 128 else 10) ** -(value & 127)
                    offset += 4 + (length + 3) // 4 * 4
                interfaces.append((link, unit))
            elif kind == 6:
                iface, hi, lo, captured, original = struct.unpack_from("<5I", body)
                if 20 + captured > len(body) - 4:
                    raise ValueError("Truncated pcapng packet")
                link, unit = interfaces[iface]
                yield link, ((hi << 32) + lo) * unit, body[20:20 + captured], original


def usb_payloads(path, endpoint, interval):
    # Choose one device address, never splice captures across re-enumeration.
    devices = defaultdict(list)
    for link, time, packet, original in pcapng(path):
        if link != 249 or len(packet) < 27:
            continue
        header, = struct.unpack_from("<H", packet)
        bus, device, ep, transfer, length = struct.unpack_from("<HHBBI", packet, 17)
        if ep != endpoint or transfer != 3 or length == 0:
            continue
        if interval is not None and not interval[0] <= time <= interval[1]:
            continue
        if not 27 <= header or header + length > len(packet) or len(packet) < original:
            raise ValueError("Truncated USB bulk transfer, capture with full packet lengths")
        status, = struct.unpack_from("<I", packet, 10)
        if status == 0:
            devices[bus, device].append((time, packet[header:header + length]))
    if not devices:
        raise ValueError(f"No USBPcap bulk input payloads on endpoint {endpoint:#04x}")
    device = max(devices, key=lambda key: sum(len(p) for _, p in devices[key]))
    packets = devices[device]
    if interval is None:
        # Ignore shorter initialization reads and select the largest steady burst.
        steady_size = Counter(len(p) for _, p in packets).most_common(1)[0][0]
        longest = []
        current = []
        for chunk in packets:
            if len(chunk[1]) != steady_size or (current and chunk[0] - current[-1][0] > 0.25):
                if len(current) > len(longest):
                    longest = current
                current = []
            if len(chunk[1]) == steady_size:
                current.append(chunk)
        packets = max(longest, current, key=len)
    return device, packets


def decode_records(raw):
    """Align with the rolling high nibble and require continuity in the full span."""
    if len(raw) < 16 * RECORD_BYTES:
        raise ValueError("Need at least 16 USB records to establish framing")
    # Require 16 or more consecutive header checks; allow leading partial records.
    usable = min(len(raw) // RECORD_BYTES, 64)
    offsets = []
    for phase in range(RECORD_BYTES):
        nibble = np.frombuffer(raw, dtype=np.uint8)[phase:phase + usable * RECORD_BYTES:RECORD_BYTES] >> 4
        if np.all((np.diff(nibble) & 15) == 1):
            offsets.append(phase)
    if len(offsets) != 1:
        raise ValueError(f"Could not establish a unique USB record alignment ({len(offsets)} candidates)")
    start = offsets[0]
    count = (len(raw) - start) // RECORD_BYTES
    if count < 16:
        raise ValueError("Need at least 16 complete USB records after alignment")
    words = np.frombuffer(raw, dtype=">u2", count=count * (PIXELS + 1), offset=start)
    records = words.reshape(-1, PIXELS + 1).astype(np.uint16)
    if np.any((np.diff(records[:, 0] >> 12) & 15) != 1):
        raise ValueError("USB counter discontinuity: select one uninterrupted acquisition")
    return start, records[:, 0], records[:, 1:]


def fields(data, offset, end):
    while offset < end:
        if end - offset < 6:
            raise ValueError("Truncated ShapeCore field")
        length, code = struct.unpack_from("<IH", data, offset)
        next_offset = offset + 4 + length
        if length < 2 or next_offset > end:
            raise ValueError("Invalid ShapeCore field length")
        yield code, data[offset + 6:next_offset]
        offset = next_offset


def tcp_spectra(raw):
    """Decode frame lengths, sample counters, optical status and power arrays."""
    ends, counters, flags, powers = [], [], [], []
    offset = 0
    while len(raw) - offset >= 4:
        length, = struct.unpack_from("<I", raw, offset)
        end = offset + 4 + length
        if end > len(raw):
            break  # The recording client may close mid-frame.
        if length < 1:
            raise ValueError("Invalid ShapeCore TCP frame length")
        spectrum = dict(fields(raw, offset + 5, end))
        if 7 not in spectrum:
            raise ValueError("ShapeCore TCP frame is missing spectra (field 7)")
        part = spectrum[7]
        core = {}
        pos = 0
        while pos < len(part):
            block_size, slot = struct.unpack_from("<IB", part, pos)
            stop = pos + 4 + block_size
            if stop > len(part) or block_size < 1 or slot in core:
                raise ValueError("Invalid or duplicate ShapeCore core block")
            data = dict(fields(part, pos + 5, stop))
            number = struct.unpack("<Q", data[1])[0]
            flag = struct.unpack("<H", data[2])[0]
            count, = struct.unpack_from("<I", data[4])
            value = np.frombuffer(data[4], dtype="<u2", offset=4)
            if count != PIXELS or len(value) != PIXELS:
                raise ValueError("Expected 512 spectrum-power samples per core")
            core[slot] = number, flag, value
            pos = stop
        if sorted(core) != list(range(4)):
            raise ValueError("Expected exactly four configured optical cores")
        ends.append(end)
        counters.append([core[k][0] for k in range(4)])
        flags.append([core[k][1] for k in range(4)])
        powers.append([core[k][2] for k in range(4)])
        offset = end
    if len(ends) < 8:
        raise ValueError("Not enough complete ShapeCore TCP frames")
    counters = np.asarray(counters, dtype=np.int64)
    if np.any(np.diff(counters, axis=1) != 1) or np.any(np.diff(counters[:, 0]) != GROUP_RECORDS):
        raise ValueError("Capture does not have the expected consecutive four cores in five-record groups")
    return ends, counters, np.asarray(flags), np.asarray(powers)


def ethernet_frame_times(path, raw, ends, port):
    flows = defaultdict(list)
    for link, time, packet, _ in pcapng(path):
        if link != 1 or len(packet) < 54 or packet[12:14] != b"\x08\x00" or packet[23] != 6:
            continue
        tcp = 14 + (packet[14] & 15) * 4
        source, destination, seq = struct.unpack_from(">HHI", packet, tcp)
        if source != port:
            continue
        total, = struct.unpack_from(">H", packet, 16)
        # A zero IP length is present in the Windows sender-side offload captures.
        data = packet[tcp + (packet[tcp + 12] >> 4) * 4:14 + total if total else len(packet)]
        if data:
            flows[packet[26:34], destination].append((seq, time, data))
    for flow in flows.values():
        origin = flow[0][0]
        stream = bytearray()
        times = []
        in_order = True
        for seq, time, data in flow:
            offset = (seq - origin) & 0xffffffff
            if offset > len(stream):
                in_order = False
                break
            if offset + len(data) > len(stream):
                stream.extend(data[len(stream) - offset:])
                while len(times) < len(ends) and ends[len(times)] <= len(stream):
                    times.append(time)
            if len(stream) >= len(raw):
                break
        if in_order and len(times) == len(ends) and stream[:len(raw)] == raw:
            return np.asarray(times)
    raise ValueError("No in-order Ethernet flow matches the supplied TCP payload byte for byte")


def normalized(values):
    rows = values.astype(float)
    rows -= rows.mean(axis=-1, keepdims=True)
    norms = np.linalg.norm(rows, axis=-1, keepdims=True)
    return rows / np.maximum(norms, 1)


def compare_spectra(counts, status, tcp, times, metadata, spectra, usb_times):
    """Infer a single counter-to-record offset, then check all paired spectra."""
    # Use only a few early frames to align, leaving the rest for validation.
    anchors = np.linspace(0, min(len(tcp) // 4, 100), num=8, dtype=int)
    votes = defaultdict(list)
    for anchor in anchors:
        where = np.flatnonzero((usb_times >= times[anchor] - 0.15) &
                               (usb_times <= times[anchor] + 0.05))
        where = where[where <= len(spectra) - 4]
        where = where[((metadata[where] >> 12) - counts[anchor, 0]) % 16 == 2]
        if len(where):
            indexes = where[:, None] + np.arange(4)
            matches = (normalized(spectra[indexes]) * normalized(tcp[anchor])).sum(axis=-1)
            for ix, score in zip(where, matches.mean(axis=-1)):
                votes[int(ix - counts[anchor, 0])].append(float(score))
    if not votes:
        raise ValueError("No matching USB timing/counter anchors")
    shift, quality = max(votes.items(), key=lambda item: (len(item[1]), np.mean(item[1])))
    if len(quality) < 3 or min(quality) < 0.99:
        raise ValueError("Unable to verify a consistent TCP-to-USB alignment")
    indexes = counts + shift
    if indexes.min() < 0 or indexes.max() >= len(spectra):
        raise ValueError("USB capture does not cover the full TCP stream")
    if not np.all(((metadata[indexes] >> 12) - counts) % 16 == 2):
        raise ValueError("USB header nibble does not match the TCP sample counter")
    paired = spectra[indexes]
    correlation = (normalized(paired) * normalized(tcp)).sum(axis=-1)
    clean = np.all(status == 0, axis=1)
    split = len(tcp) // 2
    if not np.any(clean[:split]):
        raise ValueError("No clean spectra are available for the training half")
    delta = tcp.astype(np.int32) - paired.astype(np.int32)
    correction = np.median(delta[:split][clean[:split]], axis=0)
    report = {
        "frames": len(tcp),
        "spectra_pairs": int(correlation.size),
        "minimum_correlation": float(correlation.min()),
        "spectra_below_0_99": int(np.count_nonzero(correlation < 0.99)),
        "usb_record_index_minus_tcp_sample_number": shift,
        "alignment_anchor_frames": len(quality),
        "tcp_frame_span_seconds": float(times[-1] - times[0]),
        "optical_error_frames_per_core": np.count_nonzero(status, axis=0).tolist(),
        "raw_mean_absolute_error_per_core": np.mean(np.abs(delta), axis=(0, 2)).tolist(),
        "held_out_corrected_mean_absolute_error_per_core":
            np.mean(np.abs(delta[split:] - correction), axis=(0, 2)).tolist(),
    }
    if report["spectra_below_0_99"]:
        raise ValueError("One or more paired spectra failed the 0.99 correlation check")
    return indexes, report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("usb", type=Path, help="Windows USBPcap .pcapng")
    parser.add_argument("--tcp", type=Path, help="Paired .bin payload from nc")
    parser.add_argument("--ethernet", type=Path, help="Paired Windows Ethernet .pcapng")
    parser.add_argument("--port", type=int, default=50012)
    parser.add_argument("--endpoint", type=lambda value: int(value, 0), default=0x82)
    parser.add_argument("--output", type=Path, help="Optional NumPy .npz output")
    args = parser.parse_args()
    if bool(args.tcp) != bool(args.ethernet):
        parser.error("--tcp and --ethernet must be supplied together")
    if args.output and args.output.suffix.lower() != ".npz":
        parser.error("--output must end in .npz")
    interval = None
    if args.tcp:
        raw_tcp = args.tcp.read_bytes()
        ends, counts, status, tcp = tcp_spectra(raw_tcp)
        times = ethernet_frame_times(args.ethernet, raw_tcp, ends, args.port)
        interval = times[0] - 2, times[-1] + 2
    device, chunks = usb_payloads(args.usb, args.endpoint, interval)
    raw = b"".join(p for _, p in chunks)
    phase, metadata, spectra = decode_records(raw)
    boundaries = np.cumsum([len(p) for _, p in chunks])
    end_offsets = phase + RECORD_BYTES * np.arange(1, len(spectra) + 1)
    capture_times = np.asarray([t for t, _ in chunks])[np.searchsorted(boundaries, end_offsets)]
    arrays = {
        "layout_version": LAYOUT_VERSION,
        "metadata": metadata,
        "intensity": spectra,
        "usb_transfer_completion_time": capture_times,
    }
    report = {
        "usb_bus_and_device_address": list(device),
        "endpoint": hex(args.endpoint),
        "usb_bytes_reassembled": len(raw),
        "usb_records": len(spectra),
        "discarded_leading_bytes": phase,
        "discarded_trailing_bytes": len(raw) - int(end_offsets[-1]),
    }
    if args.tcp:
        indexes, checks = compare_spectra(counts, status, tcp, times, metadata, spectra, capture_times)
        report.update(checks)
        report["incomplete_tcp_tail_bytes"] = len(raw_tcp) - ends[-1]
        slot = (np.arange(len(spectra)) - indexes[0, 0]) % GROUP_RECORDS
        arrays.update(tcp_sample_counter=counts, optical_status=status,
                      paired_usb_record_index=indexes, tcp_intensity=tcp,
                      tcp_frame_completion_time=times, group_slot=slot.astype(np.uint8))
    if args.output:
        with args.output.open("xb") as file:
            np.savez_compressed(file, **arrays)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, struct.error) as error:
        sys.exit(f"Capture decode failed: {error}")
