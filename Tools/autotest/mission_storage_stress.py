#!/usr/bin/env python3
"""Seeded editing and interrupted write tests for Plane SITL mission storage."""
# AP_FLAKE8_CLEAN

import argparse
import functools
import random
import tempfile

from pathlib import Path

from mission_storage_compat import boot as start_sitl
from mission_storage_compat import receive
from pymavlink import mavutil

boot = functools.partial(start_sitl, instance=72)
M = mavutil.mavlink
WP = M.MAV_CMD_NAV_WAYPOINT
TURNS = M.MAV_CMD_NAV_LOITER_TURNS
TIME = M.MAV_CMD_NAV_LOITER_TIME
HOME = (WP, 0, 0)
EXAMPLES = [
    (WP, 0, 0), (TURNS, 0.5, 150), (TURNS, 1.75, -375.5),
    (TURNS, 0, 255.5), (TIME, 0, -1), (TIME, 1, 1),
    (TIME, 3.75, -173.5), (TIME, 0.125, 0), (TIME, 255, 256.25),
]


def transfer(link, items, start=None, stop_before=None):
    if start is None:
        link.mav.mission_count_send(1, 1, len(items))
        start = 0
    else:
        link.mav.mission_write_partial_list_send(1, 1, start, start + len(items) - 1)
    while True:
        msg = receive(link, ["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"])
        if msg.get_type() == "MISSION_ACK":
            if msg.type != M.MAV_MISSION_ACCEPTED or stop_before is not None:
                raise RuntimeError(msg)
            return
        if msg.seq == stop_before:
            return
        cmd, p1, p3 = items[msg.seq - start]
        link.mav.mission_item_int_send(1, 1, msg.seq, 3, cmd, 0, 1, p1, 0, p3, 0,
                                       -353629380 + msg.seq, 1491650850, 100)


def download(link):
    link.mav.mission_request_list_send(1, 1)
    count = receive(link, "MISSION_COUNT").count
    items = [HOME] if count else []
    for seq in range(1, count):
        link.mav.mission_request_int_send(1, 1, seq)
        item = receive(link, "MISSION_ITEM_INT")
        if item.seq != seq or item.x != -353629380 + seq or item.y != 1491650850 or item.z != 100:
            raise RuntimeError(item)
        items.append((item.command, item.param1, item.param3))
    link.mav.mission_ack_send(1, 1, 0)
    return items


def verify(link, expected):
    actual = download(link)
    if actual != expected:
        raise RuntimeError("Expected %s, got %s" % (expected, actual))


def edit(binary, directory, seed, steps):
    rng = random.Random(seed)
    model = [HOME] + EXAMPLES
    with boot(binary, directory) as link:
        transfer(link, model)
        verify(link, model)
        for step in range(steps):
            action = rng.randrange(5)
            if action == 0 or len(model) < 3:
                model = [HOME] + rng.choices(EXAMPLES, k=rng.randint(2, 16))
                transfer(link, model)
            elif action == 1:
                model = model[:rng.randrange(1, len(model))]
                transfer(link, model)
            elif action == 2:
                model.append(rng.choice(EXAMPLES))
                transfer(link, model)
            else:
                pos = rng.randrange(1, len(model))
                model[pos] = rng.choice(EXAMPLES)
                transfer(link, [model[pos]], start=pos)
            try:
                verify(link, model)
            except RuntimeError as error:
                raise RuntimeError("seed=%u step=%u: %s" % (seed, step, error)) from error
    with boot(binary, directory) as link:
        verify(link, model)
        transfer(link, [HOME] + EXAMPLES)
    with boot(binary, directory) as link:
        verify(link, [HOME] + EXAMPLES)
    print("Passed %u edits and reboot checks, seed=%u" % (steps, seed), flush=True)


def interruption(binary, directory):
    original = [HOME, (TIME, 8.75, -210.5), (TURNS, 2.5, 375.5)]
    replacement = [HOME, (TIME, 4.25, 110.5), (TURNS, 3.75, -475.5)]
    with boot(binary, directory) as link:
        transfer(link, original)
    with boot(binary, directory, cut_power=True) as link:
        verify(link, original)
        transfer(link, replacement, stop_before=2)
    with boot(binary, directory) as link:
        after = download(link)
        # There is no transaction for an entire upload yet. Report a mixed
        # result explicitly. A torn extension must never change a different item.
        mixed = replacement[:2] + original[2:]
        allowed = [original, replacement, mixed]
        for items in list(allowed):
            allowed.append([HOME, (TIME, int(items[1][1]), 1 if items[1][2] > 0 else -1),
                            (TURNS, int(items[2][1]), int(items[2][2] / 10) * 10)])
        if after not in allowed:
            raise RuntimeError("Unexpected state after interruption: %s" % after)
        print("Interrupted upload recovered %s" % after, flush=True)


def torn_writes(binary, directory, sd_kb):
    # Reconstruct durable prefixes of a replacement at the actual record,
    # extension and footer boundaries. Simulate loss of the remaining bytes.
    path = Path(directory) / ("mission.stg" if sd_kb else "eeprom.bin")
    before = [HOME, (TIME, 8.75, -210.5), (TURNS, 2.5, 375.5)]
    after = [HOME, (TIME, 260.25, -110.5), before[2]]
    with boot(binary, directory) as link:
        transfer(link, before)
    old = path.read_bytes()
    # StorageAccess caps a 64 KiB file at UINT16_MAX bytes.
    base, end = (0, len(old)) if sd_kb else (1280, 10028 + 5204)
    with boot(binary, directory) as link:
        transfer(link, after[1:2], start=1)
    new = path.read_bytes()
    start = base + 4 + 15
    if old[end-18:end-14] != b"LTR1" or old[start] != TIME or old[start+1] != 8 or new[start+1] != 4:
        raise RuntimeError("Unexpected SITL storage layout")
    image = bytearray(old)
    # A cut between the two seconds bytes (8 -> 260) leaves 4. CRC
    # rejection must remove the precision overlay, but it cannot repair
    # a torn base record. This characterises the existing limitation.
    torn = [HOME, (TIME, 4, -1), (TURNS, 2, 370)]
    legacy = [HOME, (TIME, 260, -1), (TURNS, 2, 370)]
    for offset, size, expected in [(start, 2, torn), (start, 15, legacy),
                                   (end-28, 7, legacy), (end-28, 10, legacy),
                                   (end-18, 15, legacy), (end-18, 18, after)]:
        image[offset:offset+size] = new[offset:offset+size]
        path.write_bytes(image)
        with boot(binary, directory) as link:
            verify(link, expected)
    print("Passed 5 interrupted writes and 1 complete write", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--seed", type=int, default=35700)
    parser.add_argument("--steps", type=int, default=100)
    parser.add_argument("--storage", type=int, nargs="+", default=[0, 64, 80])
    args = parser.parse_args()
    binary = args.binary.resolve()
    for sd_kb in args.storage:
        print("Testing BRD_SD_MISSION=%u" % sd_kb, flush=True)
        with tempfile.TemporaryDirectory() as directory:
            if sd_kb:
                with boot(binary, directory) as link:
                    link.mav.param_set_send(1, 1, b"BRD_SD_MISSION", sd_kb, M.MAV_PARAM_TYPE_REAL32)
                    ack = receive(link, "PARAM_VALUE")
                    if ack.param_id != "BRD_SD_MISSION" or ack.param_value != sd_kb:
                        raise RuntimeError(ack)
            edit(binary, directory, args.seed, args.steps)
            interruption(binary, directory)
            torn_writes(binary, directory, sd_kb)


if __name__ == "__main__":
    main()
