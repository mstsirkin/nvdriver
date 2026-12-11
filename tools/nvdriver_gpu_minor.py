#!/usr/bin/env python3
"""Print the nvdriver RMAPI minor of a PCI function using its control node."""

import fcntl
import os
import re
from pathlib import Path
import struct
import sys


def only_bound_function(bdf: str, slot: str) -> bool:
    driver = Path("/sys/bus/pci/drivers/nvidia_rs")
    return [device.name for device in driver.glob(f"{slot}.[0-7]") if device.is_dir()] == [bdf]


def main(bdf: str) -> int:
    if not re.fullmatch(r"[0-9a-f]{4}:[0-9a-f]{2}:[0-9a-f]{2}\.[0-7]", bdf):
        return 1
    slot = bdf.rsplit(".", 1)[0]
    if not only_bound_function(bdf, slot):
        return 1
    card_size = 72
    cards = bytearray(32 * card_size)
    # NV_ESC_CARD_INFO, _IOWR('F', 0xc8, cards), on the nvdriver control node.
    request = (3 << 30) | (len(cards) << 16) | (ord("F") << 8) | 0xC8
    dev = Path("/sys/class/misc/nvidia-rs-rmapi-ctl/dev")
    try:
        expected = dev.read_text().strip()
        with open("/dev/nvidia-rs-rmapi-ctl", "r+b", buffering=0) as control:
            actual = os.fstat(control.fileno()).st_rdev
            if expected != f"{os.major(actual)}:{os.minor(actual)}":
                return 1
            fcntl.ioctl(control, request, cards, True)
    except OSError:
        return 1
    matches = []
    for offset in range(0, len(cards), card_size):
        if cards[offset] != 1:
            continue
        domain, bus, device = struct.unpack_from("<IBB", cards, offset + 4)
        # CARD_INFO zeroes the function. The binding in sysfs supplies it.
        if f"{domain:04x}:{bus:02x}:{device:02x}" == slot:
            minor, = struct.unpack_from("<I", cards, offset + 56)
            matches.append(minor)
    if len(matches) != 1 or matches[0] >= 32 or not only_bound_function(bdf, slot):
        return 1
    print(matches[0])
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1].lower()))
