"""Raspberry Pi 5 (RP1) pin registers: show GPIO 12 and 18-21; with 'on', drive GPIO 20 high.

Only the output override bits are changed, so the pin's I2S function stays as the kernel set
it. A reboot undoes it.
"""
import mmap
import os
import struct
import sys

PADS = 0x20000
fd = os.open("/dev/gpiomem0", os.O_RDWR | os.O_SYNC)
m = mmap.mmap(fd, 0x30000)


def read(offset):
    return struct.unpack_from("<I", m, offset)[0]


def show(pin):
    status, ctrl, pad = read(pin * 8), read(pin * 8 + 4), read(PADS + 4 + pin * 4)
    print(f"GPIO{pin}: funcsel {ctrl & 31}, outover {ctrl >> 12 & 3}, oeover {ctrl >> 14 & 3}, "
          f"level {status >> 17 & 1}, pad output-disabled {pad >> 7 & 1}")


if "on" in sys.argv:
    ctrl = read(20 * 8 + 4)
    struct.pack_into("<I", m, 20 * 8 + 4, ctrl & ~(0xF << 12) | (3 << 12) | (3 << 14))
for pin in (12, 18, 19, 20, 21):
    show(pin)
