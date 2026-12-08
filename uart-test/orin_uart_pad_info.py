#!/usr/bin/env python3
"""Read-only Orin Nano UART1 pad diagnostics. Requires sudo; never writes registers.

NVIDIA reference for these two addresses:
https://forums.developer.nvidia.com/t/orin-nano-uart1-ttyths0-functionality-not-working/252816/5
"""
import mmap
import os
from pathlib import Path
import struct
import subprocess
import sys


def main():
    model = Path('/proc/device-tree/model').read_bytes().rstrip(b'\0').decode()
    print('MODEL:', model, flush=True)
    if 'Orin Nano' not in model:
        print('This tool is restricted to the Orin Nano board used in this test.')
        return 2
    if os.geteuid() != 0:
        print('請執行 sudo python3 orin_uart_pad_info.py；僅讀取，不修改設定。')
        return 2
    # Only map the page containing the documented TX/RX pad registers.
    try:
        descriptor = os.open('/dev/mem', os.O_RDONLY | os.O_SYNC)
        try:
            page = 0x024300A0 & ~(mmap.PAGESIZE - 1)
            with mmap.mmap(descriptor, mmap.PAGESIZE, flags=mmap.MAP_SHARED,
                           prot=mmap.PROT_READ, offset=page) as registers:
                for label, address in [('UART1_TX / Pin 8', 0x024300A8),
                                       ('UART1_RX / Pin 10', 0x024300A0)]:
                    value = struct.unpack_from('<I', registers, address - page)[0]
                    print('{} address=0x{:08X} value=0x{:08X}'.format(label, address, value), flush=True)
        finally:
            os.close(descriptor)
    except OSError as error:
        print('Register read failed:', error, flush=True)
        return 2
    print('UART-related kernel messages (last 30 matching lines):', flush=True)
    result = subprocess.run(['dmesg', '--color=never'], capture_output=True, text=True)
    if result.returncode:
        print(result.stderr.strip())
    else:
        lines = [line for line in result.stdout.splitlines()
                 if any(word in line.lower() for word in ['3100000', 'ttyths1', 'serial-tegra'])]
        print('\n'.join(lines[-30:]) or '(none)')
    print('Read only; no UART, GPIO, pinmux, or boot settings changed.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
