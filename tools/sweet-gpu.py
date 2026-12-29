#!/usr/bin/env python3
"""Commands for the GPU driver, and its firmware onto the phone.

    python tools/sweet-gpu.py --cmd "gpu status"
    python tools/sweet-gpu.py [FWDIR]           # sends the microcode and the zap shader and has the phone keep them

FWDIR holds a530_pm4.fw, a530_pfp.fw, a512_zap.mdt and a512_zap.b02 from the phone's own vendor partition (keep them
out of git). With sweetgpu=2 the kernel starts the GPU from the kept files at the next start. UDP port 5142, as
tools/sweet-adsp.py.
"""
import os, socket, struct, sys

PHONE = ('192.168.7.2', 5142)
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


def cmd(text, timeout=30):
    s.settimeout(timeout)
    s.sendto(b'SCMD' + text.encode(), PHONE)
    while True:
        d, _ = s.recvfrom(2048)
        if d[:4] == b'SCMA':
            r = d[4:].decode(errors='replace')
            print('%s: %s' % (text, r))
            return r


def put(region, data):
    data += b'\0' * (-len(data) & 7)
    for o in range(0, len(data), 1024):
        chunk = data[o:o + 1024]
        pkt = b'SFW1' + struct.pack('<3I', region, o, len(chunk)) + chunk
        for attempt in range(20):
            s.settimeout(0.3)
            s.sendto(pkt, PHONE)
            try:
                while True:
                    d, _ = s.recvfrom(64)
                    if d[:4] == b'SFWA':
                        rg, ro, st = struct.unpack('<3I', d[4:16])
                        if rg == region and ro == o:
                            break
            except socket.timeout:
                continue
            if st:
                sys.exit('write region %d off 0x%x: error %d' % (region, o, st))
            break
        else:
            sys.exit('no answer from the phone at region %d offset 0x%x' % (region, o))


if len(sys.argv) == 3 and sys.argv[1] == '--cmd':
    cmd(sys.argv[2])
    sys.exit()
d = sys.argv[1] if len(sys.argv) > 1 else os.path.join('D:' + os.sep, 'ios-lavender-backup', 'fw-gpu')
# regions 4/5 = the zap shader's metadata and its one loadable segment
for region, name in ((2, 'a530_pm4.fw'), (3, 'a530_pfp.fw'), (4, 'a512_zap.mdt'), (5, 'a512_zap.b02')):
    data = open(os.path.join(d, name), 'rb').read()
    put(region, data)
    print('%s: %d bytes sent' % (name, len(data)))
cmd('gpu savefw')
print('Restart the phone: the kernel starts the GPU with these files.')
