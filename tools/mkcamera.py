#!/usr/bin/env python3
"""The camera program's settings (tools/ios/camd.c): mkcamera.py OUT.conf [test]     (test: the sensors' own colour bars)

Wiring from tools/sweet-cam.py, register tables from shim/out/camera/SENSOR.json (from the phone's own Android, NEVER in git),
answers to iOS's camera plug-in. Put it on the card as /private/var/sweet-camera.conf. All numbers in it are hexadecimal except
sizes, lines and rates.
"""
import importlib.util, json, os, struct, sys

here = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('sweetcam', os.path.join(here, 'sweet-cam.py'))
cam = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cam)

# registers of exposure (lines) and gain, gain 1, most gain, lines that must stay free at the end of a picture; colour of the first pixels
EXPOSURE = {'rear': (0x202, 0x204, 0x20, 0x200, 24, 'GRBG'), 'front': (0x3501, 0x3508, 0x80, 0x780, 12, 'BGGR')}


def tuning(name):
    """The focus motor's start-up and the maker's white points and colour matrices, from the phone's own Android files."""
    where = os.path.join(here, '../shim/out/camera')
    if name == 'front':                                                 # no focus motor
        return colours(os.path.join(where, 'chromatix/front/libchromatix_lavender_ov13855_ofilm_i_flash_preview_3a.so'))
    d = open(os.path.join(where, 'libactuator_lavender_s5kgm1_ofilm_i_dw9800.so'), 'rb').read()
    base = 0x4000                                                       # .data; the address has 8 bits there, the kernel wants 7
    t = ['lens 1 %x %d %d' % (struct.unpack_from('<I', d, base + 0x90)[0] >> 1, 360, 1023)]
    for i in range(struct.unpack_from('<I', d, base + 0x16c)[0]):
        reg, _, val, _, _, ms = struct.unpack_from('<6I', d, base + 0x170 + 24 * i)
        t.append('l %x %x %d' % (reg, val, ms))
    return t + colours(os.path.join(where, 'chromatix/x/libchromatix_lavender_s5kgm1_ofilm_i_default_preview_3a.so'))


def colours(path):
    d = open(path, 'rb').read()
    w = [struct.unpack_from('<2f', d, 0x4038 + 8 * i) for i in range(7)]  # D65, shade, A, TL84, cool white, horizon, D50
    t = ['white %.4f %.4f' % p for p in sorted(p for i, p in enumerate(w) if i != 4)]
    day = 0x590c if 'ov13855' in path else 0x5d5c                       # empty in the front sensor's file
    for at, i in ((day, 0), (0x59cc, 2)):                               # daylight, light bulb
        m = struct.unpack_from('<9f', d, at)
        assert all(abs(sum(m[3 * r:3 * r + 3]) - 1) < 0.02 for r in range(3))
        t.append('matrix %.4f ' % w[i][0] + ' '.join('%.4f' % x for x in m))
    return t


def sensor(channel, name, test):
    s = cam.SENSORS[name]
    j = json.load(open(os.path.join(here, '../shim/out/camera', name + '.json')))
    wide = 2 if j['addr'] == 0x10 else 1                                # bytes of a register's value
    lines, gain, one, most, spare, order = EXPOSURE[name]
    t = ['channel %d' % channel, 'sensor %d %d %x %x %d' % (s['port'], s['lanes'], s['bus'], j['addr'], wide),
         'clock %x %x %d' % s['mclk'],
         'pins %d %d %d %x' % (s['reset'], s['high'][0], s['high'][-1], s['vdig']),
         'expose %x %x %x %x %d %s' % (lines or 0, gain, one, most, spare, order)]
    t.append('frame %x' % (0x340 if wide == 2 else 0x380e))             # length of a picture in lines
    t.append('mains 50')                                                # lamps' mains, Hz: 60 in America and others
    if name == 'front':
        t.append('turned 180')                                          # mounted the other way round (seen by the user)
    t.append('full 8')                                                  # up to this gain photos have all points; above, 2 x 2 are added
    t += tuning(name)
    t += ['i %x %x %d' % tuple(r[:3]) for r in j['init']]
    # last number: lines a second; the rear sensor's table has no clock, 480 MHz fits the measured 29.7 pictures a second
    for info, regs in zip(j['info'], j['modes']):
        t.append('mode %d %d %d %d %d %d' % (info['w'], info['h'], info['line'], info['frame'], info['op'] * 10 // s['lanes'] // 1000, (info['clock'] or 480000000) // info['line']))
        t += ['r %x %x %d' % tuple(r[:3]) for r in regs]
        if test:
            t.append('r 600 2 0' if wide == 2 else 'r 5e00 80 0')
    print('%s: %d modes, %d lines' % (name, len(j['modes']), len(t)))
    return t


def main():
    out, test = sys.argv[1], sys.argv[2:] == ['test']
    t = []
    # iOS's plug-in: channel information (0x10d): crop and output widths go in steps of 2; pool number of a photo's data
    # each configuration (0x106): numbers of the buffer pools of preview, photo and second output; the pictures' data has 0
    # (a number used twice: iOS does not make the second pool)
    for op, off, data in ((0x10d, 0xf0, struct.pack('<2I', 2, 2)), (0x10d, 0xb4, struct.pack('<I', 8)), (0x106, 0x20, struct.pack('<I', 1)),
                          (0x106, 0x64, struct.pack('<I', 2)), (0x106, 0x6c, struct.pack('<I', 3))):
        t.append('answer %x %x %s' % (op, off, data.hex()))
    t += sensor(0, 'rear', test) + sensor(2, 'front', test)            # iOS's channels
    open(out, 'w', newline='\n').write('\n'.join(t) + '\n')


if __name__ == '__main__':
    main()
