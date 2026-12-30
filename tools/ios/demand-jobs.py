#!/usr/bin/env python3
"""demand-jobs.py IN OUT: jobs of launchd.plist that this phone has no use for at the start.

They stay in the list: launchd starts one when somebody asks for its service. Only "run at load" and "keep alive" go.
Nobody could ask for a job without a service, so those are left out altogether, and so are the ones in OUT: somebody asks
for them at every start, for nothing.
"""
import os, plistlib, sys

JOBS = """
    com.apple.iomfb_bics_daemon com.apple.iomfb_fdr_loader com.apple.factory.NFQRCoded com.apple.wifiFirmwareLoader
    com.apple.mobilestoredemod com.apple.mobilerepaird com.apple.seld com.apple.nearbyd
    com.apple.dt.AutomationModeUI com.apple.checkerboard com.apple.OTACrashCopier com.apple.abm-helper
    com.apple.terminusd com.apple.wcd com.apple.nptocompaniond com.apple.pairedsyncd com.apple.nanoregistryd
    com.apple.nanoprefsyncd.2 com.apple.nanophone com.apple.nanomediaremotelinkagent com.apple.appconduitd
    com.apple.magicswitchd.companion com.apple.brook.brookcompaniond
    com.apple.mobile.softwareupdated com.apple.softwareupdateservicesd com.apple.peakpowermanagerd
    com.apple.mediastream.mstreamd com.apple.MobileInternetSharing com.apple.driverkitd
""".split()
# firmware for Apple's accessories: with the downloads and checks it causes, most of a core for the first five minutes
OUT = ['com.apple.accessoryupdaterd']

with open(sys.argv[1], 'rb') as f:
    plist = plistlib.load(f)
jobs = plist['LaunchDaemons']
for path in list(jobs):
    job = jobs[path]
    if job.get('Label') in OUT:
        del jobs[path]
        print('left out: ', job['Label'])
        continue
    if job.get('Label') not in JOBS or not (job.get('RunAtLoad') or job.get('KeepAlive')):
        continue
    if job.get('MachServices') or job.get('Sockets') or job.get('LaunchEvents'):
        job.pop('RunAtLoad', None)
        job.pop('KeepAlive', None)
        print('on demand:', job['Label'])
    else:
        del jobs[path]
        print('left out: ', job['Label'])
# the kernel writes the file in place, so it keeps its size: the entry SweetPad fills it up
size = os.path.getsize(sys.argv[1])
plist['SweetPad'] = ''
for _ in range(4):
    out = plistlib.dumps(plist, fmt=plistlib.FMT_BINARY)
    if len(out) == size:
        break
    plist['SweetPad'] = 'x' * max(0, len(plist['SweetPad']) + size - len(out))
if len(out) != size:
    sys.exit('%d bytes instead of %d' % (len(out), size))
with open(sys.argv[2], 'wb') as f:
    f.write(out)
