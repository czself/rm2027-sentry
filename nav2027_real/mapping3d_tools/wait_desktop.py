#!/usr/bin/env python3
import glob
import os
from pathlib import Path
import subprocess
import sys
import time

session = Path(sys.argv[1])
for attempt in range(180):
    for sock in sorted(glob.glob('/tmp/.X11-unix/X*'), reverse=True):
        env = dict(os.environ, DISPLAY=':' + sock.rsplit('X', 1)[1],
                   XAUTHORITY=str(Path.home() / '.Xauthority'))
        check = subprocess.run(['xdpyinfo'], env=env, stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL, timeout=5)
        if check.returncode == 0:
            print('Launching RViz on', env['DISPLAY'], flush=True)
            os.execvpe('rviz2', ['rviz2', '-d', str(session / 'mapping3d.rviz')], env)
    time.sleep(10)
sys.exit('No desktop connected within 30 minutes; capture continues without RViz')
