"""Host-side capture of the M0.6.3 RViz window only."""
from pathlib import Path
import re
import subprocess
import time
import sys

folder=Path('logs/m063')/sys.argv[1]
log=folder.with_suffix('.log')
deadline=time.monotonic()+150
while time.monotonic()<deadline:
    if log.exists() and 'Owned processes stopped' in log.read_text():
        raise SystemExit('viewer exited')
    tree=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
    windows=re.findall(r'(0x[0-9a-f]+) "[^"\n]*m062_motion_viz.rviz[^"\n]*": \("rviz2"',tree)
    if len(windows)==1 and log.exists():break
    time.sleep(.25)
else:raise SystemExit('RViz missing or ambiguous')
while not folder.exists() and time.monotonic()<deadline:time.sleep(.1)
video=subprocess.Popen(['ffmpeg','-nostdin','-loglevel','error','-f','x11grab','-window_id',windows[0],'-framerate','10','-i',':1','-vf','scale=trunc(iw/2)*2:trunc(ih/2)*2','-c:v','libx264','-preset','veryfast','-pix_fmt','yuv420p',folder/'rviz.mp4'])
try:
    pending=['HOVER','TRANSLATE','RETURN','LAND']
    while time.monotonic()<deadline and video.poll() is None:
        text=log.read_text()
        if pending and ("to_state='"+pending[0]+"'") in text:
            state=pending.pop(0)
            time.sleep(1)
            subprocess.run(['import','-window',windows[0],folder/(state+'.png')],timeout=5,check=True)
        if "to_state='COMPLETE'" in text or 'Owned processes stopped' in text:break
        time.sleep(.25)
finally:
    if video.poll() is None:video.terminate()
    video.wait(timeout=10)
