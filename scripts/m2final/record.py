"""Capture just the RViz X11 client of this test."""
from pathlib import Path
import re, subprocess, sys, time, os

out=Path(sys.argv[1])
deadline=time.monotonic()+260
while time.monotonic()<deadline:
    tree=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
    ids=re.findall(r'(0x[0-9a-f]+) "[^"\n]*final.rviz[^"\n]*": \("rviz2"',tree)
    if len(ids)==1 and out.exists():break
    time.sleep(.25)
else:raise RuntimeError('missing viewer')
proc=subprocess.Popen(['ffmpeg','-nostdin','-loglevel','error','-f','x11grab','-window_id',ids[0],'-framerate','10','-i',os.environ['DISPLAY'],'-vf','scale=trunc(iw/2)*2:trunc(ih/2)*2','-c:v','libx264','-preset','veryfast','-pix_fmt','yuv420p',out/'rviz.mp4'])
try:
    while time.monotonic()<deadline and proc.poll() is None:
        if '"event": "end"' in (out/'events.jsonl').read_text():break
        time.sleep(.2)
finally:
    if proc.poll() is None:proc.terminate()
    proc.wait(timeout=10)
