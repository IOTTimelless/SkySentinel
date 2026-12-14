#!/usr/bin/env python3
"""Capture read-only gz model pose queries with monotonic start/end bounds."""
import argparse,json,subprocess,time
p=argparse.ArgumentParser();p.add_argument('output');p.add_argument('--seconds',type=float,default=120);a=p.parse_args()
start=time.monotonic()
with open(a.output,'x',buffering=1) as f:
 while time.monotonic()-start<a.seconds:
  begin=time.monotonic_ns()
  try:
   r=subprocess.run(['gz','model','-m','iris_mid360','-p'],capture_output=True,text=True,timeout=2,check=True)
   pose=[float(x) for x in r.stdout.split()]
   if len(pose)!=6:raise ValueError('invalid pose')
   row={'start_ns':begin,'end_ns':time.monotonic_ns(),'pose_xyz_rpy':pose}
  except (OSError,ValueError,subprocess.SubprocessError) as e:row={'start_ns':begin,'end_ns':time.monotonic_ns(),'error':str(e)}
  f.write(json.dumps(row)+'\n');time.sleep(.5)
