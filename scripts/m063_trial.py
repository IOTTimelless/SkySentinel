"""One fresh M0.5 instance per M0.6.3 trial. Run inside skysentinel-dev."""
import argparse
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import time

from m063_instance import ROOT, BASE, require, Instance


def trial(name, scenario, viz):
    require(re.fullmatch('[a-zA-Z0-9_-]+', name), 'trial name')
    folder = ROOT/'logs/m063'/name
    require(not folder.exists() and not (BASE/'supervisor.json').exists(), 'existing trial')
    folder.parent.mkdir(parents=True,exist_ok=True)
    log = (folder.parent/(name+'.log')).open('x')
    sim = subprocess.Popen([ROOT/'scripts/m0_5_start.sh'],stdout=log,stderr=subprocess.STDOUT,env=dict(os.environ,M063_SCENARIO=scenario))
    run = None
    viewer = None
    contacts = None
    try:
        deadline = time.monotonic()+120
        while time.monotonic()<deadline:
            text=Path(log.name).read_text()
            require(sim.poll() is None, text[-500:])
            if 'Processes, initial sensors' in text:
                run=Path(re.search(r'log=(.*)/agent.log',text)[1])
                break
            time.sleep(.5)
        require(run and json.loads((BASE/'supervisor.json').read_text())['pid']==sim.pid, 'startup failed')
        inst=Instance(run/'px4')
        with (run/'contacts.txt').open('xb') as stream:
            contacts=subprocess.Popen(['gz','topic','-e','/gazebo/sky_sentinel_utility_tunnel_world/physics/contacts'],stdout=stream,stderr=log)
        if viz:
            viewer=subprocess.Popen(['rviz2','-d',ROOT/'drone_ws/src/sky_sentinel_motion_test/config/m062_motion_viz.rviz','--ros-args','-p','use_sim_time:=true'],stdout=log,stderr=subprocess.STDOUT)
        deadline=time.monotonic()+65
        while time.monotonic()<deadline:
            if inst.read('vehicle_status').get('pre_flight_checks_pass')=='True' and inst.read('estimator_aid_src_ev_pos').get('fused')=='True':
                break
            time.sleep(.5)
        else:
            raise RuntimeError('estimator not ready')
        cmd=[ROOT/'scripts/m062_start.sh','--mode','sitl_control','--px4-workdir',run/'px4','--test-id',name]
        print(name,run,flush=True)
        result=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT,env=dict(os.environ,M063_SCENARIO=scenario))
        print(Path(log.name).read_text()[-650:],flush=True)
        return result.returncode
    finally:
        if contacts and contacts.poll() is None:
            contacts.terminate()
            contacts.wait(timeout=5)
        if viewer and viewer.poll() is None:
            viewer.terminate()
            viewer.wait(timeout=10)
        if sim.poll() is None:
            sim.terminate()
        sim.wait(timeout=25)
        log.close()
        if run:
            folder.mkdir(exist_ok=True)
            shutil.copytree(run,folder/'runtime',symlinks=True)
            shutil.copyfile(log.name,folder/'console.log')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('name')
    parser.add_argument('--scenario',choices=['normal','FI1','FI2','FI3','FI4','FI5','SP','LINK','EV_GUARD','SP_GUARD'],default='normal')
    parser.add_argument('--viz',action='store_true')
    args=parser.parse_args()
    raise SystemExit(trial(args.name,args.scenario,args.viz))
