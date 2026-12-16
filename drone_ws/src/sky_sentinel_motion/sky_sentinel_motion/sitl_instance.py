"""Bind the experiment to the local M0.5 supervisor and its loopback sockets."""
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess

from sky_sentinel_motion.common import get_motion_config_dir
from sky_sentinel_motion.px4_preflight import run_live_preflight

ROOT = Path('/workspace/SkySentinel')
PX4 = Path('/workspace/mid360-uav-sim/PX4-Autopilot')
BIN = PX4 / 'build/px4_sitl_default/bin'
BASE = Path('/tmp/skysentinel-m05-1000')
TRAJ = get_motion_config_dir() / 'candidate_trajectory.json'


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def sockets(proc):
    return {os.readlink(fd) for fd in (proc/'fd').iterdir() if fd.is_symlink()}


def connections(proto, proc):
    owned = sockets(proc)
    for row in Path('/proc/net', proto).read_text().splitlines()[1:]:
        fields = row.split()
        if f'socket:[{fields[9]}]' in owned:
            yield fields[1], fields[2], fields[3]


def fields(text):
    return dict(re.findall(r'^\s*(\w+):\s*([^\s]+)', text, re.M))


class Instance:
    def __init__(self, workdir):
        self.cwd = Path(workdir).resolve(strict=True)
        self.run = self.cwd.parent
        require(self.run.parent == BASE and self.run.name.startswith('run-') and self.cwd.name == 'px4', 'wrong run')
        self.cfg = json.loads((ROOT/'config/m063_sitl.json').read_text())
        require(self.cfg['enable_real_control'] is False and self.cfg['enable_sitl_control'] is True and
                self.cfg['isolated_sitl_overrides'] == ['MPC_THR_HOVER', 'COM_OBL_RC_ACT'] and
                self.cfg['sitl_hover']==.78 and self.cfg['sitl_loss_action']==4, 'invalid policy')
        require(os.getenv('ROS_DOMAIN_ID') == '42' and Path('/.dockerenv').exists(), 'wrong environment')
        marker = json.loads((BASE/'supervisor.json').read_text())
        self.parent = Path('/proc', str(marker['pid']))
        require(self.parent.joinpath('stat').read_text().split()[21] == str(marker['start_time']) and
                b'/workspace/SkySentinel/scripts/m0_5_start.py\0' in (self.parent/'cmdline').read_bytes(), 'supervisor')
        self.procs = {}
        for p in Path('/proc').glob('[0-9]*'):
            try:
                name = (p/'comm').read_text().strip()
                if name in ('px4','MicroXRCEAgent','gzserver'):
                    require(name not in self.procs and (p/'stat').read_text().split()[3] == self.parent.name, name)
                    self.procs[name] = p
            except FileNotFoundError:
                continue
        self.px4 = self.procs['px4']
        self.agent = self.procs['MicroXRCEAgent']
        self.gz = self.procs['gzserver']
        self.starts = {p:(p/'stat').read_text().split()[21] for p in [self.parent,*self.procs.values()]}
        require((self.px4/'exe').resolve() == BIN/'px4' and (self.px4/'cwd').resolve() == self.cwd, 'binary/workdir')
        require(str(self.run/'world.sdf').encode() in (self.gz/'cmdline').read_bytes(), 'world path')
        for name in ('world.sdf','iris_mid360_runtime.sdf'):
            require(digest(self.run/name) == self.cfg[name], name)
        require(digest(TRAJ) == self.cfg['trajectory_sha256'], 'trajectory changed')
        self.check()
        v = run_live_preflight(get_motion_config_dir() / 'px4_safety_policy.json', PX4, self.cwd)
        require(v.binary_verified and v.runtime_version_verified and v.runtime_version.get('HW arch') == 'PX4_SITL'
                and digest(self.px4/'exe') == v.binary_info['sha256'] and not v.enable_real_control_config, 'not SITL')
        require(v.observed_parameters == self.cfg['parameters'] and all(x is not None for x in v.observed_parameters.values()), 'parameter mismatch')
        self.evidence = dict(pids={k:p.name for k,p in self.procs.items()}, config=self.cfg, preflight=vars(v),
                             tcp=list(connections('tcp',self.px4)), udp=list(connections('udp',self.px4)))

    def check(self):
        for p,start in self.starts.items():
            require((p/'stat').read_text().split()[21] == start, 'process changed')
        require(any(a.startswith('0100007F:') and b=='0100007F:22B8' for a,b,_ in connections('udp',self.px4)), 'XRCE peer')
        require(any(a.endswith(':22B8') for a,_,_ in connections('udp',self.agent)), 'agent socket')
        peer = set(connections('tcp',self.gz))
        require(any(b=='0100007F:11D0' and s=='01' and (b,a,s) in peer for a,b,s in connections('tcp',self.px4)), 'Gazebo peer')
        sessions = [l for l in (self.run/'agent.log').read_text().splitlines() if 'session established' in l]
        require(len(sessions)==1 and '127.0.0.1:' in sessions[0], 'ambiguous XRCE session')

    def configure_hover(self):
        self.check()
        require(self.read('vehicle_status').get('arming_state')=='1' and self.read('vehicle_land_detected').get('landed')=='True','not on ground')
        def param(*args):
            return subprocess.check_output([BIN/'px4-param',*args],cwd=self.cwd,text=True,timeout=2)
        before=param('show','MPC_THR_HOVER')
        require(' : 0.5000' in before,'unexpected hover baseline')
        param('set','MPC_THR_HOVER',str(self.cfg['sitl_hover']))
        after=param('show','MPC_THR_HOVER')
        require(f" : {self.cfg['sitl_hover']:.4f}" in after,'hover readback')
        self.evidence['hover']=[before,after]
        if self.cfg['sitl_loss_action']==4:
            before=param('show','COM_OBL_RC_ACT')
            require(' : 0' in before,'unexpected Offboard baseline')
            param('set','COM_OBL_RC_ACT','4')
            after=param('show','COM_OBL_RC_ACT')
            require(' : 4' in after,'Offboard action readback')
            self.evidence['loss_action']=[before,after]

    def read(self, topic):
        return fields(subprocess.check_output([BIN/'px4-listener',topic], cwd=self.cwd, text=True,timeout=0.5))
