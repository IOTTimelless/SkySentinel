"""Offline-only controller model; imports no ROS or PX4 transport."""
from dataclasses import dataclass, field

STATES = ('PRECHECK','WAIT_AUTHORIZATION','OFFBOARD_PRESTREAM','ARM','TAKEOFF',
          'HOVER','TRANSLATE','RETURN','LAND','COMPLETE','ABORT')
ACTIVE = frozenset(STATES[2:9])
FAILURES = ('lidar_lost','imu_lost','lio_lost','px4_lost','offboard_lost',
            'position_exceeded','height_exceeded','attitude_exceeded','clock_paused',
            'task_timeout','manual_abort','control_source_conflict')

@dataclass
class MockPX4:
    """Records intentions only: cannot publish commands or create a transport."""
    events: list = field(default_factory=list)
    def intent(self, stamp, action): self.events.append((stamp, action))

class DryRun:
    def __init__(self, config, px4=None):
        if config.get('enable_real_control') is not False:
            raise ValueError('real control is forbidden')
        self.config = config
        self.px4 = px4 or MockPX4()
        if not isinstance(self.px4, MockPX4): raise TypeError('only offline mock is accepted')
        self.state='PRECHECK'; self.events=[]; self.entered=0.; self.started=0.; self.last=0.
        self.log(0.,'start')
    def log(self,t,reason): self.events.append({'time':t,'state':self.state,'reason':reason})
    def move(self,t,state,reason):
        self.state=state;self.entered=t;self.log(t,reason)
        self.px4.intent(t,state)
    def step(self,t,signal=None,failures=()):
        if t < self.last: raise ValueError('simulated time reversed')
        self.last=t
        if self.state in ('ABORT','COMPLETE'): return self.state
        invalid=set(failures)-set(FAILURES)
        if invalid: raise ValueError('unknown failure '+str(invalid))
        if failures:
            self.move(t,'ABORT',','.join(sorted(failures)));return self.state
        timeout=self.config['state_timeout_s'].get(self.state)
        if timeout is None or timeout <= 0: raise ValueError('dry-run state timeout is required')
        if t-self.entered > timeout or t-self.started > self.config['task_timeout_s']:
            self.move(t,'ABORT','timeout');return self.state
        transitions={
            ('PRECHECK','precheck_ok'):'WAIT_AUTHORIZATION',
            ('WAIT_AUTHORIZATION','authorize'):'OFFBOARD_PRESTREAM',
            ('OFFBOARD_PRESTREAM','mode_ack_and_state'):'ARM',
            ('ARM','armed_ack_and_state'):'TAKEOFF',
            ('TAKEOFF','height_stable'):'HOVER', ('HOVER','hover_complete'):'TRANSLATE',
            ('TRANSLATE','target_stable'):'RETURN', ('RETURN','home_stable'):'LAND',
            ('LAND','landed_and_disarmed'):'COMPLETE'}
        if (self.state,signal) in transitions: self.move(t,transitions[self.state,signal],signal)
        elif signal=='precheck_failed' and self.state=='PRECHECK':self.move(t,'ABORT',signal)
        elif signal not in (None,'tick'):self.log(t,'ignored:'+str(signal))
        return self.state
