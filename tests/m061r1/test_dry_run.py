import pathlib,sys,unittest
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[2]/'scripts'/'m061r1'))
from dry_run import DryRun,MockPX4,STATES,FAILURES

def make(): return DryRun({'enable_real_control':False,'state_timeout_s':{x:10 for x in STATES},'task_timeout_s':100})
class TestDryRun(unittest.TestCase):
 def test_normal(self):
  d=make()
  for i,s in enumerate(('precheck_ok','authorize','mode_ack_and_state','armed_ack_and_state','height_stable','hover_complete','target_stable','home_stable','landed_and_disarmed'),1):d.step(i,s)
  self.assertEqual(d.state,'COMPLETE');self.assertEqual(len(d.events),10)
 def test_precheck_failure(self):
  d=make();self.assertEqual(d.step(1,'precheck_failed'),'ABORT')
 def test_authorization_timeout(self):
  d=make();d.step(1,'precheck_ok');self.assertEqual(d.step(12),'ABORT')
 def test_all_failure_modes_and_terminal_abort(self):
  for f in FAILURES:
   with self.subTest(f=f):
    d=make();d.step(1,'precheck_ok');d.step(2,'authorize');self.assertEqual(d.step(3,failures=[f]),'ABORT');n=len(d.px4.events)
    for signal in ('mode_ack_and_state','armed_ack_and_state','height_stable','target_stable'):d.step(4,signal)
    self.assertEqual(d.state,'ABORT');self.assertEqual(len(d.px4.events),n)
 def test_task_timeout(self):
  d=make();d.config['task_timeout_s']=1;self.assertEqual(d.step(2),'ABORT')
 def test_repeat_and_clock_reversal(self):
  a=make();b=make();a.step(1,'precheck_ok');self.assertEqual(b.state,'PRECHECK')
  with self.assertRaises(ValueError):a.step(0)
 def test_only_mock_and_real_disabled(self):
  with self.assertRaises(ValueError):DryRun({'enable_real_control':True})
  with self.assertRaises(TypeError):DryRun({'enable_real_control':False},object())
 def test_unexpected_signal_does_not_progress(self):
  d=make();d.step(1,'authorize');self.assertEqual(d.state,'PRECHECK')
if __name__=='__main__':unittest.main()
