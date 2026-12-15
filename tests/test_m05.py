import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import signal
import unittest
from unittest import mock

P = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('m05', P / 'scripts/m0_5_start.py')
m05 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m05)

class PreflightTests(unittest.TestCase):
    def test_existing_gazebo_blocks_without_start(self):
        with mock.patch.object(m05, 'active_processes', return_value=['4102 gzserver']):
            with self.assertRaisesRegex(RuntimeError, 'gzserver'):
                m05.check_processes()

    def test_spawn_configuration_must_be_in_a_and_above_floor(self):
        m05.validate_spawn({'x':4.,'y':14.,'z':.3,'roll':0.,'pitch':0.,'yaw':0.})
        with self.assertRaises(ValueError):
            m05.validate_spawn({'x':40.,'y':14.,'z':.3,'roll':0.,'pitch':0.,'yaw':0.})
        with self.assertRaises(ValueError):
            m05.validate_spawn({'x':4.,'y':14.,'z':0.,'roll':0.,'pitch':0.,'yaw':0.})

    def test_port_occupied_fails_closed(self):
        import socket
        sock=socket.socket();sock.bind(('127.0.0.1',0));sock.listen()
        self.addCleanup(sock.close)
        with self.assertRaisesRegex(RuntimeError, 'port'):
            m05.check_port(sock.getsockname()[1], socket.SOCK_STREAM)

    def test_tcp_time_wait_without_listener_does_not_block_restart(self):
        import socket
        server=socket.socket();server.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
        server.bind(('127.0.0.1',0));server.listen()
        port=server.getsockname()[1]
        client=socket.create_connection(('127.0.0.1',port))
        accepted,_=server.accept()
        accepted.close();client.recv(1);client.close();server.close()
        m05.check_port(port, socket.SOCK_STREAM)

    def test_world_generation_includes_six_devices(self):
        with tempfile.TemporaryDirectory() as tmp:
            dest=Path(tmp)/'world.sdf'
            m05.render_world(P, dest)
            import xml.etree.ElementTree as ET
            world=ET.parse(dest).getroot().find('world')
            self.assertEqual(6,len([m for m in world.findall('model') if m.get('name','').startswith('inspection_T')]))

    def test_cleanup_stops_orphan_child_when_group_leader_exits(self):
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)/'child.pid'
            script="import os,signal,time,sys; p=os.fork(); " \
                   "open(sys.argv[1], 'w').write(str(p)) if p else signal.pause()"
            manager=m05.Supervisor(Path(tmp))
            parent=manager.launch('orphan', [sys.executable, '-c', script, str(out)])
            parent.wait(timeout=5)
            for _ in range(100):
                if out.exists() and out.read_text(): break
                time.sleep(.01)
            child=int(out.read_text())
            self.addCleanup(lambda: self._kill_if_alive(child))
            manager.close()
            for _ in range(100):
                try: state=Path(f'/proc/{child}/stat').read_text().rsplit(')',1)[1].split()[0]
                except FileNotFoundError: break
                if state == 'Z': break
                time.sleep(.02)
            else: self.fail('orphan child is still running')

    @staticmethod
    def _kill_if_alive(pid):
        try: os.kill(pid, signal.SIGKILL)
        except ProcessLookupError: pass

    def test_cleanup_does_not_signal_unrelated_process(self):
        with tempfile.TemporaryDirectory() as tmp:
            other=subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'], start_new_session=True)
            self.addCleanup(lambda: other.kill() if other.poll() is None else None)
            manager=m05.Supervisor(Path(tmp))
            own=manager.launch('own', [sys.executable, '-c', 'import time; time.sleep(30)'])
            manager.close()
            self.assertIsNotNone(own.poll())
            self.assertIsNone(other.poll())
            other.terminate(); other.wait(timeout=5)

    def test_stationarity_requires_consecutive_stable_poses(self):
        unstable=['4 14 0.3 0 0 0','4 14 0.06 0 0 0','4 14 0.055 0 0 0','4 14 0.055 0 0 0','4 14 0.055 0 0 0']
        with mock.patch.object(m05,'command',side_effect=unstable), mock.patch.object(m05.time,'sleep'):
            m05.wait_for_model_settled(attempts=5)
        with mock.patch.object(m05,'command',return_value='4 14 0.3 0 0 0'), mock.patch.object(m05.time,'sleep'):
            with self.assertRaises(RuntimeError):m05.wait_for_model_settled(attempts=2)

    def test_existing_clock_publisher_blocks_start(self):
        with mock.patch.object(m05, 'command', side_effect=['', '/clock\n', 'Type: rosgraph_msgs/msg/Clock\nPublisher count: 1\nSubscription count: 0\n']):
            with self.assertRaisesRegex(RuntimeError, '/clock'):
                m05.check_ros_graph()

    def test_temporary_imu_adapter_keeps_existing_noise_and_supplies_missing_axes(self):
        import xml.etree.ElementTree as ET
        tree=ET.ElementTree(ET.fromstring("<sdf><model><link name='ros_imu_link'><sensor name='ros_imu_sensor' type='imu'><imu><angular_velocity><x><noise type='gaussian'><stddev>0.02</stddev></noise></x></angular_velocity></imu></sensor></link></model></sdf>"))
        m05.ensure_imu_noise_entries(tree)
        imu=tree.getroot().find('.//sensor/imu')
        self.assertEqual(imu.findtext('angular_velocity/x/noise/stddev'),'0.02')
        self.assertEqual(len(imu.findall('.//noise')),6)
        self.assertEqual(imu.find('linear_acceleration/z/noise').get('type'),'none')

    def test_sensor_extrinsics_derived_from_model(self):
        import xml.etree.ElementTree as ET
        model=ET.fromstring("<model><link name='ros_imu_link'><pose>0 0 0.02 0 0 0</pose></link><link name='mid360_link'><pose>0 0 0.16 0 0 0</pose></link></model>")
        self.assertAlmostEqual(m05.lidar_imu_offset(model), 0.14)
        model.find("link[@name='mid360_link']/pose").text='0 0 0.16 0 0 1'
        with self.assertRaises(ValueError):m05.lidar_imu_offset(model)

    def test_px4_status_refuses_armed_or_offboard(self):
        m05.validate_vehicle_status('arming_state: 1\nnav_state: 0\n')
        for text in ('arming_state: 2\nnav_state: 0\n', 'arming_state: 1\nnav_state: 14\n', 'invalid'):
            with self.assertRaises(RuntimeError):
                m05.validate_vehicle_status(text)

    def test_stop_requires_matching_process_identity(self):
        with tempfile.TemporaryDirectory() as tmp:
            marker=Path(tmp)/'supervisor.json'
            marker.write_text('{"pid": 123, "start_time": "10"}')
            with mock.patch.object(m05, 'proc_start', return_value='11'), mock.patch('os.kill') as kill:
                with self.assertRaisesRegex(RuntimeError,'identity'):
                    m05.stop(marker)
                kill.assert_not_called()

if __name__ == '__main__': unittest.main()
