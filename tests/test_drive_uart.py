"""Linux TCP -> control loop -> real termios UART (PTY), no physical robot."""
import os
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest
if sys.platform.startswith('linux'):
    import pty
ROOT=Path(__file__).resolve().parents[1]
STOP=b'R:0%|L:0%\n'
def command(direction,speed):
    return struct.pack('<B3xfff',direction,speed,0.,0.)
@unittest.skipUnless(sys.platform.startswith('linux'),'requires Linux PTYs')
class DriveUartTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.build=tempfile.TemporaryDirectory(prefix='robot-uart-')
        cls.exe=Path(cls.build.name)/'harness'
        sources=['tests/drive_uart_harness.cpp','robot/control_loop.cpp','robot/control/manual/teleop.cpp',
            'robot/systems/rpi/link/command_link.cpp','robot/systems/rpi/drive/drive_controller.cpp',
            'robot/systems/rpi/servos/servo_controller.cpp']
        subprocess.run(['c++','-std=c++17','-O2','-Wall','-Wextra','-Wpedantic','-pthread',
            '-I'+str(ROOT/'common'),'-I'+str(ROOT/'robot')]+[str(ROOT/p) for p in sources]+['-o',str(cls.exe)],check=True)
    @classmethod
    def tearDownClass(cls): cls.build.cleanup()
    def setUp(self):
        self.master,self.slave=pty.openpty()
        self.log=tempfile.TemporaryFile(mode='w+b');self.pending=b'';self.process=None;self.client=None
    def tearDown(self):
        if self.client: self.client.close()
        if self.process and self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
            try:self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:self.process.kill();self.process.wait()
        self.log.close();os.close(self.master);os.close(self.slave)
    def launch(self,scenario='clear'):
        with socket.socket() as s:
            s.bind(('127.0.0.1',0));port=s.getsockname()[1]
        self.process=subprocess.Popen([str(self.exe),str(port),os.ttyname(self.slave),scenario],stdout=self.log,stderr=self.log)
        deadline=time.monotonic()+3
        while True:
            try:self.client=socket.create_connection(('127.0.0.1',port),timeout=.2);return
            except OSError:
                if time.monotonic()>deadline:raise
                time.sleep(.01)
    def line(self,timeout=1):
        end=time.monotonic()+timeout
        while b'\n' not in self.pending:
            remaining=end-time.monotonic()
            if remaining<=0:return None
            if select.select([self.master],[],[],remaining)[0]:self.pending+=os.read(self.master,4096)
        line,self.pending=self.pending.split(b'\n',1)
        return line+b'\n'
    def expect(self,wanted,timeout=1):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            actual=self.line(end-time.monotonic())
            if actual==wanted:return
        self.fail('UART did not produce %r'%wanted)
    def test_command_directions(self):
        self.launch()
        for direction,speed,line in [(1,.5,b'R:50%|L:50%\n'),(2,.5,b'R:-50%|L:-50%\n'),
                (3,.5,b'R:50%|L:-50%\n'),(4,.5,b'R:-50%|L:50%\n'),(0,0,STOP)]:
            self.client.sendall(command(direction,speed));self.expect(line)
    def test_pivot_uses_its_own_clearance(self):
        self.launch('pivot')
        self.client.sendall(command(1, .5))
        end = time.monotonic() + .06
        while time.monotonic() < end:
            line = self.line(.01)
            if line is not None:
                self.assertEqual(line, STOP)
        # Full power requires more room. Both turns are possible at 31%.
        self.client.sendall(command(3, 1))
        self.expect(b'R:31%|L:-31%\n')
        self.client.sendall(command(4, 1))
        self.expect(b'R:-31%|L:31%\n')
    def test_pivot_stops_near_the_swept_hull(self):
        self.launch('pivot-close')
        end = time.monotonic() + .24
        while time.monotonic() < end:
            self.client.sendall(command(3, .5))
            line = self.line(.02)
            if line is not None:
                self.assertEqual(line, STOP)
    def test_fragmented_frames_keep_alignment(self):
        self.launch();frame=command(1,.5)
        for part in [frame[:3],frame[3:8],frame[8:]]:
            self.client.sendall(part);time.sleep(.035)
        self.expect(b'R:50%|L:50%\n')
        self.client.sendall(command(2,.4)+command(0,0))
        self.expect(b'R:-40%|L:-40%\n');self.expect(STOP)
    def test_no_lidar_never_moves(self):
        self.launch('none');self.client.sendall(command(1,1));self.expect(STOP)
        end=time.monotonic()+.35
        while time.monotonic()<end:
            line=self.line(.05)
            if line is not None:self.assertEqual(line,STOP)
    def test_obstacle_stops_during_partial_next_packet(self):
        self.launch('obstacle');self.client.sendall(command(1,.5));self.expect(b'R:50%|L:50%\n')
        start=time.monotonic();self.client.sendall(command(1,.5)[:4])
        self.expect(STOP,.3)
        self.assertLess(time.monotonic()-start,.30)
    def test_stale_scan_stops_before_network_timeout(self):
        self.launch('stale');self.client.sendall(command(1,.5));self.expect(b'R:50%|L:50%\n')
        start=time.monotonic();self.expect(STOP,.40)
        self.assertLess(time.monotonic()-start,.40)
    def test_disconnect_without_a_trusted_route_stays_stopped(self):
        self.launch();self.client.sendall(command(1,.5));self.expect(b'R:50%|L:50%\n')
        self.client.close();self.client=None;self.expect(STOP)
        end=time.monotonic()+1.5
        while time.monotonic()<end:
            line=self.line(.1)
            if line is not None:self.assertEqual(line,STOP)
    def test_invalid_command_rejected(self):
        self.launch();self.client.sendall(command(255,.5));self.expect(STOP)
        self.client.settimeout(1);self.assertEqual(self.client.recv(1),b'')
    def test_sensor_telemetry_reaches_measurement_and_orientation_state(self):
        self.launch();self.client.sendall(command(0,0))
        os.write(self.master,b'LIGHT:1024|MV:1234\nIMU:100,90000\nIMU:1')
        time.sleep(.025)
        os.write(self.master,b'20,90000\n')
        deadline=time.monotonic()+1
        while time.monotonic()<deadline:
            log = os.pread(self.log.fileno(), 65536, 0)
            if b'LIGHT_RECORDED raw=1024 mv=1234' in log and b'IMU_ROTATION +0.0314' in log:
                return
            time.sleep(.02)
        self.fail('UART light or IMU samples did not reach robot state')
    def test_imu_and_light_lines_coexist_and_heading_expires(self):
        self.launch('imu')
        self.client.sendall(command(0, 0))
        os.write(self.master, b'LIGHT:1024|MV:1234\nG:-450')
        time.sleep(.02)
        os.write(self.master, b'25\n')
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            log = os.pread(self.log.fileno(), 65536, 0)
            if all(item in log for item in (b'IMU_RECORDED deg=-450.25',
                    b'LIGHT_RECORDED raw=1024 mv=1234', b'IMU_STALE')):
                return
            time.sleep(.02)
        self.fail('UART must preserve both sensors and expire missing IMU samples')

    def test_shutdown_stops_motors(self):
        self.launch();self.client.sendall(command(1,.5));self.expect(b'R:50%|L:50%\n')
        self.process.send_signal(signal.SIGTERM);self.expect(STOP)
        self.assertEqual(self.process.wait(timeout=3),0)
    def test_imu_and_light_lines_coexist_and_heading_expires(self):
        self.launch('imu');self.client.sendall(command(0,0))
        # A signed, unwrapped heading, fragmented across UART reads.
        os.write(self.master,b'LIGHT:1024|MV:1234\nG:-450')
        time.sleep(.02)
        os.write(self.master,b'25\n')
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:
            log=os.pread(self.log.fileno(),65536,0)
            if all(x in log for x in (b'IMU_RECORDED deg=-450.25',
                    b'LIGHT_RECORDED raw=1024 mv=1234',b'IMU_STALE')):return
            time.sleep(.02)
        self.fail('UART must preserve both sensors and expire missing IMU samples')
if __name__=='__main__':unittest.main(verbosity=2)
