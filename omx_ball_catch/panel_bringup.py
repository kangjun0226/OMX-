"""Host-side launcher for the two fixed OMX bringup modes."""
import fcntl
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

PROJECT = Path(__file__).resolve().parent
RUNTIME = Path(os.environ.get('XDG_RUNTIME_DIR') or '/tmp')
LOCK = RUNTIME / f'omx-bringup-{os.getuid()}.lock'
LOG = PROJECT / 'log' / 'panel-bringup.log'
MODES = {'leader': [], 'inference': ['--inference', '--camera2-low-res']}


class Bringup:
    def __init__(self):
        self.process = None
        self.mode = 'stopped'
        self.pending = False
        self.message = ''
        self.lock = threading.Lock()

    def managed_running(self):
        return self.process is not None and self.process.poll() is None

    def group_running(self):
        if self.process is None:
            return False
        self.process.poll()
        try:
            os.killpg(self.process.pid, 0)
        except ProcessLookupError:
            return False
        return True

    def other_bringup(self):
        with LOCK.open('a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                return True
        return False

    def stop(self):
        if not self.group_running():
            return
        os.killpg(self.process.pid, signal.SIGINT)
        try:
            self.process.wait(timeout=15)
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError('OMX 종료 대기 시간이 초과됐습니다. 기존 프로세스를 확인하세요.') from exc
        if self.group_running():
            raise RuntimeError('기존 OMX 하위 프로세스가 남아 있어 새 모드를 시작하지 않았습니다.')

    def gate(self, blocked):
        result = subprocess.run(
            ['docker', 'exec', 'physical_ai_server', 'bash', '--norc', '-c',
             'source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && '
             'timeout 6s ros2 service call /omx_throw/leader_mode std_srvs/srv/SetBool "$1"',
             'bash', '{data: true}' if blocked else '{data: false}'],
            capture_output=True, text=True, timeout=10, check=False)
        if result.returncode or not re.search(r'\bsuccess=True\b', result.stdout):
            raise RuntimeError('모드 변경 실패. ROS 백엔드 연결을 확인하고 추론·기록을 정지한 뒤 직접 제어권을 반환하세요.')

    def wait_for_joint_state(self, topic):
        return subprocess.run(
            ['docker', 'exec', 'physical_ai_server', 'bash', '--norc', '-c',
             'source /opt/ros/jazzy/setup.bash && timeout 70s ros2 topic echo "$1" '
             '--once --field name --qos-reliability best_effort', 'bash', topic],
            timeout=75, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0

    def wait_for_inference_home(self):
        deadline = time.monotonic() + 90
        with LOG.open() as log:
            while time.monotonic() < deadline and self.managed_running():
                if 'OMX-F homing completed. Ready for policy inference.' in log.read():
                    return True
                time.sleep(.2)
        return False

    def switch(self, mode):
        try:
            if not self.group_running() and self.other_bringup():
                raise RuntimeError('다른 터미널의 OMX 실행을 먼저 종료하세요.')
            self.gate(True)
            self.stop()
            self.mode = 'stopped'
            if mode == 'stopped':
                return
            LOG.parent.mkdir(exist_ok=True)
            with LOG.open('w') as log:
                self.process = subprocess.Popen(
                    ['bash', str(PROJECT / 'start_omx.sh'), '--panel-managed', *MODES[mode]],
                    cwd=PROJECT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            self.mode = mode
            if mode == 'inference':
                if not self.wait_for_inference_home():
                    raise RuntimeError(f'탁구공 ACT 시작 자세에 도달하지 못했습니다. 로그: {LOG}')
                self.gate(False)
            elif not self.wait_for_joint_state('/leader/joint_states') or not self.managed_running():
                raise RuntimeError(f'OMX 관절값을 수신하지 못했습니다. 로그: {LOG}')
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
            self.message = str(exc)
        finally:
            with self.lock:
                self.pending = False

    def request(self, mode):
        with self.lock:
            if self.pending:
                return False
            self.pending = True
            self.message = ''
        threading.Thread(target=self.switch, args=(mode,), daemon=True).start()
        return True

    def status(self):
        running = self.managed_running()
        message = self.message
        if not self.pending and self.mode != 'stopped' and not running and not message:
            message = f'OMX 실행이 종료됐습니다. 로그: {LOG}'
        return {'mode': self.mode if running else 'stopped',
                'pending': self.pending, 'message': message}


bringup = Bringup()


class Handler(BaseHTTPRequestHandler):
    def reply(self, code, body):
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(json.dumps(body, ensure_ascii=False).encode())

    def do_GET(self):
        if self.path == '/status':
            self.reply(200, bringup.status())
        else:
            self.reply(404, {})

    def do_POST(self):
        if (self.headers.get('Origin') not in ('http://localhost', 'http://127.0.0.1')
                or self.headers.get('X-OMX-Panel') != '1'):
            self.reply(403, {})
            return
        mode = self.path.removeprefix('/')
        if mode not in ('leader', 'inference', 'stopped'):
            self.reply(404, {})
        elif not bringup.request(mode):
            self.reply(409, {'message': 'OMX 모드 전환 중입니다.'})
        else:
            self.reply(202, bringup.status())


if __name__ == '__main__':
    server = HTTPServer(('127.0.0.1', 18763), Handler)

    def shutdown(signum, frame):
        raise SystemExit

    signal.signal(signal.SIGTERM, shutdown)
    try:
        server.serve_forever()
    finally:
        server.server_close()
        bringup.stop()
