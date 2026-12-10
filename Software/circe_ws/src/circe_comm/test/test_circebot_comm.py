"""circebot_comm.py (the WebSocket client) against a small in-process CirceSoft."""

import argparse
import asyncio
import importlib.util
from pathlib import Path
import socket
import threading
import time

from circe_comm.pb import down, up
import pytest
import websockets      # a dependency of circebot_comm.py: missing it is an error, not a skip

_SCRIPT = Path(__file__).resolve().parent.parent / 'scripts' / 'circebot_comm.py'
_spec = importlib.util.spec_from_file_location('circebot_comm', _SCRIPT)
comm = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(comm)


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def wait_for(condition, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.01)
    return False


class FakeRobot:
    """The values-module interface, recording what the client did."""

    def __init__(self, fail_fill=False):
        self.commands = []
        self.updates = 0
        self.alive = 0
        self.fail_fill = fail_fill

    def handle_command(self, msg):
        self.commands.append(msg)

    def update(self, dt):
        self.updates += 1

    def fill_telemetry(self, m):
        m.battery_percent = 42.0
        if self.fail_fill:
            raise RuntimeError('broken sensor')

    def summary(self):
        return 'fake'

    def link_alive(self):
        self.alive += 1


class Ground:
    """A CirceSoft stand-in: acknowledges telemetry and can send a command."""

    def __init__(self, port, ack=True):
        self.port, self.ack = port, ack
        self.telemetry = []
        self._ws = None
        self._loop = None
        self._stop = None
        self._ready = threading.Event()
        self._thread = threading.Thread(target=self._main, daemon=True)
        self._thread.start()
        assert self._ready.wait(5.0)

    def _main(self):
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        self._loop.run_until_complete(self._serve())
        self._loop.close()

    async def _serve(self):
        self._stop = asyncio.Future()
        async with websockets.serve(self._handler, '127.0.0.1', self.port):
            self._ready.set()
            await self._stop

    async def _handler(self, ws):
        self._ws = ws
        await ws.send('text frames are ignored')
        async for raw in ws:
            m = up.CirceBot2CirceSoft()
            m.ParseFromString(raw)
            self.telemetry.append(m)
            if self.ack:
                reply = down.CirceSoft2CirceBot()
                reply.is_telemetry_ack = True
                reply.ack_telemetry_sequence = m.sequence_number
                await ws.send(reply.SerializeToString())

    def send(self, msg):
        asyncio.run_coroutine_threadsafe(
            self._ws.send(msg.SerializeToString()), self._loop).result(5.0)

    def close(self):
        async def shutdown():
            # Connection first: websockets 10 on Python 3.12 never finishes closing a
            # server that still has a client.
            if self._ws is not None:
                await self._ws.close()
            self._stop.set_result(None)

        asyncio.run_coroutine_threadsafe(shutdown(), self._loop).result(5.0)
        self._thread.join(5.0)
        assert not self._thread.is_alive()


class Client:
    """circebot_comm.main() running in its own thread, as it does in the real program."""

    def __init__(self, port, robot, silence=5.0):
        args = argparse.Namespace(url=f'ws://127.0.0.1:{port}/ws', hz=50.0, silence=silence,
                                  report=0.0)
        self.st = comm.Stats()
        self._loop = asyncio.new_event_loop()
        self._task = None
        self._started = threading.Event()

        def run():
            asyncio.set_event_loop(self._loop)
            self._task = self._loop.create_task(comm.main(args, robot, self.st))
            self._started.set()
            try:
                self._loop.run_until_complete(self._task)
            except asyncio.CancelledError:
                pass
            finally:
                self._loop.close()

        self._thread = threading.Thread(target=run, daemon=True)
        self._thread.start()
        assert self._started.wait(5.0)

    def stop(self):
        self._loop.call_soon_threadsafe(self._task.cancel)
        self._thread.join(5.0)
        assert not self._thread.is_alive()


@pytest.fixture
def port():
    return free_port()


def test_telemetry_sequence_ack_and_round_trip_time(port):
    ground = Ground(port)
    robot = FakeRobot()
    client = Client(port, robot)
    try:
        assert wait_for(lambda: len(ground.telemetry) >= 20)
        received = list(ground.telemetry)
        numbers = [m.sequence_number for m in received]
        assert numbers == list(range(numbers[0], numbers[0] + len(numbers)))
        assert all(m.battery_percent == 42.0 for m in received)
        assert abs(received[-1].timestamp_unix_ms - time.time() * 1000) < 5000
        assert received[0].round_trip_time_ms == 0.0         # nothing acknowledged yet
        assert wait_for(lambda: ground.telemetry[-1].round_trip_time_ms > 0.0)
        assert 0.0 < client.st.rtt_ms < 1000.0
        assert robot.updates >= 20 and robot.alive > 0
        assert robot.commands == []                          # acks are not commands
    finally:
        client.stop()
        ground.close()


def test_commands_reach_handle_command(port):
    ground = Ground(port)
    robot = FakeRobot()
    client = Client(port, robot)
    try:
        assert wait_for(lambda: robot.alive > 3)
        cmd = down.CirceSoft2CirceBot()
        cmd.next_position.waypoint_id = 7
        cmd.next_position.x_m = 2.5
        ground.send(cmd)
        assert wait_for(lambda: len(robot.commands) == 1)
        assert robot.commands[0].next_position.waypoint_id == 7
        assert robot.commands[0].next_position.x_m == 2.5
    finally:
        client.stop()
        ground.close()


def test_downlink_gaps_are_counted_and_reported_in_telemetry(port):
    ground = Ground(port)
    robot = FakeRobot()
    client = Client(port, robot)
    try:
        assert wait_for(lambda: robot.alive > 3)
        for seq in (0, 1, 2, 6):                  # 3, 4 and 5 never arrive
            cmd = down.CirceSoft2CirceBot()
            cmd.sequence_number = seq
            ground.send(cmd)
        assert wait_for(lambda: client.st.dl_rx == 4)
        assert client.st.dl_missing == 3          # acks (no sequence of their own) are not counted
        assert wait_for(lambda: ground.telemetry[-1].downlink_missing == 3
                        and ground.telemetry[-1].downlink_received == 4)
    finally:
        client.stop()
        ground.close()


def test_a_failing_values_module_does_not_drop_the_link(port):
    ground = Ground(port)
    client = Client(port, FakeRobot(fail_fill=True))
    try:
        assert wait_for(lambda: len(ground.telemetry) >= 10)
        assert ground.telemetry[-1].battery_percent == 42.0  # what was filled is still sent
        assert client.st.connects == 1
    finally:
        client.stop()
        ground.close()


def test_reconnects_when_circesoft_comes_back(port):
    client = Client(port, FakeRobot())                       # nothing is listening yet
    try:
        time.sleep(0.3)
        assert not client.st.connected
        ground = Ground(port)
        assert wait_for(lambda: len(ground.telemetry) > 5, timeout=10.0)
        last = ground.telemetry[-1].sequence_number
        ground.close()
        assert wait_for(lambda: not client.st.connected)

        ground = Ground(port)
        assert wait_for(lambda: len(ground.telemetry) > 5, timeout=10.0)
        assert client.st.connects == 2
        assert ground.telemetry[0].sequence_number > last    # numbering carries on
        ground.close()
    finally:
        client.stop()


def test_silent_circesoft_forces_a_reconnect(port):
    ground = Ground(port, ack=False)                         # connected but says nothing
    client = Client(port, FakeRobot(), silence=0.5)
    try:
        assert wait_for(lambda: client.st.connects >= 2, timeout=10.0)
    finally:
        client.stop()
        ground.close()


def test_ros_launch_arguments_are_left_to_rclpy():
    argv = ['--url', 'ws://x:8000/ws', '--ros-args', '-r', '__node:=circebot_bridge',
            '--params-file', '/tmp/p.yaml']
    assert comm.without_ros_args(argv) == ['--url', 'ws://x:8000/ws']
    argv = ['--ros-args', '-p', 'a:=1', '--', '--hz', '10']
    assert comm.without_ros_args(argv) == ['--hz', '10']


def test_values_module_is_found_in_the_package():
    assert comm.load_values('circebot_values_ros').__name__ == 'circe_comm.circebot_values_ros'
    with pytest.raises(SystemExit):
        comm.load_values('no_such_values_module')
