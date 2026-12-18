"""aru_repl: write a .aru mission interactively on the PC and send it to the robot over ROS.

    ros2 run mission aru_repl [FILE] [--release 0.20] [--offset 0.0] [--marker-size 0.193]

The PC needs ROS 2 with this workspace built (robot_interfaces, mission) and the robot's
ROS_DOMAIN_ID, on the same network. Lines are checked here as they are typed; `:send` publishes
the whole mission on mission/source and waits for mission_node's answer on mission/load_result,
which compiles it again with the robot's own parameters.

This is a remote control, not a safety device: the ultrasonic stop and navigation's watchdogs
run on the robot whatever the REPL does, and closing the REPL does not stop a running mission.
"""

import argparse
import math
import os
import random
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from robot_interfaces.msg import MissionLoadResult, MissionSource, MissionStatus
from std_msgs.msg import String

from mission.dsl.compiler import CompileConfig
from mission.dsl.parser import MissionError
from mission.mission_node import LOAD_RESULT_QOS, SOURCE_QOS
from mission.repl import CONTROL_COMMANDS, HELP, MissionBuffer, brace_depth, parse_command

try:
    import readline
except ImportError:      # not on every platform: plain input() then
    readline = None

PROMPT, CONTINUATION = "aru> ", "...> "
HISTORY_FILE = os.path.expanduser("~/.aru_repl_history")
SILENCE_S = 2.0          # no mission/status for this long -> "robot not heard"


class Console:
    """print() from the ROS thread without breaking the line being typed."""

    def __init__(self):
        self.lock = threading.Lock()
        self.prompt = PROMPT
        self.reading = False

    def print(self, text: str) -> None:
        with self.lock:
            if self.reading and readline is not None:
                typed = readline.get_line_buffer()
                sys.stdout.write(f"\r\x1b[K{text}\n{self.prompt}{typed}")
            else:
                sys.stdout.write(text + "\n")
            sys.stdout.flush()

    def input(self, prompt: str) -> str:
        self.prompt, self.reading = prompt, True
        try:
            return input(prompt)
        finally:
            self.reading = False


def _distance(value: float) -> str:
    return "-" if math.isnan(value) or math.isinf(value) else f"{value:.2f} m"


def format_status(s: MissionStatus) -> str:
    text = s.state
    if s.substate:
        text += f" {s.substate}"
    if s.instruction_count:
        text += f" [{s.instruction_index + 1}/{s.instruction_count}]"
    if s.source_line:
        text += f" line {s.source_line}: {s.instruction}"
    if s.blocked_reason:
        text += f" ({s.blocked_reason})"
    if s.state in ("RUNNING", "BLOCKED") and s.target_landmark:
        text += (f"  cam {_distance(s.camera_distance_m)}"
                 f" us {_distance(s.ultrasonic_distance_m)}")
    for error in s.errors:
        text += f"\n    ! {error}"
    return text


class ReplNode(Node):
    def __init__(self, console: Console):
        super().__init__(f"aru_repl_{os.getpid()}")
        self.console = console
        self.source_publisher = self.create_publisher(MissionSource, "mission/source", SOURCE_QOS)
        self.control_publisher = self.create_publisher(String, "mission/control", 10)
        self.create_subscription(MissionStatus, "mission/status", self._on_status, 10)
        self.create_subscription(MissionLoadResult, "mission/load_result", self._on_load_result,
                                 LOAD_RESULT_QOS)
        self.create_timer(0.5, self._check_link)
        self.watch = True
        self.status: MissionStatus | None = None
        self.status_time = 0.0
        self.heard = False
        self._status_key = None
        self._next_request = random.getrandbits(31)
        self._waiting: dict[int, threading.Event] = {}
        self._results: dict[int, MissionLoadResult] = {}

    # --- robot -> PC ---------------------------------------------------------------------

    def _on_status(self, msg: MissionStatus) -> None:
        self.status, self.status_time = msg, time.monotonic()
        if not self.heard:
            self.heard = True
            self.console.print(f"[robot] connected: {format_status(msg)}")
        key = (msg.state, msg.substate, msg.instruction_index, msg.blocked_reason,
               tuple(msg.errors))
        if key != self._status_key:
            if self._status_key is not None and self.watch:
                self.console.print(f"[robot] {format_status(msg)}")
            self._status_key = key

    def _on_load_result(self, msg: MissionLoadResult) -> None:
        event = self._waiting.get(msg.request_id)
        if event is not None:
            self._results[msg.request_id] = msg
            event.set()
        elif self.watch:   # someone else's load, or a reload after mission_node restarted
            verdict = "loaded" if msg.ok else "rejected"
            self.console.print(f"[robot] '{msg.name}' {verdict}")

    def _check_link(self) -> None:
        if self.heard and time.monotonic() - self.status_time > SILENCE_S:
            self.heard = False
            self._status_key = None
            self.console.print("[robot] no mission/status for "
                               f"{SILENCE_S:.0f} s: mission_node stopped, or network lost")

    # --- PC -> robot ---------------------------------------------------------------------

    def connected(self, publisher, wait_s: float = 2.0) -> bool:
        """True once mission_node subscribes; waits a little for DDS discovery right after
        the REPL starts."""
        deadline = time.monotonic() + wait_s
        while publisher.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.05)
        return True

    def send_control(self, command: str) -> None:
        if not self.connected(self.control_publisher, 0.5 if command == "estop" else 2.0):
            self.console.print("warning: no mission_node subscribed to mission/control "
                               "(ROS_DOMAIN_ID? same network?); sent anyway")
        repeats = 3 if command == "estop" else 1    # e-stop is idempotent: be insistent
        for _ in range(repeats):
            self.control_publisher.publish(String(data=command))

    def send_source(self, source: str, name: str, timeout_s: float) -> MissionLoadResult | None:
        request_id = self._next_request
        self._next_request = (self._next_request + 1) & 0xFFFFFFFF
        event = threading.Event()
        self._waiting[request_id] = event
        msg = MissionSource()
        msg.request_id, msg.name, msg.source = request_id, name, source
        self.source_publisher.publish(msg)
        try:
            event.wait(timeout_s)
            return self._results.pop(request_id, None)
        finally:
            self._waiting.pop(request_id, None)


class Repl:
    def __init__(self, node: ReplNode, console: Console, buffer: MissionBuffer, name: str,
                 timeout_s: float):
        self.node, self.console, self.buffer = node, console, buffer
        self.name = name
        self.timeout_s = timeout_s

    def out(self, text: str) -> None:
        self.console.print(text)

    def read_chunk(self) -> str | None:
        """One line, or a whole repeat block. None on Ctrl-D."""
        lines = []
        while True:
            try:
                line = self.console.input(CONTINUATION if lines else PROMPT)
            except EOFError:
                return None
            except KeyboardInterrupt:
                self.out("\n(dropped)" if lines else "")
                lines = []
                continue
            if not lines and parse_command(line) is not None:
                return line
            lines.append(line)
            if brace_depth("\n".join(lines)) <= 0:
                return "\n".join(lines)

    def run(self) -> None:
        self.out("aru_repl: type .aru lines, :help for the commands, :quit to leave.")
        while True:
            chunk = self.read_chunk()
            if chunk is None:
                self.out("")
                break
            command = parse_command(chunk)
            if command is None:
                self.eval_chunk(chunk)
            elif not self.execute(command.name, command.arg):
                break

    def eval_chunk(self, chunk: str) -> None:
        result = self.buffer.add(chunk)
        if result.ok:
            return
        for error in result.errors:
            self.out(f"  error: {error}")
        self.out("  (not added)")

    def execute(self, name: str, arg: str) -> bool:
        """Run a :command. False to leave the REPL."""
        if name in ("quit", "exit", "q"):
            return False
        if name in CONTROL_COMMANDS:
            self.node.send_control(name)
        elif name == "help":
            self.out(HELP)
        elif name == "list":
            self.cmd_list()
        elif name == "program":
            for index, instr in enumerate(self.buffer.program):
                self.out(f"  {index:3d}  line {instr.line:3d}  {instr.text}")
            if not self.buffer.program:
                self.out("  (no instructions)")
        elif name == "undo":
            try:
                removed = self.buffer.undo()
            except MissionError as error:
                self.out(f"  cannot undo: {error.diagnostics[0].message}")
                return True
            self.out("  (empty)" if removed is None else f"  removed: {removed.strip()}")
        elif name == "clear":
            self.buffer.clear()
            self.name = "repl"
        elif name == "open":
            self.cmd_open(arg)
        elif name == "save":
            self.cmd_save(arg)
        elif name == "send":
            self.cmd_send()
        elif name == "run":
            if self.cmd_send():
                self.node.send_control("start")
        elif name == "status":
            status = self.node.status
            self.out("  (nothing heard from the robot yet)" if status is None
                     else f"  {format_status(status)}")
        elif name == "watch":
            self.node.watch = arg.lower() != "off"
            self.out(f"  watch {'on' if self.node.watch else 'off'}")
        else:
            self.out(f"  unknown command ':{name}' (:help)")
        return True

    def cmd_list(self) -> None:
        lines = self.buffer.source().splitlines()
        for number, line in enumerate(lines, 1):
            self.out(f"  {number:3d}  {line}")
        if not lines:
            self.out("  (empty)")

    def cmd_open(self, path: str) -> None:
        if not path:
            self.out("  :open needs a file")
            return
        path = os.path.expanduser(path)
        try:
            with open(path, encoding="utf-8") as handle:
                source = handle.read()
        except OSError as error:
            self.out(f"  {path}: {error.strerror}")
            return
        result = self.buffer.replace(source)
        if not result.ok:
            for error in result.errors:
                self.out(f"  {path}:{error}")
            self.out("  (not opened: the mission was left as it was)")
            return
        self.name = os.path.basename(path)
        self.out(f"  {path}: {len(result.program)} instructions")

    def cmd_save(self, path: str) -> None:
        if not path:
            self.out("  :save needs a file")
            return
        path = os.path.expanduser(path)
        try:
            with open(path, "w", encoding="utf-8") as handle:
                handle.write(self.buffer.source())
        except OSError as error:
            self.out(f"  {path}: {error.strerror}")
            return
        self.name = os.path.basename(path)
        self.out(f"  saved {path}")

    def cmd_send(self) -> bool:
        if self.buffer.is_empty():
            self.out("  the mission is empty")
            return False
        if not self.node.connected(self.node.source_publisher):
            self.out("  warning: no mission_node subscribed to mission/source yet; "
                     "it gets the mission when it appears")
        result = self.node.send_source(self.buffer.source(), self.name, self.timeout_s)
        if result is None:
            self.out(f"  no answer from mission_node within {self.timeout_s:.0f} s")
            return False
        if not result.ok:
            self.out("  rejected by the robot:")
            for error in result.errors:
                self.out(f"    {error}")
            return False
        self.out(f"  robot: '{result.name}' loaded, {result.instruction_count} instructions "
                 "(READY: :start)")
        return True


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("file", nargs="?", help=".aru file to open at start")
    parser.add_argument("--release", type=float, default=0.20,
                        help="obstacle_release_distance_m (local check)")
    parser.add_argument("--offset", type=float, default=0.0,
                        help="camera_to_ultrasonic_offset_m (local check)")
    parser.add_argument("--marker-size", type=float, default=0.193, help="marker_size_m")
    parser.add_argument("--timeout", type=float, default=3.0,
                        help="seconds to wait for mission_node's answer to :send")
    args, ros_args = parser.parse_known_args(argv)

    config = CompileConfig(obstacle_release_distance_m=args.release,
                           camera_to_ultrasonic_offset_m=args.offset,
                           marker_size_m=args.marker_size)
    if readline is not None:
        try:
            readline.read_history_file(HISTORY_FILE)
        except OSError:
            pass

    rclpy.init(args=ros_args)
    console = Console()
    node = ReplNode(console)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    # spin_once in a loop, so the thread can be stopped and joined before the node is destroyed:
    # destroying it while another thread is inside spin() crashes rclpy (SIGSEGV)
    stop = threading.Event()

    def spin():
        try:
            while not stop.is_set():
                executor.spin_once(timeout_sec=0.1)
        except (ExternalShutdownException, KeyboardInterrupt):
            pass

    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()
    repl = Repl(node, console, MissionBuffer(config), "repl", args.timeout)
    if args.file:
        repl.cmd_open(args.file)
    try:
        repl.run()
    finally:
        if readline is not None:
            try:
                readline.write_history_file(HISTORY_FILE)
            except OSError:
                pass
        stop.set()
        spin_thread.join(timeout=2.0)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
