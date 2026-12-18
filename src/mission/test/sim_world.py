"""Hardware-free simulation: the real NavigationCore and MissionVM drive a simulated robot.

World (top view, metres): a rectangular room, ArUco markers on its walls, a differential-drive
robot with motor dead zone and lag, a biased gyro, a front ultrasonic sensor and a camera with
the C270's horizontal field of view. The message flow is the same as on the robot:
  imu/data_raw 100 Hz, ultrasonic 33 Hz -> NavigationCore (100 Hz loop) -> FakeMotorDriver
  nav/state 50 Hz, aruco/detections 33 Hz -> MissionVM -> nav/command, nav/control
"""

import math
from dataclasses import dataclass, field

from mission.dsl.compiler import compile_source
from mission.vm import Detection, MissionVM, NavFeedback, VmParams
from navigation.attitude import GRAVITY
from navigation.core import NavigationCore, NavParams
from navigation.fsm import NavMode, ResumeMode
from navigation.motor_io import FakeMotorDriver

DT = 0.01
HALF_FOV = math.atan(320.0 / 722.95)    # C270 at 640x360: +-23.9 deg
TRACK = 0.13                             # wheel separation, m
GYRO_BIAS = 0.012                        # rad/s


@dataclass
class Marker:
    id: int
    x: float
    y: float
    normal: float          # direction the marker faces (rad)
    rot: int = 0


@dataclass
class Room:
    xmin: float = -1.2
    xmax: float = 3.0
    ymin: float = -1.0
    ymax: float = 2.0

    def ray(self, x: float, y: float, heading: float) -> float:
        """Distance from (x, y) along heading to the first wall."""
        c, s = math.cos(heading), math.sin(heading)
        hits = []
        if c > 1e-9:
            hits.append((self.xmax - x) / c)
        if c < -1e-9:
            hits.append((self.xmin - x) / c)
        if s > 1e-9:
            hits.append((self.ymax - y) / s)
        if s < -1e-9:
            hits.append((self.ymin - y) / s)
        return min(h for h in hits if h >= 0.0)


EXAMPLE_MARKERS = [
    Marker(0, 3.0, 0.0, math.pi),            # INICIO, east wall
    Marker(7, 2.4, 2.0, -math.pi / 2, 180),  # ESQ_A, north wall, mounted upside down
    Marker(0, -1.2, 1.4, 0.0),               # RETORNO, west wall (same id as INICIO)
]


@dataclass
class Sim:
    source: str
    resume_mode: ResumeMode = ResumeMode.MANUAL
    markers: list[Marker] = field(default_factory=lambda: list(EXAMPLE_MARKERS))
    room: Room = field(default_factory=Room)
    v_max_real: float = 0.35

    def __post_init__(self) -> None:
        self.driver = FakeMotorDriver()
        self.logs: list[tuple[float, str, str]] = []
        self.core = NavigationCore(NavParams(obstacle_resume_mode=self.resume_mode),
                                   self.driver, lambda lvl, m: self.logs.append((self.t, lvl, m)))
        self.vm = MissionVM(VmParams())
        assert self.vm.load(compile_source(self.source))
        self.t = 0.0
        self.step_count = 0
        self.x = self.y = self.theta = 0.0
        self.v_left = self.v_right = 0.0
        self.obstacle: float | None = None     # overrides the ultrasonic reading when set
        self.on_range_hook = None               # called right after every core.on_range
        self.max_pwm_after_stop: list[float] = []

    # --- physics -----------------------------------------------------------------------------

    def _wheel(self, command: float) -> float:
        """Motor with a dead zone (min_duty) the controller compensates, scaled to m/s."""
        min_duty = self.core.p.min_duty
        magnitude = max(0.0, abs(command) - min_duty) / (1.0 - min_duty)
        return math.copysign(magnitude * self.v_max_real, command)

    def _physics(self) -> float:
        tau = 0.05
        self.v_left += (self._wheel(self.driver.left) - self.v_left) * DT / tau
        self.v_right += (self._wheel(self.driver.right) - self.v_right) * DT / tau
        v = (self.v_left + self.v_right) / 2.0
        w = (self.v_right - self.v_left) / TRACK
        self.theta = math.remainder(self.theta + w * DT, 2 * math.pi)
        self.x += v * math.cos(self.theta) * DT
        self.y += v * math.sin(self.theta) * DT
        return w

    # --- sensors -----------------------------------------------------------------------------

    def front_range(self) -> float:
        if self.obstacle is not None:
            return self.obstacle
        distance = self.room.ray(self.x, self.y, self.theta)
        return distance if distance <= 4.0 else math.inf

    def detections(self) -> list[Detection]:
        found = []
        for m in self.markers:
            dx, dy = m.x - self.x, m.y - self.y
            distance = math.hypot(dx, dy)
            bearing = math.remainder(math.atan2(dy, dx) - self.theta, 2 * math.pi)
            # angle between the marker's normal and the direction back to the robot
            facing = abs(math.remainder(math.atan2(-dy, -dx) - m.normal, 2 * math.pi))
            if abs(bearing) < HALF_FOV and 0.40 <= distance <= 4.0 and facing < math.radians(60):
                found.append(Detection(m.id, distance, bearing, float(m.rot)))
        return found

    # --- loop --------------------------------------------------------------------------------

    def feedback(self) -> NavFeedback:
        s = self.core.status(self.t)
        return NavFeedback(self.t, s.mode == NavMode.RUNNING, s.yaw, s.yaw_rate, s.turn_done,
                           s.wait_reason, s.obstacle_stop, s.front_range, s.ready)

    def control(self, command: str) -> None:
        self.vm.control(command, self.t)
        self._mission_tick()

    def _mission_tick(self) -> None:
        result = self.vm.tick(self.t)
        for control in result.nav_controls:
            self.core.on_control(control, self.t)
        c = result.command
        self.core.on_command(c.mode, c.target_yaw, c.forward_speed, self.t)

    def step(self) -> None:
        self.t += DT
        self.step_count += 1
        w = self._physics()
        self.core.on_imu(self.t, (0.0, 0.0, w + GYRO_BIAS), (0.0, 0.0, GRAVITY), self.t)
        if self.step_count % 3 == 0:
            self.core.on_range(self.front_range(), 0.02, 4.0, self.t)
            if self.on_range_hook is not None:
                self.on_range_hook(self)
        self.core.control_step(self.t)
        if self.step_count % 2 == 0:
            self.vm.on_nav_state(self.feedback(), self.t)
        if self.step_count % 3 == 1:
            self.vm.on_detections(self.t, self.detections(), self.t)
            self._mission_tick()

    def run(self, seconds: float, until=None) -> bool:
        for _ in range(round(seconds / DT)):
            self.step()
            if until is not None and until(self):
                return True
        return False
