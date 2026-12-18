# Package `mission`: `mission_node`

The decision layer. It runs `.aru` missions built on ArUco landmarks, and turns the camera's
measurements into set-points for `navigation_node` (`nav/command`, `nav/control`). The language,
its checks and how each instruction runs are described in
[src/mission/LANGUAGE.md](../src/mission/LANGUAGE.md).

| Module | Content |
|---|---|
| `dsl/parser.py` | Lexer and recursive-descent parser. Collects every syntax error, with line:column. |
| `dsl/compiler.py` | Semantic checks (landmarks, ambiguity, stop distance vs. ultrasonic and camera); unrolls `repeat` into a flat instruction list |
| `dsl/check.py` | `aru_check` command-line validator |
| `vm.py` | `MissionVM`: program counter, SEARCH / ALIGN / APPROACH / ARRIVED / TURN, BLOCKED and resume. Pure Python. |
| `mission_node.py` | ROS adapter |

## Topics

| Topic | Type | Direction |
|---|---|---|
| `mission/control` | `std_msgs/String` | in: `load <path>`, `start`, `pause`, `resume`, `stop`, `estop` |
| `nav/state` | `robot_interfaces/NavState` | in |
| `aruco/detections` | `robot_interfaces/ArucoDetectionArray` | in |
| `nav/command` | `robot_interfaces/NavCommand` | out: every tick (30 Hz, plus one per camera frame) |
| `nav/control` | `std_msgs/String` | out |
| `mission/status` | `robot_interfaces/MissionStatus` | out: state, substate, instruction index and source line, target landmark, camera and ultrasonic distances, errors |

## Running a mission

```bash
docker compose up -d camera sensors motor autonomy
ros2 topic pub --once /mission/control std_msgs/String "data: 'load /missions/example.aru'"
ros2 topic pub --once /mission/control std_msgs/String "data: start"
ros2 topic echo /mission/status
```

- **Where the files come from.** `src/mission/missions/` is mounted at `/missions` in the
  `autonomy` container, so editing a mission needs no rebuild.
- **Check a file first:** `ros2 run mission aru_check /missions/example.aru`.
- **Before `start`**, the robot must have stood still for the gyro calibration (2 s after
  `navigation_node` starts). It must also face the direction the mission calls `heading=0`.

## Parameters: `config/mission.yaml`

`camera_to_ultrasonic_offset_m` (default 0.0) is an **assumption**. Measure how far the
camera's lens sits behind the ultrasonic sensor's front face, along the robot's x axis. The
stop-distance check uses it.

## Tests

```bash
cd src/mission && python3 -m pytest -q test
```

- **`test_dsl.py`** covers the parser and the compiler, on valid and invalid input:
  ambiguity, the stop-distance checks, `repeat` limits and turn normalization.
- **`test_vm.py`** covers the VM:
  - landmark assignment by heading and `rot`;
  - every move sub-state;
  - stale `turn_done`;
  - lost landmark;
  - search timeout;
  - nested `repeat`;
  - pause and resume;
  - e-stop;
  - BLOCKED → resume.
- **`test_integration.py`** runs `missions/example.aru` from start to end on a simulated robot,
  with the real `NavigationCore` and a `FakeMotorDriver`. It adds an obstacle at 0.12 m in the
  middle of a `move` and checks that:
  - the PWM is 0 in that same ultrasonic callback;
  - navigation goes to `WAIT (OBSTACLE)`;
  - the mission blocks on the same instruction, then resumes it (manual and auto) and
    finishes.
