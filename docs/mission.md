# Package `mission`: `mission_node`

The decision layer. It runs `.aru` missions built on ArUco landmarks, and turns the camera's
measurements into set-points for `navigation_node` (`nav/command`, `nav/control`). The language,
its checks and how each instruction runs are described in
[src/mission/LANGUAGE.md](../src/mission/LANGUAGE.md).

| Module | Content |
|---|---|
| `dsl/parser.py` | Lexer and recursive-descent parser. Collects every syntax error, with line:column. |
| `dsl/compiler.py` | Semantic checks (landmarks, ambiguity, stop distance vs. ultrasonic and camera); unrolls `repeat` into a flat instruction list; a `loop` becomes its body plus a jump back |
| `dsl/check.py` | `aru_check` command-line validator |
| `repl.py` | `aru_repl`'s pure logic: the mission being typed, checked chunk by chunk |
| `aru_repl.py` | `aru_repl`: interactive client that sends missions from the PC |
| `vm.py` | `MissionVM`: program counter, SEARCH / ALIGN / APPROACH / ARRIVED / TURN, BLOCKED and resume. Pure Python. |
| `mission_node.py` | ROS adapter |

## Topics

| Topic | Type | Direction |
|---|---|---|
| `mission/source` | `robot_interfaces/MissionSource` | in: a whole `.aru` program as text (reliable, transient_local: a `mission_node` that starts later still gets the last one, loaded but not started) |
| `mission/control` | `std_msgs/String` | in: `start`, `pause`, `resume`, `stop`, `estop`, `load <path>` (a file on the robot) |
| `mission/load_result` | `robot_interfaces/MissionLoadResult` | out: the answer to every `mission/source` or `load`: ok, instruction count, errors with line:column |
| `nav/state` | `robot_interfaces/NavState` | in |
| `aruco/detections` | `robot_interfaces/ArucoDetectionArray` | in |
| `nav/command` | `robot_interfaces/NavCommand` | out: every tick (30 Hz, plus one per camera frame) |
| `nav/control` | `std_msgs/String` | out |
| `mission/status` | `robot_interfaces/MissionStatus` | out: state, substate, instruction index and source line, target landmark, camera and ultrasonic distances, errors |

## Sending a mission: `aru_repl`

`aru_repl` is a read-eval-print loop for missions. You type `.aru` lines; each one is compiled
at once and kept only if the mission still compiles (a `repeat N {` block is read until its
`}`). `:send` publishes the whole program on `mission/source`, and `mission_node` answers on
`mission/load_result`. It compiles the program again with the robot's own parameters and has the
last word.

### How to run it

There are two ways. Option A needs ROS 2 on the PC, option B only SSH.

**Option A: on the PC, over the network.** RViz runs on the PC as well. One-time setup:

1. Install ROS 2 Lyrical on the PC (the same distribution as the robot's image).
2. Build the packages the REPL needs:

   ```bash
   cd ~/Desktop/robotbox/ros_ws        # this repository on the PC
   source /opt/ros/lyrical/setup.bash
   colcon build --symlink-install --packages-up-to mission robotbox_bringup
   ```

Then, in every new terminal:

```bash
source /opt/ros/lyrical/setup.bash
source ~/Desktop/robotbox/ros_ws/install/setup.bash
export ROS_DOMAIN_ID=0                   # the robot's (docker-compose.yml: ROS_DOMAIN_ID, 0 by default)
unset ROS_AUTOMATIC_DISCOVERY_RANGE      # LOCALHOST would hide the robot

ros2 topic list | grep mission           # robot reachable? /mission/status must be listed
ros2 run mission aru_repl                # empty mission
ros2 run mission aru_repl src/mission/missions/out_and_back.aru   # starts from a file
```

- The PC and the Pi must be on the same network. The containers use the host network, so DDS
  discovery (UDP multicast) reaches them directly.
- If `ros2 topic list` does not show the robot, check `ROS_DOMAIN_ID` on both sides and the PC's
  firewall (for example `sudo ufw status`): DDS uses UDP ports 7400 and up.

**Option B: on the robot, over SSH.** Nothing to install on the PC. The REPL runs inside the
`autonomy` container:

```bash
ssh -t repo@192.168.0.23 'cd ros_ws && docker compose exec autonomy /entrypoint.sh ros2 run mission aru_repl'
ssh -t repo@192.168.0.23 'cd ros_ws && docker compose exec autonomy /entrypoint.sh ros2 run mission aru_repl /missions/shuttle.aru'
```

- `-t` gives the REPL a terminal (line editing and history).
- Paths are inside the container. `/missions` is the robot's `~/ros_ws/src/mission/missions`,
  mounted read-only, so `:open /missions/x.aru` works but `:save` must use another folder, such
  as `/tmp`.

### A session

```text
$ ros2 run mission aru_repl
aru_repl: type .aru lines, :help for the commands, :quit to leave.
[robot] connected: IDLE
aru> landmark FRONT = aruco(id=0, heading=0)
aru> landmark BACK = aruco(id=1, heading=180)
aru> move FRONT forward stop 0.3
  error: col 25: stop 0.3 m is too close to see landmark 'FRONT': a 0.193 m marker only fits in the image from 0.49 m (...)
  (not added)
aru> move FRONT forward stop 0.60 then turn 180
aru> move BACK forward stop 0.60 then face 0
aru> :list
    1  landmark FRONT = aruco(id=0, heading=0)
    2  landmark BACK = aruco(id=1, heading=180)
    3  move FRONT forward stop 0.60 then turn 180
    4  move BACK forward stop 0.60 then face 0
aru> :send
  robot: 'repl' loaded, 2 instructions (READY: :start)
aru> :start
[robot] STARTING
[robot] RUNNING SEARCH [1/2] line 3: move FRONT forward stop 0.60 then turn +180
[robot] RUNNING ALIGN [1/2] line 3: move FRONT forward stop 0.60 then turn +180
[robot] RUNNING APPROACH [1/2] line 3: move FRONT forward stop 0.60 then turn +180  cam 1.84 m us 1.90 m
aru> :pause
[robot] PAUSED [1/2] line 3: move FRONT forward stop 0.60 then turn +180
aru> :resume
...
aru> :save mission.aru
  saved mission.aru
aru> :quit
```

`:help` lists the commands. Before `:start`, the robot must
have been still for the gyro calibration (2 s after `autonomy` starts), and face the direction
the mission calls heading 0.

| Command | |
|---|---|
| `:list`, `:program` | the mission as text, the compiled instructions |
| `:undo`, `:clear` | remove the last line or block, empty the mission |
| `:open FILE`, `:save FILE` | read or write a `.aru` file (on the machine the REPL runs on) |
| `:send`, `:run` | send the mission (READY, the robot does not move); send and start |
| `:start` `:pause` `:resume` `:stop` `:estop` (or `!`) | `mission/control` |
| `:status`, `:watch on\|off` | last `mission/status`; print the robot's state changes |
| `:quit` / Ctrl-D | leave; a running mission keeps running |
| Ctrl-C | drop the line or block being typed |

- The local check uses `--release`, `--offset` and `--marker-size` (defaults as on the robot).
- The REPL is a remote control, not a safety device. The ultrasonic stop runs on the robot
  regardless, and losing the network does not stop a running mission: use `!` or `:stop` while
  the robot is reachable, or lift it.

## Example missions

The language itself, with a step-by-step guide, command-line examples and a quiz, is in
[src/mission/LANGUAGE.md](../src/mission/LANGUAGE.md).

They are in [`src/mission/missions/`](../src/mission/missions/), and every one compiles (a test
checks it). Open them in the REPL with `:open`, or start it with the file as its argument.
Measure where your markers are and change `id`, `heading` and `stop` to match the room.

**`out_and_back.aru`.** Drive to a marker in front, turn around, drive to one behind, turn
around, **forever** (`loop`). Each `move` arrives within 0.60 ± 0.10 m (`tol`), and the
landmarks' `tol=60` absorbs the gyro drift of a long run:

```
landmark FRONT = aruco(id=0, heading=0,   tol=60)
landmark BACK  = aruco(id=1, heading=180, tol=60)

loop {
    move FRONT forward stop 0.60 tol 0.10 then turn 180    # about-turn (turn 180 turns left)
    move BACK  forward stop 0.60 tol 0.10 then turn 180
}
```

**`square_patrol.aru`.** One marker per wall, three laps counter-clockwise:

```
landmark EAST  = aruco(id=1, heading=0)
landmark NORTH = aruco(id=2, heading=90)
landmark WEST  = aruco(id=3, heading=180)
landmark SOUTH = aruco(id=4, heading=-90)

repeat 3 {
    move EAST  forward stop 0.70 then turn +90
    move NORTH forward stop 0.70 then turn +90
    move WEST  forward stop 0.70 then turn +90
    move SOUTH forward stop 0.70 then turn +90
}
halt
```

**`shuttle.aru`.** Back and forth between two stations, with a wait at each one. Both stations
use id 5; `heading`, and `rot` (one marker mounted upside down), tell them apart:

```
landmark STATION_A = aruco(id=5, heading=0,   tol=30, rot=0)
landmark STATION_B = aruco(id=5, heading=180, tol=30, rot=180)

repeat 5 {
    move STATION_A forward stop 0.55 then turn 180
    wait 3.0
    move STATION_B forward stop 0.55 then turn 180
    wait 3.0
}
halt
```

**`small_marker_dock.aru`.** A 10 cm marker (`size=0.10`). Its distances are rescaled, and it
fits in the image closer up, so a stop of 0.30 m is allowed (a 19.3 cm marker needs 0.49 m):

```
landmark HALL = aruco(id=8, heading=0)
landmark DOCK = aruco(id=9, heading=90, tol=20, size=0.10)

move HALL forward stop 0.80 then face 90
move DOCK forward stop 0.30
halt
```

**`turn_test.aru`.** Turns only, no markers: for tuning the `TURN_IN_PLACE` PID
([navigation.md](navigation.md)). Nothing corrects the gyro drift, so the final `face 0` shows
how much the yaw drifted:

```
turn +90
wait 1.0
turn +90
wait 1.0
turn -180          # normalized to 180: turns left
wait 1.0
face -90
wait 1.0
face 0
halt
```

**`example.aru`.** All the features together: the same id as two landmarks, `rot`, `face`,
`wait` and a `repeat`. Its layout is drawn in the file, and the integration test runs it on a
simulated robot.

## Running a mission from a file on the robot

```bash
docker compose up -d camera sensors motor autonomy
ros2 topic pub --once /mission/control std_msgs/String "data: 'load /missions/example.aru'"
ros2 topic pub --once /mission/control std_msgs/String "data: start"
ros2 topic echo /mission/status
```

- **Where the files come from.** `src/mission/missions/` is mounted at `/missions` in the
  `autonomy` container, so editing a mission needs no rebuild.
- **Check a file first:** `docker compose exec autonomy /entrypoint.sh ros2 run mission aru_check /missions/example.aru`.
- **Before `start`**, the robot must have stood still for the gyro calibration (2 s after
  `navigation_node` starts). It must also face the direction the mission calls `heading=0`.

## Parameters: `config/mission.yaml`

`camera_to_ultrasonic_offset_m` (default 0.0) is an **assumption**. Measure how far the
camera's lens sits behind the ultrasonic sensor's front face, along the robot's x axis. The
stop-distance check uses it.

`stop_tol_m` (0.10 m) is the default arrival band of a `move` (`stop D ± tol`), and
`stop_hysteresis_m` (0.02 m) how far its edge moves out once a detection is inside. A `move` can
set its own band with `tol`.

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
