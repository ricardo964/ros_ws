# The `.aru` mission language

A mission is a text file (`*.aru`) that tells the robot which ArUco landmarks to drive to and
how to turn between them. `mission_node` compiles it, checks it against the robot's safety
parameters and runs it.

```
# Comments start with '#'
landmark INICIO  = aruco(id=0, heading=0,   tol=30)
landmark RETORNO = aruco(id=0, heading=180, tol=30)        # same id, different landmark
landmark ESQ_A   = aruco(id=7, heading=90,  tol=25, rot=180)

move INICIO  forward stop 0.60 then turn +90
move ESQ_A   forward stop 0.60 then face 180
wait 2.0
move RETORNO forward stop 0.60 then turn 180
repeat 2 {
    move INICIO  forward stop 0.60 then turn 180
    move RETORNO forward stop 0.60 then turn -180
}
halt
```

Full example: [`missions/example.aru`](missions/example.aru).

## Conventions

- **Units.** Distances in metres, times in seconds, angles in **degrees** in the file. They are
  converted to radians when the file is compiled.
- **Angles follow REP-103.** Positive is counter-clockwise, to the left. `turn +90` turns 90° to
  the left and `turn -90` to the right.
- **Mission frame.** Yaw 0 is the robot's heading when the mission is **started**. Every
  `heading` and `face` angle is measured in this frame. Pausing, or a stop caused by an
  obstacle, does not reset it; a new `start` after `stop`, `DONE` or `FAULT` does.
- **Yaw drifts.** Without a magnetometer the gyro yaw drifts by a few degrees per minute. Each
  `move` steers on the bearing the camera measures to the marker, so a landmark corrects the
  heading. Long sequences of `turn` and `face` with no `move` between them accumulate the drift.

## Statements

| Statement | Meaning |
|---|---|
| `landmark NAME = aruco(id=N, heading=G [, tol=G] [, rot=R] [, size=M])` | Declares a landmark. Declarations must come before every other statement. |
| `move NAME forward stop D [then turn ±G \| then face G]` | Finds the landmark, centres it, drives until the camera measures `D` metres to it and then, optionally, turns. |
| `turn ±G` | Relative turn. Any value is accepted and normalized to (−180, 180]. `turn 180` and `turn -180` both turn **left**. |
| `face G` | Turns to the absolute yaw `G` (mission frame), the short way round. |
| `wait S` | Stays still (`MODE_STOP`) for `S` seconds. Time spent paused or blocked does not count. |
| `repeat N { ... }` | Repeats the block `N ≥ 1` times. Blocks can be nested. |
| `halt` | Ends the mission and puts navigation in `WAIT`. Reaching the end of the file does the same. |

`forward` is the only direction for now. The grammar already reads `backward`, but the
compiler rejects it.

### Landmarks

The same ArUco id may be placed in several spots, for example id 0 in front of the start and
another id 0 behind it, 180° away. These are **different landmarks**, which is why `move` takes
a landmark name and never a bare id.

| Key | Required | Meaning |
|---|---|---|
| `id` | yes | ArUco id, an integer in 0–49 (`DICT_4X4_50`). |
| `heading` | yes | Yaw of the robot (mission frame, degrees) when it faces the marker. |
| `tol` | no | A detection belongs to this landmark only if `|wrap(yaw + bearing − heading)| < tol`. Must be in (0, 90]. Default: the `default_landmark_tol_deg` parameter (30). |
| `rot` | no | The marker's rotation in the image plane (0/90/180/270, counter-clockwise as seen by the camera). When it is set, only detections with that rotation are accepted. |
| `size` | no | Side of the black square, in metres. Defaults to `marker_size_m` (0.193). When it differs, the measured distance is rescaled: `d_real = d_measured × size / marker_size_m`. |

When the robot sees the same landmark more than once in a frame, the detection with the
smallest `|bearing|` is used.

## Grammar (EBNF)

```
program       = { landmark_decl } { statement } ;
landmark_decl = "landmark" IDENT "=" "aruco" "(" kv { "," kv } ")" ;
kv            = ("id"|"heading"|"tol"|"rot"|"size") "=" NUMBER ;
statement     = move | turn | face | wait | repeat | "halt" ;
move          = "move" IDENT direction "stop" NUMBER [ "then" (turn | face) ] ;
direction     = "forward" ;
turn          = "turn" SIGNED_NUMBER ;
face          = "face" SIGNED_NUMBER ;
wait          = "wait" NUMBER ;
repeat        = "repeat" INTEGER "{" { statement } "}" ;
```

Statements are separated by whitespace; line breaks carry no meaning. Keywords are lowercase.
Identifiers are `[A-Za-z_][A-Za-z0-9_]*` and may not be keywords.

## Checks

All errors are reported at once, each as `line:column: message`. Syntax errors and semantic
errors come out together, and nothing runs while any error remains.

- A landmark that is used but not declared, or declared twice.
- `id` outside 0–49, `rot` not one of 0/90/180/270, `tol` outside (0, 90], or `size` ≤ 0.
- **Ambiguous landmarks.** Two landmarks with the same `id` whose `heading ± tol` intervals
  overlap are rejected, unless both set a `rot` and the two values differ.
- **Stop distance vs. the ultrasonic safety stop.** The rule is
  `stop D > obstacle_release_distance_m + camera_to_ultrasonic_offset_m + stop_safety_margin_m`.
  With the defaults (0.20 + 0.00 + 0.05) that means `D > 0.25 m`. When the marker is on a wall,
  a smaller `D` lets the obstacle stop halt the robot before it gets there, and the mission
  would stay blocked. This is an error, not a warning, and the safety stop is never relaxed to
  make room for it.
- **Stop distance vs. the camera.** The whole marker must fit in the image:
  `D ≥ size × camera_fy_px / (max_marker_fill × image_height_px)`. For a 0.193 m marker on the
  C270 at 640×360 this is **0.49 m**. Closer than that the marker leaves the frame, the
  landmark is lost and the `move` can never finish.
- `repeat 0`, `wait` ≤ 0, and programs that grow past `max_instructions` once every `repeat` is
  expanded.

Check a file without the robot:

```bash
ros2 run mission aru_check src/mission/missions/example.aru --offset 0.03
```

It prints the compiled instructions, or the errors. It exits with status 1 when there are
errors.

## How `move NAME forward stop D then turn G` runs

1. **SEARCH.** The landmark is not in view. The robot stays still for 0.3 s to look, then turns
   to the landmark's `heading` and sweeps `heading ± search_sweep_deg`. After
   `search_timeout_s` the mission goes to `FAULT`.
2. **ALIGN.** The landmark is in view. The robot turns in place to
   `target_yaw = yaw(image time) + bearing` until `|bearing| < align_tol_deg`.
3. **APPROACH.** `MODE_HOLD_HEADING` towards `target_yaw`, which is updated with every
   detection. Speed is `approach_gain × (distance − D)`, saturated to `[v_min, v_max]`; the
   safety gate may reduce it further.
   - If the landmark is lost for less than `lost_timeout_s`, the robot keeps the last
     `target_yaw` at half speed.
   - If it is lost for longer, the robot goes back to SEARCH.
4. **ARRIVED.** Reached when `distance ≤ D + stop_tol_m` for `arrived_detections` consecutive
   detections. The robot gets `MODE_STOP` for 0.3 s.
5. **TURN** (only with `then`). The target is `yaw on arrival + G`, or `G` for `face`. The step
   ends when navigation reports `turn_done` for that target. Turns larger than 135° go through
   their midpoint first, so `turn 180` really turns left.
6. The program counter moves to the next instruction.

## Control and status

Commands are sent to `mission/control` (`std_msgs/String`):

```bash
ros2 topic pub --once /mission/control std_msgs/String "data: 'load /missions/example.aru'"
ros2 topic pub --once /mission/control std_msgs/String "data: start"
ros2 topic pub --once /mission/control std_msgs/String "data: pause"    # also: resume, stop, estop
ros2 topic echo /mission/status
```

| Command | Effect |
|---|---|
| `load <path>` | Compiles and loads a mission. It is refused while a mission is running, paused or blocked; send `stop` first. |
| `start` | Starts from the first instruction and resets yaw 0. If the mission is paused or blocked, it resumes instead. |
| `pause` / `resume` | Pause, and resume the current instruction. |
| `stop` | Stops the mission and navigation, and clears an e-stop. The program stays loaded. |
| `estop` | Emergency stop. Recover with `stop`, then `start`. |

**Blocked.** Navigation can stop on its own: an obstacle, or a watchdog on the IMU, the
ultrasonic sensor, the commands or the motor driver. The mission then goes to `BLOCKED`. It
keeps the program counter and the yaw reference and sends only `MODE_STOP`.

**Resume.** With `obstacle_resume_mode: manual` (the default), send `resume` (or `start`) once
the path is clear. With `auto`, navigation resumes by itself after an obstacle. Watchdog stops
always need a manual `resume`. A `move` resumes from ALIGN if its landmark is in view and from
SEARCH otherwise; it is never counted as done and never skipped. After `blocked_timeout_s` the
mission goes to `FAULT`.
