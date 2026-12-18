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

Full example: [`missions/example.aru`](missions/example.aru). More examples are in
[`missions/`](missions/) and in [docs/mission.md](../../docs/mission.md#example-missions). New to
the language? Start with the [guide](#guide-a-mission-step-by-step) and test yourself with the
[quiz](#quiz).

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
| `move NAME forward stop D [tol T] [then turn ±G \| then face G]` | Finds the landmark, centres it, drives until the camera measures `D ± T` metres to it and then, optionally, turns. `T` defaults to the `stop_tol_m` parameter (0.10 m). |
| `turn ±G` | Relative turn. Any value is accepted and normalized to (−180, 180]. `turn 180` and `turn -180` both turn **left**. |
| `face G` | Turns to the absolute yaw `G` (mission frame), the short way round. |
| `wait S` | Stays still (`MODE_STOP`) for `S` seconds. Time spent paused or blocked does not count. |
| `repeat N { ... }` | Repeats the block `N ≥ 1` times. Blocks can be nested. |
| `loop { ... }` | Repeats the block **forever**. It must be the last statement, at the top level (not inside `repeat` or another `loop`). Stop it with `stop`, `pause` or `estop`. |
| `halt` | Ends the mission and puts navigation in `WAIT`. Reaching the end of the file does the same. |

`forward` is the only direction for now. The grammar already reads `backward`, but the
compiler rejects it.

### Stop distance and tolerance (`stop D tol T`)

The camera distance is noisy (about ±1 cm, more at an angle), and the marker may leave the image
when the robot gets close. A single exact threshold makes the robot creep and stop around it.
So a `move` has **arrived** when the distance is within a band, `D ± T`:

```
move FRONT forward stop 0.60 tol 0.10    # arrived anywhere from 0.70 m down to 0.50 m
move FRONT forward stop 0.60             # same band: T is stop_tol_m (0.10 m) by default
move FRONT forward stop 0.60 tol 0.03    # tighter: arrived from 0.63 m
```

- Approaching from far away, the robot stops as soon as it enters the band, that is at `D + T`.
  It never backs up, so being closer than `D − T` also counts as arrived.
- It must stay in the band for `arrived_detections` (3) detections in a row. Once one detection
  is inside, the band's far edge moves out by `stop_hysteresis_m` (0.02 m). This is the
  **hysteresis**: a reading of 0.705 m right after 0.695 m does not restart the count.
- `T` is in metres, `0 ≤ T < D`. The safety checks below use `D`.

### Loops (`loop { ... }`)

```
loop {
    move FRONT forward stop 0.60 then turn 180
    move BACK  forward stop 0.60 then turn 180
}
```

- The body runs, then starts again from its first statement, forever. Nothing after the block
  would ever run, so `loop` must be the last statement of the program and cannot be nested.
- Use `repeat N` when the number of laps is known. A `loop` is not unrolled: it costs one
  instruction more than its body, however long it runs.
- **Yaw drift.** Yaw 0 is set once, at `start`, and the gyro drifts a few degrees per minute. In a
  mission that runs for a long time, give the landmarks a wide `tol` (for example 60°, if the
  landmarks sharing an id are far enough apart) so they are still recognized after the drift.
  Each `move` steers on the camera, so the drift does not bend the path, but it does shift the
  heading the landmarks are matched against.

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
statement     = move | turn | face | wait | repeat | loop | "halt" ;
move          = "move" IDENT direction "stop" NUMBER [ "tol" NUMBER ] [ "then" (turn | face) ] ;
direction     = "forward" ;
turn          = "turn" SIGNED_NUMBER ;
face          = "face" SIGNED_NUMBER ;
wait          = "wait" NUMBER ;
repeat        = "repeat" INTEGER "{" { statement } "}" ;
loop          = "loop" "{" { statement } "}" ;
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
- `tol` of a `move` negative, or not smaller than its `stop`.
- A `loop` that is not the last statement, is inside `repeat` or `loop`, or is empty.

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
4. **ARRIVED.** Reached when the distance is within `D ± T` for `arrived_detections`
   consecutive detections, with the hysteresis described in
   [Stop distance and tolerance](#stop-distance-and-tolerance-stop-d-tol-t). The robot gets
   `MODE_STOP` for 0.3 s.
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

## Command line

Three tools; they are the same on the PC and inside the robot's `autonomy` container (there,
prefix them with `docker compose exec autonomy /entrypoint.sh`).

**`aru_check`: validate files without the robot.** It prints the compiled instructions, or every
error with `file:line:column`, and exits with status 1 on errors (usable in scripts and CI).

```text
$ ros2 run mission aru_check src/mission/missions/out_and_back.aru
src/mission/missions/out_and_back.aru: OK, 3 instructions
    0  line  19  move FRONT forward stop 0.60 tol 0.10 then turn +180
    1  line  20  move BACK forward stop 0.60 tol 0.10 then turn +180
    2  line  18  loop (back to line 18)

$ ros2 run mission aru_check bad.aru
bad.aru:2:1: landmarks 'FRONT' and 'BACK' are ambiguous: same id 0 and their heading +- tol intervals overlap (10 deg apart < 60); separate the headings, reduce tol or give them different rot
bad.aru:4:29: stop 0.20 m is too close for the ultrasonic safety stop: it must be > 0.25 m (release 0.2 + camera-ultrasonic offset 0.0 + margin 0.05); otherwise the obstacle stop halts the robot before the move completes
bad.aru:4:29: stop 0.20 m is too close to see landmark 'FRONT': a 0.193 m marker only fits in the image from 0.49 m (fy 724.15 px, height 360 px, max fill 0.8)
bad.aru:5:10: landmark 'SIDE' is not declared
bad.aru:7:1: this never runs: the 'loop' at line 3 repeats forever ('loop' must be the last statement)
```

Options: `--release` (`obstacle_release_distance_m`), `--offset`
(`camera_to_ultrasonic_offset_m`) and `--marker-size`. Pass the robot's values when they differ
from the defaults. Several files at once: `ros2 run mission aru_check src/mission/missions/*.aru`.

**`aru_repl`: write, send and control missions interactively.**

```text
$ ros2 run mission aru_repl src/mission/missions/out_and_back.aru
  src/mission/missions/out_and_back.aru: 3 instructions
aru_repl: type .aru lines, :help for the commands, :quit to leave.
[robot] connected: IDLE
aru> :send
  robot: 'out_and_back.aru' loaded, 3 instructions (READY: :start)
aru> :start
[robot] STARTING
[robot] RUNNING SEARCH [1/3] line 19: move FRONT forward stop 0.60 tol 0.10 then turn +180
aru> :stop
```

How to run it from the PC or over SSH, and every command:
[docs/mission.md](../../docs/mission.md#sending-a-mission-aru_repl).

**`ros2 topic`: the raw topics, without any tool of this package.**

```bash
ros2 topic pub --once /mission/control std_msgs/String "data: 'load /missions/out_and_back.aru'"
ros2 topic pub --once /mission/control std_msgs/String "data: start"
ros2 topic pub --once /mission/control std_msgs/String "data: stop"
ros2 topic echo /mission/status        # state, instruction, distances, errors
ros2 topic echo /mission/load_result   # answer to every load
```

## Guide: a mission step by step

The task: the robot sits between two walls. It must drive to a marker on the wall in front, turn
around, drive to a marker on the wall behind, turn around, and keep doing it.

**1. Put up the markers and write down their ids.** Print two `DICT_4X4_50` markers with a 19.3 cm
black square (`marker_size_m`). Here: id 0 on the wall in front, id 1 on the wall behind.

**2. Choose the mission frame.** Yaw 0 is wherever the robot faces when you send `start`. Plan to
start it facing the id 0 marker. Angles are counter-clockwise: the wall behind is at 180°.

**3. Declare the landmarks.** One per marker, with the heading the robot has when it faces it:

```
landmark FRONT = aruco(id=0, heading=0)
landmark BACK  = aruco(id=1, heading=180)
```

**4. Pick the stop distance.** At least 0.49 m for a 19.3 cm marker (or the marker leaves the
image), and more than 0.25 m for the ultrasonic stop. 0.60 m with the default tolerance of
0.10 m means arriving between 0.50 and 0.70 m.

**5. Write one lap and check it.** In the REPL each line is checked as you type it:

```
move FRONT forward stop 0.60 then turn 180
move BACK  forward stop 0.60 then turn 180
```

**6. Make it repeat.** A fixed number of laps with `repeat 5 { ... }`, or forever with
`loop { ... }`. With `loop`, widen the landmarks' `tol` so the yaw drift over a long run does not
matter (`tol=60` here: the two landmarks have different ids anyway):

```
landmark FRONT = aruco(id=0, heading=0,   tol=60)
landmark BACK  = aruco(id=1, heading=180, tol=60)

loop {
    move FRONT forward stop 0.60 then turn 180
    move BACK  forward stop 0.60 then turn 180
}
```

**7. Run it.** Place the robot facing FRONT, leave it still for 2 s (gyro calibration), then
`:send` and `:start` in `aru_repl`. Keep `!` (e-stop) at hand. This mission is
[`missions/out_and_back.aru`](missions/out_and_back.aru).

**8. If something goes wrong,** read `mission/status` (`:status` in the REPL):

| You see | Meaning | What to do |
|---|---|---|
| `FAULT: landmark 'X' not found in 30 s` | The search never saw the marker | Check the id, the `heading` and that the marker is lit and in view |
| `BLOCKED (OBSTACLE)` | Something within 0.15 m of the ultrasonic sensor | Clear the path, then `:resume` |
| `SEARCH` right after `APPROACH`, close to the marker | The marker left the image | Increase `stop` or `tol` |
| `navigation did not start (... ready=False)` | Gyro still calibrating, no recent IMU or valid ultrasonic reading, or an obstacle within 0.15 m | Wait 2 s with the robot still; check the sensors (`navigation_node` logs the reason) |

## Quiz

Try to answer before opening the solution. Every answer was checked with the compiler.

**1.** Is `move A forward stop 0.40` valid for a landmark with the default 19.3 cm marker?

<details><summary>Answer</summary>

No. The marker only fits in the image from 0.49 m: `stop 0.40 m is too close to see landmark
'A'`. Use `stop 0.49` or more, or a smaller marker declared with `size=`.
</details>

**2.** With `move A forward stop 0.80 tol 0.15`, where does the robot stop when it comes from far
away?

<details><summary>Answer</summary>

At about 0.95 m: it stops as soon as the distance enters the band 0.80 ± 0.15 (0.65 to 0.95 m).
</details>

**3.** Which way does `turn -180` turn?

<details><summary>Answer</summary>

Left. Every turn is normalized to (−180, 180], and −180 becomes +180, which is counter-clockwise.
</details>

**4.** Are `aruco(id=2, heading=0)` and `aruco(id=2, heading=90)` ambiguous with the default
`tol` (30°)? And with `tol=50` on both?

<details><summary>Answer</summary>

With 30° they are fine: the windows 0 ± 30 and 90 ± 30 do not overlap (90° apart ≥ 60°). With
50° they overlap (90° < 100°) and the compiler rejects them, unless both set different `rot`.
</details>

**5.** What is wrong here?

```
loop { move A forward stop 0.6 }
halt
```

<details><summary>Answer</summary>

`halt` never runs, because the loop never ends: `this never runs: the 'loop' at line 1 repeats
forever`. `loop` must be the last statement. Remove `halt`, or use `repeat N`.
</details>

**6.** How many instructions do these compile to?
`repeat 3 { move A forward stop 0.6 turn 90 }` and `loop { turn 90 wait 1 }`

<details><summary>Answer</summary>

6 and 3. `repeat` is unrolled (3 × 2). `loop` is not: its body (2) plus one jump back.
</details>

**7.** An obstacle stops the robot in the middle of a `move`. After `:resume`, does the robot skip
to the next instruction?

<details><summary>Answer</summary>

No. A `move` is never skipped and never counted as done. It resumes from ALIGN if the landmark
is in view, or from SEARCH if not.
</details>

**8.** You start the mission with the robot facing a window. Where is `heading=90`?

<details><summary>Answer</summary>

90° to the left of the window. Yaw 0 is the robot's heading at `start`, whatever is in front of
it.
</details>

**9.** Write a mission that goes back and forth forever between landmark A (id 2, in front) and
landmark B (id 2, behind), waiting 5 s at each one.

<details><summary>Answer</summary>

```
landmark A = aruco(id=2, heading=0)
landmark B = aruco(id=2, heading=180)

loop {
    move A forward stop 0.6 then turn 180
    wait 5
    move B forward stop 0.6 then turn 180
    wait 5
}
```

Same id, but 180° apart: not ambiguous. It compiles to 5 instructions.
</details>

**10.** Why is `move A forward stop 0.6 tol 0.6` rejected?

<details><summary>Answer</summary>

The tolerance must be smaller than the stop distance: `tol 0.6 m must be smaller than stop 0.6
m`. A band of 0.6 ± 0.6 would include touching the marker.
</details>
