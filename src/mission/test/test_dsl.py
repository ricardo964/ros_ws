import math
import os

import pytest

from mission.dsl.compiler import (CompileConfig, HaltInstr, MoveInstr, TurnInstr, WaitInstr,
                                  compile_source, normalize_deg)
from mission.dsl.parser import Face, MissionError, Move, Repeat, Turn, parse

EXAMPLE = os.path.join(os.path.dirname(__file__), "..", "missions", "example.aru")
HEADER = """
landmark A = aruco(id=0, heading=0, tol=30)
landmark B = aruco(id=0, heading=180, tol=30)
landmark C = aruco(id=7, heading=90, tol=25, rot=180, size=0.10)
"""


def errors_of(source, config=None):
    with pytest.raises(MissionError) as info:
        compile_source(source, config)
    return [str(d) for d in info.value.diagnostics]


# --- parser ----------------------------------------------------------------------------------

def test_parse_full_grammar():
    program = parse(HEADER + """
# comment
move A forward stop 0.6 then turn +90
move B forward stop 0.6 then face -45   # trailing comment
turn -30
face 180
wait 2.5
repeat 2 {
    move A forward stop 0.6
    repeat 3 { turn 20 }
}
halt
""")
    assert [lm.name for lm in program.landmarks] == ["A", "B", "C"]
    assert program.landmarks[2].params["rot"].value == 180
    move = program.statements[0]
    assert isinstance(move, Move) and isinstance(move.then, Turn)
    assert move.then.angle.value == 90
    assert isinstance(program.statements[1].then, Face)
    repeat = program.statements[5]
    assert isinstance(repeat, Repeat) and isinstance(repeat.body[1], Repeat)


def test_example_file_compiles():
    with open(EXAMPLE, encoding="utf-8") as handle:
        program = compile_source(handle.read())
    assert len(program) == 9
    assert isinstance(program[0], MoveInstr) and program[0].landmark.name == "INICIO"
    assert isinstance(program[2], WaitInstr)
    assert isinstance(program[-1], HaltInstr)
    assert program[4].line == program[6].line      # unrolled repeat keeps the source line


@pytest.mark.parametrize("source, expected", [
    ("move A forward 0.6", "1:16: expected 'stop', found '0.6'"),
    ("turn", "1:5: expected an angle in degrees, found end of file"),
    ("wait -2", "1:6: a time in seconds cannot be negative"),
    ("repeat 1.5 { halt }", "1:8: a repeat count must be an integer"),
    ("repeat 2 { halt", "1:16: 'repeat' at 1:1 is missing its '}', found end of file"),
    ("halt }", "1:6: '}' without a matching 'repeat {' or 'loop {', found '}'"),
    ("jump 3", "1:1: expected a statement (move, turn, face, wait, repeat, loop, halt), "
               "found 'jump'"),
    ("landmark X = aruco(id=1, colour=3)", "1:26: expected one of id, heading, tol, rot, size"),
    ("move A forward stop 0.6 then wait 1", "1:30: expected 'turn' or 'face' after 'then'"),
    ("turn 9 $", "1:8: unexpected character '$'"),
])
def test_syntax_errors(source, expected):
    errors = errors_of(source)
    assert any(e.startswith(expected) for e in errors), errors


def test_every_error_reported_at_once():
    errors = errors_of(HEADER + """
move A forward 0.6
move Z forward stop 0.6
wait 0
turn
""")
    assert len(errors) == 4
    # lines 6-8, and the missing angle of "turn" is reported at the end of file (line 10)
    assert [e.split(":")[0] for e in errors] == ["6", "7", "8", "10"]


def test_landmark_after_statements():
    errors = errors_of("halt\nlandmark A = aruco(id=1, heading=0)")
    assert "2:1: landmark declarations must come before the statements" in errors


# --- semantic validation ---------------------------------------------------------------------

@pytest.mark.parametrize("decl, message", [
    ("aruco(id=50, heading=0)", "id must be an integer in 0..49"),
    ("aruco(id=-1, heading=0)", "id must be an integer in 0..49"),
    ("aruco(id=1.5, heading=0)", "id must be an integer in 0..49"),
    ("aruco(id=1, heading=0, tol=0)", "tol must be in (0, 90]"),
    ("aruco(id=1, heading=0, tol=91)", "tol must be in (0, 90]"),
    ("aruco(id=1, heading=0, rot=45)", "rot must be one of 0, 90, 180, 270"),
    ("aruco(id=1, heading=0, size=0)", "size must be > 0"),
    ("aruco(heading=0)", "needs 'id='"),
    ("aruco(id=1)", "needs 'heading='"),
])
def test_invalid_landmarks(decl, message):
    errors = errors_of(f"landmark X = {decl}\nhalt")
    assert any(message in e for e in errors), errors


def test_duplicate_and_undeclared_landmarks():
    errors = errors_of("landmark A = aruco(id=1, heading=0)\nlandmark A = aruco(id=2, heading=90)\n"
                       "move Q forward stop 0.6")
    assert any("'A' declared twice" in e for e in errors)
    assert any("3:6: landmark 'Q' is not declared" in e for e in errors)


def test_same_id_ambiguity():
    overlapping = ("landmark A = aruco(id=0, heading=0, tol=30)\n"
                   "landmark B = aruco(id=0, heading=50, tol=30)\nhalt")
    assert any("ambiguous" in e for e in errors_of(overlapping))
    # same id 180 deg apart (the user's case): fine
    compile_source("landmark A = aruco(id=0, heading=0, tol=30)\n"
                   "landmark B = aruco(id=0, heading=180, tol=30)\nhalt")
    # overlap across +-180
    wrap_overlap = ("landmark A = aruco(id=0, heading=170, tol=20)\n"
                    "landmark B = aruco(id=0, heading=-170, tol=20)\nhalt")
    assert any("ambiguous" in e for e in errors_of(wrap_overlap))
    # overlapping but told apart by a different rot on both
    compile_source("landmark A = aruco(id=0, heading=0, tol=30, rot=0)\n"
                   "landmark B = aruco(id=0, heading=20, tol=30, rot=180)\nhalt")
    # rot on only one of them is not enough
    one_rot = ("landmark A = aruco(id=0, heading=0, tol=30, rot=0)\n"
               "landmark B = aruco(id=0, heading=20, tol=30)\nhalt")
    assert any("ambiguous" in e for e in errors_of(one_rot))


def test_stop_distance_vs_ultrasonic():
    config = CompileConfig(obstacle_release_distance_m=0.20, camera_to_ultrasonic_offset_m=0.10,
                           stop_safety_margin_m=0.05, max_marker_fill=0.0)
    errors = errors_of(HEADER + "move A forward stop 0.30", config)
    assert any("too close for the ultrasonic safety stop" in e and "> 0.35" in e for e in errors)
    compile_source(HEADER + "move A forward stop 0.36", config)


def test_stop_distance_vs_marker_in_view():
    errors = errors_of(HEADER + "move A forward stop 0.40")   # 0.193 m marker needs >= 0.49 m
    assert any("too close to see landmark 'A'" in e for e in errors)
    compile_source(HEADER + "move C forward stop 0.40")       # C is a 0.10 m marker


def test_backward_reserved():
    errors = errors_of(HEADER + "move A backward stop 0.6")
    assert any("'backward' is not supported yet" in e for e in errors)


def test_repeat_zero_and_expansion_limit():
    assert any("repeat count must be >= 1" in e for e in errors_of("repeat 0 { halt }"))
    config = CompileConfig(max_instructions=100)
    errors = errors_of("repeat 20 { repeat 20 { turn 10 } }", config)
    assert any("expands to 400 instructions (limit 100)" in e for e in errors)


def test_nested_repeat_unrolls_in_order():
    program = compile_source("repeat 2 { turn 10 repeat 2 { turn 20 } } turn 30")
    angles = [round(math.degrees(i.spec.angle_rad)) for i in program]
    assert angles == [10, 20, 20, 10, 20, 20, 30]


@pytest.mark.parametrize("degrees, expected", [
    (90, 90), (-90, -90), (180, 180), (-180, 180), (270, -90), (360, 0), (-45, -45), (540, 180)])
def test_turn_normalization(degrees, expected):
    assert normalize_deg(degrees) == pytest.approx(expected)


def test_compiled_values():
    program = compile_source(HEADER + "move C forward stop 0.6 then turn -45\nface 90\nwait 1.5")
    move, face, wait = program
    assert move.landmark.id == 7 and move.landmark.rot == 180
    assert move.landmark.heading_rad == pytest.approx(math.pi / 2)
    assert move.landmark.tol_rad == pytest.approx(math.radians(25))
    assert move.landmark.scale(0.193) == pytest.approx(0.10 / 0.193)
    assert move.then.angle_rad == pytest.approx(math.radians(-45)) and not move.then.absolute
    assert move.text == "move C forward stop 0.6 then turn -45"
    assert isinstance(face, TurnInstr) and face.spec.absolute
    assert wait.seconds == 1.5


def test_every_shipped_mission_compiles():
    import glob
    import os

    from mission.dsl.compiler import compile_source as compile_mission
    folder = os.path.join(os.path.dirname(__file__), "..", "missions")
    paths = sorted(glob.glob(os.path.join(folder, "*.aru")))
    assert len(paths) >= 5
    for path in paths:
        with open(path, encoding="utf-8") as handle:
            assert compile_mission(handle.read()), path


# --- loop and stop tolerance -----------------------------------------------------------------

def test_loop_compiles_to_body_and_jump_back():
    from mission.dsl.compiler import JumpInstr
    program = compile_source(HEADER + "wait 1\nloop {\n  move A forward stop 0.6 then turn 180\n"
                                      "  repeat 2 { turn 10 }\n}")
    assert [type(i).__name__ for i in program] == ["WaitInstr", "MoveInstr", "TurnInstr",
                                                   "TurnInstr", "JumpInstr"]
    jump = program[-1]
    assert isinstance(jump, JumpInstr) and jump.target == 1 and jump.line == 6


def test_loop_must_be_last_and_top_level():
    errors = errors_of("loop { turn 90 }\nhalt")
    assert any(e.startswith("2:1: this never runs") for e in errors)
    errors = errors_of("repeat 2 { loop { turn 90 } }")
    assert any("'loop' must be at the top level" in e for e in errors)
    errors = errors_of("loop { loop { turn 90 } }")
    assert any("'loop' must be at the top level" in e for e in errors)
    assert any("empty loop block" in e for e in errors_of("loop { }"))


def test_loop_syntax_errors():
    assert any("'loop' at 1:1 is missing its '}'" in e for e in errors_of("loop { turn 90"))
    assert any("expected '{'" in e for e in errors_of("loop turn 90"))


def test_stop_tolerance_default_and_per_move():
    default, explicit = compile_source(HEADER + "move A forward stop 0.6\n"
                                                "move B forward stop 0.6 tol 0.05 then turn 180")
    assert default.stop_tol_m == pytest.approx(0.10)
    assert explicit.stop_tol_m == pytest.approx(0.05)
    assert explicit.text == "move B forward stop 0.6 tol 0.05 then turn +180"
    config = CompileConfig(default_stop_tol_m=0.03)
    assert compile_source(HEADER + "move A forward stop 0.6", config)[0].stop_tol_m == 0.03


def test_stop_tolerance_errors():
    assert any("tol 0.7 m must be smaller than stop 0.6 m" in e
               for e in errors_of(HEADER + "move A forward stop 0.6 tol 0.7"))
    assert any("cannot be negative" in e
               for e in errors_of(HEADER + "move A forward stop 0.6 tol -0.1"))
