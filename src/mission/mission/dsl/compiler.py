"""Semantic validation and compilation of a parsed .aru program into a flat instruction list.

Every semantic error is collected (with line:column) and raised together as MissionError.
`repeat` blocks are unrolled: the VM then only needs a program counter. A `loop` block becomes
its body followed by a JumpInstr back to the body's first instruction.
"""

import math
from dataclasses import dataclass

from mission.dsl.parser import (Diagnostic, Face, Halt, LandmarkDecl, Loop, MissionError, Move,
                                Number, Parser, Pos, Program, Repeat, Statement, Turn, Wait)

VALID_ROTATIONS = (0, 90, 180, 270)


@dataclass(frozen=True)
class CompileConfig:
    default_tol_deg: float = 30.0
    # a move has arrived when the camera distance is within stop +- tol (tol given per move
    # with 'tol', otherwise this)
    default_stop_tol_m: float = 0.10
    marker_size_m: float = 0.193            # what aruco_processing_node assumes for every marker
    # stop D (camera distance) must leave the ultrasonic reading above the release distance:
    # D > obstacle_release_distance_m + camera_to_ultrasonic_offset_m + stop_safety_margin_m
    obstacle_release_distance_m: float = 0.20
    camera_to_ultrasonic_offset_m: float = 0.0  # + = camera behind the ultrasonic sensor
    stop_safety_margin_m: float = 0.05
    # the whole marker must fit in the image at the stop distance (0 disables the check):
    # D >= size * fy / (max_marker_fill * image_height)
    camera_fy_px: float = 724.15
    image_height_px: int = 360
    max_marker_fill: float = 0.8
    max_instructions: int = 10_000

    def min_stop_for_ultrasonic(self) -> float:
        return (self.obstacle_release_distance_m + self.camera_to_ultrasonic_offset_m
                + self.stop_safety_margin_m)

    def min_visible_distance(self, size_m: float) -> float:
        if self.max_marker_fill <= 0.0 or self.image_height_px <= 0:
            return 0.0
        return size_m * self.camera_fy_px / (self.max_marker_fill * self.image_height_px)


# --- compiled program ------------------------------------------------------------------------

@dataclass(frozen=True)
class Landmark:
    name: str
    id: int
    heading_rad: float      # robot yaw (mission frame) when looking at the marker
    tol_rad: float
    rot: int | None         # required in-plane rotation of the detection, None = any
    size_m: float

    def scale(self, marker_size_m: float) -> float:
        """Factor for distances measured assuming marker_size_m."""
        return self.size_m / marker_size_m


@dataclass(frozen=True)
class TurnSpec:
    angle_rad: float
    absolute: bool          # False: relative (turn), True: absolute yaw (face)


@dataclass(frozen=True)
class MoveInstr:
    landmark: Landmark
    stop_m: float
    then: TurnSpec | None
    line: int
    text: str
    stop_tol_m: float = 0.10    # arrived within stop_m +- stop_tol_m


@dataclass(frozen=True)
class TurnInstr:
    spec: TurnSpec
    line: int
    text: str


@dataclass(frozen=True)
class WaitInstr:
    seconds: float
    line: int
    text: str


@dataclass(frozen=True)
class HaltInstr:
    line: int
    text: str


@dataclass(frozen=True)
class JumpInstr:
    """End of a loop body: continue at `target` (the body's first instruction)."""
    target: int
    line: int
    text: str


Instr = MoveInstr | TurnInstr | WaitInstr | HaltInstr | JumpInstr


def normalize_deg(degrees: float) -> float:
    """(-180, 180]; +-180 is +180 (left, by convention)."""
    wrapped = math.remainder(degrees, 360.0)
    return 180.0 if wrapped == -180.0 else wrapped


def _signed(number: Number) -> str:
    return number.text if number.text[0] in "+-" else ("+" + number.text
                                                       if number.value > 0 else number.text)


def _turn_spec(node: Turn | Face) -> tuple[TurnSpec, str]:
    if isinstance(node, Turn):
        return (TurnSpec(math.radians(normalize_deg(node.angle.value)), absolute=False),
                f"turn {_signed(node.angle)}")
    return (TurnSpec(math.radians(normalize_deg(node.angle.value)), absolute=True),
            f"face {node.angle.text}")


# --- validation + compilation ----------------------------------------------------------------

class Compiler:
    def __init__(self, config: CompileConfig):
        self.config = config
        self.diagnostics: list[Diagnostic] = []
        self.landmarks: dict[str, Landmark] = {}
        self.landmark_pos: dict[str, Pos] = {}

    def error(self, pos: Pos, message: str) -> None:
        self.diagnostics.append(Diagnostic(pos, message))

    def compile(self, program: Program) -> list[Instr]:
        for decl in program.landmarks:
            self._landmark(decl)
        self._check_ambiguity()
        total = self._count(program.statements)
        if total > self.config.max_instructions:
            first = program.statements[0].pos if program.statements else Pos(1, 1)
            self.error(first, f"the program expands to {total} instructions "
                              f"(limit {self.config.max_instructions})")
            instructions: list[Instr] = []
        else:
            instructions = self._statements(program.statements)
        if self.diagnostics:
            raise MissionError(self.diagnostics)
        return instructions

    def _landmark(self, decl: LandmarkDecl) -> None:
        if decl.name in self.landmarks or decl.name in self.landmark_pos:
            self.error(decl.pos, f"landmark '{decl.name}' declared twice "
                                 f"(first at {self.landmark_pos[decl.name]})")
            return
        self.landmark_pos[decl.name] = decl.pos
        p = decl.params
        ok = True
        for required in ("id", "heading"):
            if required not in p:
                self.error(decl.pos, f"landmark '{decl.name}' needs '{required}='")
                ok = False
        if "id" in p:
            value = p["id"].value
            if value != int(value) or not 0 <= value <= 49:
                self.error(p["id"].pos, f"id must be an integer in 0..49 (DICT_4X4_50), "
                                        f"got {p['id'].text}")
                ok = False
        tol = p["tol"].value if "tol" in p else self.config.default_tol_deg
        if not 0.0 < tol <= 90.0:
            self.error(p["tol"].pos if "tol" in p else decl.pos,
                       f"tol must be in (0, 90] degrees, got {tol:g}")
            ok = False
        rot = None
        if "rot" in p:
            if p["rot"].value not in VALID_ROTATIONS:
                self.error(p["rot"].pos, f"rot must be one of 0, 90, 180, 270, got {p['rot'].text}")
                ok = False
            else:
                rot = int(p["rot"].value)
        size = p["size"].value if "size" in p else self.config.marker_size_m
        if size <= 0.0:
            self.error(p["size"].pos, "size must be > 0 (metres)")
            ok = False
        if ok:
            self.landmarks[decl.name] = Landmark(
                decl.name, int(p["id"].value), math.radians(normalize_deg(p["heading"].value)),
                math.radians(tol), rot, size)

    def _check_ambiguity(self) -> None:
        items = list(self.landmarks.values())
        for i, a in enumerate(items):
            for b in items[i + 1:]:
                if a.id != b.id:
                    continue
                gap = abs(math.remainder(a.heading_rad - b.heading_rad, 2.0 * math.pi))
                overlap = gap < a.tol_rad + b.tol_rad
                distinct_rot = a.rot is not None and b.rot is not None and a.rot != b.rot
                if overlap and not distinct_rot:
                    self.error(self.landmark_pos[b.name],
                               f"landmarks '{a.name}' and '{b.name}' are ambiguous: same id "
                               f"{a.id} and their heading +- tol intervals overlap "
                               f"({math.degrees(gap):.0f} deg apart < "
                               f"{math.degrees(a.tol_rad + b.tol_rad):.0f}); separate the "
                               "headings, reduce tol or give them different rot")

    def _count(self, statements: list[Statement]) -> int:
        total = 0
        for s in statements:
            if isinstance(s, Repeat):
                total += max(int(s.count.value), 0) * self._count(s.body)
            elif isinstance(s, Loop):
                total += self._count(s.body) + 1
            else:
                total += 1
        return total

    def _statements(self, statements: list[Statement], base: int = 0,
                    top_level: bool = True) -> list[Instr]:
        """`base`: index of the first instruction produced, for loop jump targets."""
        out: list[Instr] = []
        for index, s in enumerate(statements):
            if isinstance(s, Move):
                instr = self._move(s)
                if instr is not None:
                    out.append(instr)
            elif isinstance(s, (Turn, Face)):
                spec, text = _turn_spec(s)
                out.append(TurnInstr(spec, s.pos.line, text))
            elif isinstance(s, Wait):
                if s.seconds.value <= 0.0:
                    self.error(s.seconds.pos, "wait needs a time > 0 s")
                out.append(WaitInstr(s.seconds.value, s.pos.line, f"wait {s.seconds.text}"))
            elif isinstance(s, Repeat):
                if s.count.value < 1:
                    self.error(s.count.pos, f"repeat count must be >= 1, got {s.count.text}")
                    continue
                if not s.body:
                    self.error(s.pos, "empty repeat block")
                body = self._statements(s.body, base + len(out), top_level=False)
                for _ in range(int(s.count.value)):
                    out.extend(body)
            elif isinstance(s, Loop):
                self._check_loop(s, statements, index, top_level)
                start = base + len(out)
                out.extend(self._statements(s.body, start, top_level=False))
                out.append(JumpInstr(start, s.pos.line, f"loop (back to line {s.pos.line})"))
            elif isinstance(s, Halt):
                out.append(HaltInstr(s.pos.line, "halt"))
        return out

    def _check_loop(self, s: Loop, siblings: list[Statement], index: int,
                    top_level: bool) -> None:
        if not top_level:
            self.error(s.pos, "'loop' must be at the top level, not inside 'repeat' or 'loop' "
                              "(it never ends, so what comes after it would never run)")
        if not s.body:
            self.error(s.pos, "empty loop block")
        if index + 1 < len(siblings):
            self.error(siblings[index + 1].pos,
                       f"this never runs: the 'loop' at line {s.pos.line} repeats forever "
                       "('loop' must be the last statement)")

    def _move(self, s: Move) -> MoveInstr | None:
        if s.direction != "forward":
            self.error(s.direction_pos, f"direction '{s.direction}' is not supported yet "
                                        "(only 'forward')")
        landmark = self.landmarks.get(s.landmark)
        if landmark is None:
            if s.landmark not in self.landmark_pos:   # declared but invalid: already reported
                self.error(s.landmark_pos, f"landmark '{s.landmark}' is not declared")
            return None
        stop = s.stop.value
        min_us = self.config.min_stop_for_ultrasonic()
        if stop <= min_us:
            self.error(s.stop.pos,
                       f"stop {s.stop.text} m is too close for the ultrasonic safety stop: it "
                       f"must be > {min_us:.2f} m "
                       f"(release {self.config.obstacle_release_distance_m}"
                       f" + camera-ultrasonic offset {self.config.camera_to_ultrasonic_offset_m}"
                       f" + margin {self.config.stop_safety_margin_m}); otherwise the obstacle "
                       "stop halts the robot before the move completes")
        min_visible = self.config.min_visible_distance(landmark.size_m)
        if stop < min_visible:
            self.error(s.stop.pos,
                       f"stop {s.stop.text} m is too close to see landmark '{landmark.name}': a "
                       f"{landmark.size_m} m marker only fits in the image from "
                       f"{min_visible:.2f} m "
                       f"(fy {self.config.camera_fy_px} px, height {self.config.image_height_px} "
                       f"px, max fill {self.config.max_marker_fill})")
        if s.tol is not None:
            stop_tol = s.tol.value
            if stop_tol >= stop:
                self.error(s.tol.pos, f"tol {s.tol.text} m must be smaller than stop "
                                      f"{s.stop.text} m")
        else:
            stop_tol = self.config.default_stop_tol_m
        then = None
        text = f"move {s.landmark} {s.direction} stop {s.stop.text}"
        if s.tol is not None:
            text += f" tol {s.tol.text}"
        if s.then is not None:
            then, then_text = _turn_spec(s.then)
            text += " then " + then_text
        return MoveInstr(landmark, stop, then, s.pos.line, text, stop_tol)


def compile_source(source: str, config: CompileConfig | None = None) -> list[Instr]:
    """Parse + validate + compile; raises MissionError listing every error (syntax and
    semantic ones together: validation runs on whatever the parser could read)."""
    parser = Parser(source)
    program = parser.parse_partial()
    compiler = Compiler(config or CompileConfig())
    compiler.diagnostics.extend(parser.diagnostics)
    return compiler.compile(program)
