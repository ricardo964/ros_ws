"""Pure logic of aru_repl (no ROS): the mission being written, chunk by chunk.

The REPL reads one chunk at a time: a line, or several lines while a `repeat {` or `loop {`
block is still open. Each chunk is evaluated by compiling the whole mission with it added. A
chunk that makes the mission invalid is rejected and the mission stays as it was, so the buffer
always holds a program that compiles. Landmark declarations are kept in front of the
statements, whatever the order they are typed in.
"""

import re
from dataclasses import dataclass, field

from mission.dsl.compiler import CompileConfig, Instr, compile_source
from mission.dsl.parser import Diagnostic, MissionError

_LANDMARK_RE = re.compile(r"^\s*landmark\b")


def strip_comment(line: str) -> str:
    index = line.find("#")
    return line if index < 0 else line[:index]


def brace_depth(text: str) -> int:
    """'{' minus '}' outside comments: > 0 while a repeat block is still open."""
    depth = 0
    for line in text.splitlines():
        code = strip_comment(line)
        depth += code.count("{") - code.count("}")
    return depth


def is_blank(text: str) -> bool:
    return all(not strip_comment(line).strip() for line in text.splitlines())


def split_chunks(source: str) -> list[str]:
    """Split a whole .aru text into the chunks the REPL would have read. Comment and blank lines
    go with the chunk that follows them; trailing ones with the last chunk."""
    chunks: list[str] = []
    pending: list[str] = []
    for line in source.splitlines():
        pending.append(line)
        text = "\n".join(pending)
        if not is_blank(text) and brace_depth(text) <= 0:
            chunks.append(text)
            pending = []
    if pending:
        if chunks and is_blank("\n".join(pending)):
            chunks[-1] += "\n" + "\n".join(pending)
        else:
            chunks.append("\n".join(pending))   # unbalanced tail: the compiler reports it
    return chunks


@dataclass
class EvalResult:
    ok: bool
    errors: list[str] = field(default_factory=list)
    program: list[Instr] = field(default_factory=list)


def _format(diagnostics: list[Diagnostic], first_line: int, line_count: int) -> list[str]:
    """Diagnostics inside the new chunk are given relative to it (chunk line:column)."""
    lines = []
    for d in diagnostics:
        if first_line <= d.pos.line < first_line + line_count:
            where = (f"line {d.pos.line - first_line + 1}, col {d.pos.col}" if line_count > 1
                     else f"col {d.pos.col}")
            lines.append(f"{where}: {d.message}")
        else:
            lines.append(str(d))
    return lines


class MissionBuffer:
    def __init__(self, config: CompileConfig | None = None):
        self.config = config or CompileConfig()
        self.landmarks: list[str] = []
        self.statements: list[str] = []
        self.history: list[str] = []          # "landmark" | "statement", for undo
        self.program: list[Instr] = []

    @staticmethod
    def _compose(landmarks: list[str], statements: list[str]) -> str:
        return "\n".join(landmarks + statements) + ("\n" if landmarks or statements else "")

    def source(self) -> str:
        return self._compose(self.landmarks, self.statements)

    def is_empty(self) -> bool:
        return not self.landmarks and not self.statements

    def _compile(self, landmarks: list[str], statements: list[str]) -> list[Instr]:
        return compile_source(self._compose(landmarks, statements), self.config)

    def add(self, chunk: str) -> EvalResult:
        """Evaluate a chunk; keep it only if the whole mission still compiles."""
        chunk = chunk.rstrip()
        if is_blank(chunk):
            return EvalResult(True, program=self.program)
        is_landmark = bool(_LANDMARK_RE.match(_first_code_line(chunk)))
        landmarks = self.landmarks + [chunk] if is_landmark else self.landmarks
        statements = self.statements if is_landmark else self.statements + [chunk]
        if is_landmark:
            first_line = sum(c.count("\n") + 1 for c in self.landmarks) + 1
        else:
            first_line = sum(c.count("\n") + 1 for c in self.landmarks + self.statements) + 1
        try:
            program = self._compile(landmarks, statements)
        except MissionError as error:
            return EvalResult(False, _format(error.diagnostics, first_line, chunk.count("\n") + 1))
        self.landmarks, self.statements, self.program = landmarks, statements, program
        self.history.append("landmark" if is_landmark else "statement")
        return EvalResult(True, program=program)

    def undo(self) -> str | None:
        """Remove the last chunk added; returns it (None if empty). A landmark still used by a
        statement cannot be removed: the mission would stop compiling."""
        if not self.history:
            return None
        kind = self.history[-1]
        landmarks = self.landmarks[:-1] if kind == "landmark" else self.landmarks
        statements = self.statements[:-1] if kind == "statement" else self.statements
        program = self._compile(landmarks, statements)   # MissionError: the caller reports it
        removed = (self.landmarks if kind == "landmark" else self.statements)[-1]
        self.landmarks, self.statements, self.program = landmarks, statements, program
        self.history.pop()
        return removed

    def clear(self) -> None:
        self.landmarks, self.statements, self.history, self.program = [], [], [], []

    def replace(self, source: str) -> EvalResult:
        """Replace the whole mission (e.g. :open). Kept only if it compiles as a whole."""
        try:
            program = compile_source(source, self.config)
        except MissionError as error:
            return EvalResult(False, [str(d) for d in error.diagnostics])
        landmarks, statements, history = [], [], []
        for chunk in split_chunks(source):
            if _LANDMARK_RE.match(_first_code_line(chunk)):
                landmarks.append(chunk)
                history.append("landmark")
            else:
                statements.append(chunk)
                history.append("statement")
        # the file compiled with its own order; the buffer's order (landmarks first) must too
        try:
            program = self._compile(landmarks, statements)
        except MissionError as error:
            return EvalResult(False, [str(d) for d in error.diagnostics])
        self.landmarks, self.statements, self.history = landmarks, statements, history
        self.program = program
        return EvalResult(True, program=program)


def _first_code_line(chunk: str) -> str:
    for line in chunk.splitlines():
        if strip_comment(line).strip():
            return line
    return ""


# --- REPL commands ---------------------------------------------------------------------------

# commands sent to mission_node as they are (mission/control)
CONTROL_COMMANDS = ("start", "pause", "resume", "stop", "estop")

HELP = """\
Type .aru lines (see LANGUAGE.md): each one is checked at once and kept only if the mission
still compiles. A 'repeat N {' or 'loop {' block is read until its closing '}'. Landmarks
always go first.

  :list              the mission as it will be sent, with line numbers
  :program           the compiled instructions ('repeat' unrolled)
  :undo              remove the last line or block
  :clear             empty the mission
  :open FILE         replace the mission with a .aru file from this PC
  :save FILE         write the mission to a file on this PC
  :send              send the mission to the robot (it becomes READY, does not move)
  :run               :send, then :start
  :start :pause :resume :stop :estop
                     mission commands ('!' alone = :estop)
  :status            last mission/status of the robot
  :watch on|off      print the robot's state changes (on by default)
  :help              this help
  :quit              leave (Ctrl-D). The robot keeps running its mission.
Ctrl-C drops the line or block being typed."""


@dataclass(frozen=True)
class Command:
    name: str
    arg: str = ""


def parse_command(line: str) -> Command | None:
    """':name arg' or '!' -> Command; anything else is .aru text (None)."""
    text = line.strip()
    if text == "!":
        return Command("estop")
    if not text.startswith(":"):
        return None
    name, _, arg = text[1:].partition(" ")
    return Command(name.strip().lower(), arg.strip())
