"""Lexer and recursive-descent parser for the .aru mission language (see LANGUAGE.md).

program       = { landmark_decl } { statement } ;
landmark_decl = "landmark" IDENT "=" "aruco" "(" kv { "," kv } ")" ;
kv            = ("id"|"heading"|"tol"|"rot"|"size") "=" NUMBER ;
statement     = move | turn | face | wait | repeat | loop | "halt" ;
move          = "move" IDENT direction "stop" NUMBER [ "tol" NUMBER ] [ "then" (turn | face) ] ;
direction     = "forward" ;                  (the parser also accepts "backward", rejected later)
turn          = "turn" SIGNED_NUMBER ;
face          = "face" SIGNED_NUMBER ;
wait          = "wait" NUMBER ;
repeat        = "repeat" INTEGER "{" { statement } "}" ;
loop          = "loop" "{" { statement } "}" ;      (forever; the compiler checks where it is)

The parser does not stop at the first error: it records it, skips to the next statement and
goes on, so every syntax error is reported at once (line:column).
"""

import re
from dataclasses import dataclass, field

KEYWORDS = {"landmark", "aruco", "move", "forward", "backward", "stop", "tol", "then", "turn",
            "face", "wait", "repeat", "loop", "halt"}
STATEMENT_KEYWORDS = {"landmark", "move", "turn", "face", "wait", "repeat", "loop", "halt"}
LANDMARK_KEYS = ("id", "heading", "tol", "rot", "size")
SYMBOLS = set("=(),{}")
TOKEN_RE = re.compile(r"""
    (?P<space>[ \t\r]+)
  | (?P<newline>\n)
  | (?P<comment>\#[^\n]*)
  | (?P<number>[+-]?(?:\d+(?:\.\d*)?|\.\d+))
  | (?P<ident>[A-Za-z_][A-Za-z0-9_]*)
  | (?P<symbol>[=(),{}])
""", re.VERBOSE)


@dataclass(frozen=True)
class Pos:
    line: int
    col: int

    def __str__(self) -> str:
        return f"{self.line}:{self.col}"


@dataclass(frozen=True)
class Diagnostic:
    pos: Pos
    message: str

    def __str__(self) -> str:
        return f"{self.pos}: {self.message}"


class MissionError(Exception):
    """Every syntax / semantic error found, sorted by position."""

    def __init__(self, diagnostics: list[Diagnostic]):
        self.diagnostics = sorted(diagnostics, key=lambda d: (d.pos.line, d.pos.col))
        super().__init__("\n".join(str(d) for d in self.diagnostics))


# --- AST -------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Number:
    value: float
    text: str
    pos: Pos


@dataclass
class LandmarkDecl:
    name: str
    params: dict[str, Number]
    pos: Pos


@dataclass
class Turn:
    angle: Number      # degrees, relative
    pos: Pos


@dataclass
class Face:
    angle: Number      # degrees, absolute (mission frame)
    pos: Pos


@dataclass
class Move:
    landmark: str
    landmark_pos: Pos
    direction: str
    direction_pos: Pos
    stop: Number       # metres, camera distance
    then: Turn | Face | None
    pos: Pos
    tol: Number | None = None   # metres: arrived within stop +- tol (None: the default)


@dataclass
class Wait:
    seconds: Number
    pos: Pos


@dataclass
class Repeat:
    count: Number
    body: list["Statement"]
    pos: Pos


@dataclass
class Loop:
    body: list["Statement"]
    pos: Pos


@dataclass
class Halt:
    pos: Pos


Statement = Move | Turn | Face | Wait | Repeat | Loop | Halt


@dataclass
class Program:
    landmarks: list[LandmarkDecl] = field(default_factory=list)
    statements: list[Statement] = field(default_factory=list)


# --- lexer -----------------------------------------------------------------------------------

@dataclass(frozen=True)
class Token:
    kind: str          # "ident" | "number" | "symbol" | "eof"
    text: str
    pos: Pos


def tokenize(source: str) -> tuple[list[Token], list[Diagnostic]]:
    tokens, diagnostics = [], []
    line, line_start, i = 1, 0, 0
    while i < len(source):
        match = TOKEN_RE.match(source, i)
        pos = Pos(line, i - line_start + 1)
        if match is None:
            diagnostics.append(Diagnostic(pos, f"unexpected character {source[i]!r}"))
            i += 1
            continue
        kind = match.lastgroup
        if kind == "newline":
            line, line_start = line + 1, match.end()
        elif kind in ("number", "ident", "symbol"):
            tokens.append(Token(kind, match.group(), pos))
        i = match.end()
    tokens.append(Token("eof", "", Pos(line, i - line_start + 1)))
    return tokens, diagnostics


# --- parser ----------------------------------------------------------------------------------

class _SyntaxError(Exception):
    def __init__(self, diagnostic: Diagnostic):
        super().__init__(str(diagnostic))
        self.diagnostic = diagnostic


class Parser:
    def __init__(self, source: str):
        self.tokens, self.diagnostics = tokenize(source)
        self.i = 0

    # helpers
    @property
    def tok(self) -> Token:
        return self.tokens[self.i]

    def _error(self, message: str, token: Token | None = None) -> _SyntaxError:
        token = token or self.tok
        found = "end of file" if token.kind == "eof" else repr(token.text)
        return _SyntaxError(Diagnostic(token.pos, f"{message}, found {found}"))

    def _advance(self) -> Token:
        token = self.tok
        if token.kind != "eof":
            self.i += 1
        return token

    def _is(self, text: str) -> bool:
        return self.tok.kind in ("ident", "symbol") and self.tok.text == text

    def _expect(self, text: str) -> Token:
        if not self._is(text):
            raise self._error(f"expected '{text}'")
        return self._advance()

    def _ident(self, what: str) -> Token:
        if self.tok.kind != "ident" or self.tok.text in KEYWORDS:
            raise self._error(f"expected {what}")
        return self._advance()

    def _number(self, what: str, signed: bool = False, integer: bool = False) -> Number:
        token = self.tok
        if token.kind != "number":
            raise self._error(f"expected {what}")
        if not signed and token.text[0] in "+-":
            if token.text[0] == "-":
                raise _SyntaxError(Diagnostic(token.pos, f"{what} cannot be negative"))
        if integer and not re.fullmatch(r"[+-]?\d+", token.text):
            raise _SyntaxError(Diagnostic(token.pos, f"{what} must be an integer"))
        self._advance()
        return Number(float(token.text), token.text, token.pos)

    def _synchronize(self, start: int) -> None:
        """Skip to the next statement keyword, '}' or end of file (always making progress)."""
        if self.i == start:
            self._advance()
        while self.tok.kind != "eof" and not self._is("}") and not (
                self.tok.kind == "ident" and self.tok.text in STATEMENT_KEYWORDS):
            self._advance()

    # grammar
    def parse(self) -> Program:
        program = self.parse_partial()
        if self.diagnostics:
            raise MissionError(self.diagnostics)
        return program

    def parse_partial(self) -> Program:
        """Parse what can be parsed; errors stay in self.diagnostics."""
        program = Program()
        seen_statement = False
        while self.tok.kind != "eof":
            start = self.i
            try:
                if self._is("landmark"):
                    decl = self._landmark()
                    if seen_statement:
                        self.diagnostics.append(Diagnostic(
                            decl.pos, "landmark declarations must come before the statements"))
                    program.landmarks.append(decl)
                elif self._is("}"):
                    raise self._error("'}' without a matching 'repeat {' or 'loop {'")
                else:
                    program.statements.append(self._statement())
                    seen_statement = True
            except _SyntaxError as error:
                self.diagnostics.append(error.diagnostic)
                self._synchronize(start)
        return program

    def _landmark(self) -> LandmarkDecl:
        start = self._expect("landmark")
        name = self._ident("a landmark name")
        self._expect("=")
        self._expect("aruco")
        self._expect("(")
        params: dict[str, Number] = {}
        while True:
            key = self.tok
            if key.kind != "ident" or key.text not in LANDMARK_KEYS:
                raise self._error("expected one of " + ", ".join(LANDMARK_KEYS))
            self._advance()
            self._expect("=")
            value = self._number(f"a number for '{key.text}'", signed=True)
            if key.text in params:
                self.diagnostics.append(Diagnostic(key.pos, f"'{key.text}' given twice"))
            params[key.text] = value
            if self._is(","):
                self._advance()
                continue
            self._expect(")")
            break
        return LandmarkDecl(name.text, params, start.pos)

    def _statement(self) -> Statement:
        token = self.tok
        if token.kind == "ident":
            if token.text == "move":
                return self._move()
            if token.text == "turn":
                return self._turn()
            if token.text == "face":
                return self._face()
            if token.text == "wait":
                start = self._advance()
                return Wait(self._number("a time in seconds"), start.pos)
            if token.text == "repeat":
                return self._repeat()
            if token.text == "loop":
                start = self._advance()
                return Loop(self._block("loop", start), start.pos)
            if token.text == "halt":
                return Halt(self._advance().pos)
        raise self._error("expected a statement (move, turn, face, wait, repeat, loop, halt)")

    def _turn(self) -> Turn:
        start = self._expect("turn")
        return Turn(self._number("an angle in degrees", signed=True), start.pos)

    def _face(self) -> Face:
        start = self._expect("face")
        return Face(self._number("an angle in degrees", signed=True), start.pos)

    def _move(self) -> Move:
        start = self._expect("move")
        landmark = self._ident("a landmark name")
        direction = self.tok
        if not (self._is("forward") or self._is("backward")):
            raise self._error("expected a direction ('forward')")
        self._advance()
        self._expect("stop")
        stop = self._number("a stop distance in metres")
        tol: Number | None = None
        if self._is("tol"):
            self._advance()
            tol = self._number("a stop tolerance in metres")
        then: Turn | Face | None = None
        if self._is("then"):
            self._advance()
            if self._is("turn"):
                then = self._turn()
            elif self._is("face"):
                then = self._face()
            else:
                raise self._error("expected 'turn' or 'face' after 'then'")
        return Move(landmark.text, landmark.pos, direction.text, direction.pos, stop, then,
                    start.pos, tol)

    def _repeat(self) -> Repeat:
        start = self._expect("repeat")
        count = self._number("a repeat count", integer=True)
        return Repeat(count, self._block("repeat", start), start.pos)

    def _block(self, keyword: str, start: Token) -> list[Statement]:
        """'{' { statement } '}' of a repeat or loop."""
        self._expect("{")
        body: list[Statement] = []
        while not self._is("}"):
            if self.tok.kind == "eof":
                raise self._error(f"'{keyword}' at {start.pos} is missing its '}}'")
            if self._is("landmark"):
                raise self._error("landmark declarations must come before the statements")
            statement_start = self.i
            try:
                body.append(self._statement())
            except _SyntaxError as error:
                self.diagnostics.append(error.diagnostic)
                self._synchronize(statement_start)
        self._expect("}")
        return body


def parse(source: str) -> Program:
    """Raises MissionError with every syntax error found."""
    return Parser(source).parse()
