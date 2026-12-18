"""aru_repl's pure logic: chunk evaluation, landmark ordering, undo, :open and commands."""

import os

import pytest
from mission.dsl.parser import MissionError
from mission.repl import MissionBuffer, brace_depth, parse_command, split_chunks

EXAMPLE = os.path.join(os.path.dirname(__file__), "..", "missions", "example.aru")
INICIO = "landmark INICIO = aruco(id=0, heading=0, tol=30)"
ESQ = "landmark ESQ = aruco(id=7, heading=90, tol=25)"


def test_valid_lines_are_kept():
    buffer = MissionBuffer()
    assert buffer.add(INICIO).ok
    assert buffer.add("move INICIO forward stop 0.60 then turn +90").ok
    assert buffer.add("halt").ok
    assert len(buffer.program) == 2


def test_invalid_line_is_rejected_and_buffer_unchanged():
    buffer = MissionBuffer()
    buffer.add(INICIO)
    before = buffer.source()
    result = buffer.add("move NOPE forward stop 0.60")
    assert not result.ok
    assert result.errors and "NOPE" in result.errors[0]
    assert result.errors[0].startswith("col ")       # relative to the typed line
    assert buffer.source() == before


def test_stop_too_close_is_rejected():
    buffer = MissionBuffer()
    buffer.add(INICIO)
    assert not buffer.add("move INICIO forward stop 0.20").ok


def test_landmarks_go_first_whatever_the_typing_order():
    buffer = MissionBuffer()
    buffer.add(INICIO)
    buffer.add("move INICIO forward stop 0.60")
    assert buffer.add(ESQ).ok
    assert buffer.add("move ESQ forward stop 0.60").ok
    lines = buffer.source().splitlines()
    assert lines[0] == INICIO and lines[1] == ESQ


def test_repeat_block_is_one_chunk():
    buffer = MissionBuffer()
    buffer.add(INICIO)
    block = "repeat 3 {\n    move INICIO forward stop 0.60 then turn 180\n}"
    assert brace_depth(block.split("\n")[0]) == 1
    assert brace_depth(block) == 0
    assert buffer.add(block).ok
    assert len(buffer.program) == 3
    assert buffer.undo() == block
    assert buffer.program == []


def test_error_in_block_is_reported_relative_to_the_block():
    buffer = MissionBuffer()
    buffer.add(INICIO)
    result = buffer.add("repeat 2 {\n    move INICIO forward stop 0.60\n    jump\n}")
    assert not result.ok
    assert result.errors[0].startswith("line 3, ")


def test_undo_removes_in_reverse_typing_order():
    buffer = MissionBuffer()
    buffer.add("halt")
    buffer.add(INICIO)
    buffer.add("move INICIO forward stop 0.60")
    assert buffer.undo().startswith("move")
    assert buffer.undo() == INICIO   # no longer used: it can go
    assert buffer.undo() == "halt"
    assert buffer.undo() is None


def test_undo_of_a_used_landmark_raises():
    buffer = MissionBuffer()
    buffer.add(INICIO)
    buffer.add("move INICIO forward stop 0.60")
    buffer.history.reverse()         # pretend the landmark was the last thing typed
    with pytest.raises(MissionError):
        buffer.undo()
    assert len(buffer.program) == 1


def test_comments_and_blank_lines_are_accepted():
    buffer = MissionBuffer()
    assert buffer.add("# just a comment").ok
    assert buffer.add("").ok
    assert buffer.is_empty()


def test_replace_with_example_file_round_trips():
    with open(EXAMPLE, encoding="utf-8") as handle:
        source = handle.read()
    buffer = MissionBuffer()
    result = buffer.replace(source)
    assert result.ok
    assert len(buffer.program) == 9
    again = MissionBuffer()
    assert again.replace(buffer.source()).ok
    assert [i.text for i in again.program] == [i.text for i in buffer.program]


def test_replace_with_invalid_source_keeps_the_buffer():
    buffer = MissionBuffer()
    buffer.add(INICIO)
    result = buffer.replace("move X forward stop 0.60\n")
    assert not result.ok
    assert buffer.landmarks == [INICIO]


def test_split_chunks_keeps_blocks_and_comments():
    chunks = split_chunks("# head\nhalt\nrepeat 2 {\n  wait 1\n}\n# tail\n")
    assert chunks == ["# head\nhalt", "repeat 2 {\n  wait 1\n}\n# tail"]


def test_parse_command():
    assert parse_command("halt") is None
    assert parse_command("!").name == "estop"
    command = parse_command(":open  missions/x.aru ")
    assert command.name == "open" and command.arg == "missions/x.aru"
    assert parse_command(":START").name == "start"
