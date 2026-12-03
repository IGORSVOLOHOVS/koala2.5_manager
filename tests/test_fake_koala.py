"""The fake robot behind demo.py answers the frames src/koala_robot.c sends the way the library parses them."""

import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tests"))

from fake_koala import RECORDED, FakeKoala, open_pty, serve  # noqa: E402


def test_a_speed_set_with_d_is_read_back_by_e() -> None:
    robot = FakeKoala()
    assert robot.answer("E\r") == "e,0,0"
    assert robot.answer("D,120,-80\r") == "d"
    assert robot.answer("E\r") == "e,120,-80"


def test_the_ultrasonic_answer_holds_nine_sensors() -> None:
    reply = FakeKoala().answer("G\r")
    assert reply.startswith("g,")
    assert len(reply.split(",")[1:]) == 9


def test_the_firmware_answer_has_the_length_the_library_checks() -> None:
    assert len(RECORDED["B"]) == 7  # koala_get_firmware_version_revision: rc != 7 is an error


def test_a_set_command_is_acknowledged_with_its_lower_case_letter() -> None:
    assert FakeKoala().answer("H,10,5,1\r") == "h"
    assert FakeKoala().answer("") == ""


@pytest.mark.skipif(os.name != "posix", reason="a pty needs POSIX")
def test_the_robot_answers_over_a_pty() -> None:
    import threading

    master, name = open_pty()
    threading.Thread(target=serve, args=(master, FakeKoala()), daemon=True).start()
    fd = os.open(name, os.O_RDWR | os.O_NOCTTY)
    os.write(fd, b"G\r")
    line = b""
    while not line.endswith(b"\n"):
        line += os.read(fd, 64)
    os.close(fd)
    assert line.startswith(b"g,")


def test_the_demo_runs_without_a_robot_or_a_key() -> None:
    env = {k: v for k, v in os.environ.items() if k not in ("KOALA_PORT", "KOALA_LIB")}
    out = subprocess.run(
        [sys.executable, str(ROOT / "demo.py")], capture_output=True, text=True, timeout=60, env=env, check=True
    ).stdout
    assert "left=120 right=-80" in out
    assert "us=[1000, 850, 620, 410, 250, 415, 630, 860, 1000]" in out
