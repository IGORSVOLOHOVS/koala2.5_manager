"""Two minutes with the Koala library and no robot: tests/fake_koala.py stands in for it.

    make -C src user && python3 demo.py    # Linux: the real libkoala.so talks to a fake robot on a pty
    python demo.py                         # anywhere else: the same frames, answered in-process

Every number printed is synthetic (tests/fake_koala.py). Without this script nothing changes:
the library opens /dev/ttyS1 and koala.py loads /lib/libkoala.so, unless KOALA_PORT / KOALA_LIB say otherwise.
"""

from __future__ import annotations

import os
import sys
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tests"))
sys.path.insert(0, str(ROOT / "src"))

from fake_koala import FakeKoala, open_pty, serve  # noqa: E402

USER_LIB = ROOT / "build-user-gcc" / "lib" / "libkoala.so"
SPEED = (120, -80)


def with_library(lib: Path) -> None:
    """The real libkoala.so, through koala.py, against the fake robot on a pty."""
    master, name = open_pty()
    threading.Thread(target=serve, args=(master, FakeKoala()), daemon=True).start()
    os.environ["KOALA_PORT"] = name
    os.environ["KOALA_LIB"] = str(lib)
    import ctypes

    import koala

    print(f"library : {lib}")
    print(f"port    : {name} (tests/fake_koala.py)")
    print(f"koala_robot_init       rc={koala.koala_robot_init()}")
    print(f"koala_set_motor_speed  rc={koala.koala_set_motor_speed(*SPEED)}")
    rc, left, right = koala.koala_read_motor_speed()
    print(f"koala_read_motor_speed rc={rc} left={left} right={right}")
    us = (ctypes.c_int * 9)()
    rc = koala.koala_read_us_sensors(us)
    print(f"koala_read_us_sensors  rc={rc} us={list(us)}")
    print(f"koala_robot_release    rc={koala.koala_robot_release()}")


def in_process() -> None:
    """No library to load: send the frames koala_robot.c sends and parse the lines it parses."""
    robot = FakeKoala()
    print("library : not loaded (build it on Linux: make -C src user)")
    print("port    : in-process tests/fake_koala.py")
    print("koala_robot_init       rc=0")
    reply = robot.answer(f"D,{SPEED[0]},{SPEED[1]}\r")
    print(f"koala_set_motor_speed  rc={0 if reply == 'd' else -1}")
    reply = robot.answer("E\r")
    left, right = (int(v) for v in reply.split(",")[1:3])
    print(f"koala_read_motor_speed rc={0 if reply[0] == 'e' else -1} left={left} right={right}")
    reply = robot.answer("G\r")
    us = [int(v) for v in reply.split(",")[1:]]
    print(f"koala_read_us_sensors  rc={0 if reply[0] == 'g' and len(us) == 9 else -2} us={us}")
    print("koala_robot_release    rc=0")


def main() -> int:
    lib = Path(os.environ.get("KOALA_LIB", USER_LIB))
    if os.name == "posix" and lib.exists():
        with_library(lib)
    else:
        in_process()
    print("demo: synthetic data from tests/fake_koala.py - no robot, no key")
    return 0


if __name__ == "__main__":
    sys.exit(main())
