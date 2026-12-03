"""A Koala 2.5 that is not there: answers the serial commands of src/koala_robot.c with recorded lines.

Every number here is made up. The robot answers a command letter with the same letter in lower case,
the fields separated by commas, the line ended by CR LF; a speed set with D is read back by E.

    python3 tests/fake_koala.py          # POSIX: opens a pty and prints its name for KOALA_PORT
"""

from __future__ import annotations

import os
import sys

# One synthetic answer per command letter that asks for data (koala_robot.c reads these back).
RECORDED = {
    "B": "b,A,100",  # firmware version A, revision 100: koala_get_firmware_version_revision wants 7 characters
    "E": "e,0,0",  # motor speed left, right
    "G": "g,1000,850,620,410,250,415,630,860,1000",  # the 9 ultrasonic sensors [cm]
    "N": "n,12,-3,4",  # accelerometer
    "M": "m,1,2,3",  # gyroscope
    "O": "o,0,0",  # motor position
    "P": "p,15,14",  # motor current
    "T": "t,0,0",  # io
    "U": "u,512,256",  # analog inputs
    "V": "v,1,160,250,0",  # battery type, voltage, current, charge current
    "Y": "y,0,0,0,0",  # motor status
}


class FakeKoala:
    """The robot's side of the serial line: one frame in, one line out."""

    def __init__(self) -> None:
        self.speed = (0, 0)

    def answer(self, frame: str) -> str:
        frame = frame.strip()
        if not frame:
            return ""
        letter = frame[0]
        fields = frame.split(",")[1:]
        if letter == "D" and len(fields) == 2:
            self.speed = (int(fields[0]), int(fields[1]))
        if letter == "E":
            return f"e,{self.speed[0]},{self.speed[1]}"
        if letter in RECORDED:
            return RECORDED[letter]
        # A set command (A, C, D, F, H, I, J, K, L, S, ...) is acknowledged with its letter in lower case.
        return letter.lower()


def serve(fd: int, robot: FakeKoala) -> None:
    """Answer frames read from fd until the other side closes it."""
    pending = b""
    while True:
        try:
            chunk = os.read(fd, 256)
        except OSError:
            return
        if not chunk:
            return
        pending += chunk
        while b"\r" in pending or b"\n" in pending:
            cut = min(i for i in (pending.find(b"\r"), pending.find(b"\n")) if i >= 0)
            frame, pending = pending[:cut], pending[cut + 1 :]
            reply = robot.answer(frame.decode("ascii", "replace"))
            if reply:
                os.write(fd, reply.encode("ascii") + b"\r\n")


def open_pty() -> tuple[int, str]:
    """A raw pty pair: the robot holds the master, the library opens the returned name."""
    import pty
    import tty

    master, slave = pty.openpty()
    tty.setraw(master)
    tty.setraw(slave)
    return master, os.ttyname(slave)


def main() -> int:
    if os.name != "posix":
        print("a pty needs Linux or macOS; on Windows run: python demo.py", file=sys.stderr)
        return 1
    master, name = open_pty()
    print(f"export KOALA_PORT={name}", flush=True)
    serve(master, FakeKoala())
    return 0


if __name__ == "__main__":
    sys.exit(main())
