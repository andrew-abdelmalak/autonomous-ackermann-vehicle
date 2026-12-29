"""Run both Arduino serial loops against a fake clock and serial port.

Compile the actual loop and parser on the host, stubbing the hardware calls.
"""

import subprocess
from pathlib import Path

from tempfile import TemporaryDirectory


def check_sketch(sketch: str, tmp_path: Path) -> None:
    """Only a complete motion frame can replace or extend the current target."""
    path = Path(__file__).parents[1] / 'arduino' / sketch / f'{sketch}.ino'
    source = path.read_text()
    loop = source[
        source.index('void loop() {') : source.index('void updateMeasuredSpeed(float dt_s) {')
    ]
    harness = Path(__file__).with_name('watchdog.cpp').read_text()
    executable = tmp_path / 'watchdog'
    subprocess.run(
        ['g++', '-std=c++11', '-x', 'c++', '-', '-o', str(executable)],
        input=harness + loop,
        text=True,
        check=True,
    )
    subprocess.run([executable], check=True, cwd=tmp_path)


def test_motion_watchdog() -> None:
    with TemporaryDirectory() as directory:
        for sketch in ('vehicle_controller', 'pico_all_tracks'):
            check_sketch(sketch, Path(directory))


if __name__ == '__main__':
    test_motion_watchdog()
