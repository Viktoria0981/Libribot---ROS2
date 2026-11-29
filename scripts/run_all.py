import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
CASES = {
    "A": ("success", ["--x", "1.20", "--lift", "0.22", "--tray", "3.14159",
                      "--shoulder", "0", "--elbow", "0"]),
    "B": ("success", ["--x", "1.08", "--lift", "0.30", "--tray", "2.90",
                      "--shoulder", "-0.15", "--elbow", "0.08"]),
    "fault": ("fault", []),
    "regression": ("fault", []),
}


def stop_scene(scene):
    for sig, seconds in ((signal.SIGINT, 10), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        try:
            os.killpg(scene.pid, sig)
        except ProcessLookupError:
            return
        try:
            scene.wait(timeout=seconds)
        except subprocess.TimeoutExpired:
            continue


def trial(label, output, task_file):
    mode, goals = CASES[label]
    folder = output / label
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / "gazebo.log").open("w") as world_log:
        scene = subprocess.Popen(
            ["ros2", "launch", "libribot_description", "simulation.launch.py", "gui:=false"],
            stdout=world_log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        try:
            command = [
                "timeout", "--signal=INT", "--kill-after=5s", "85s" if mode == "fault" else "250s",
                sys.executable, str(ROOT / "test/check_task.py"), "--mode", mode,
                "--json", str(folder / "check.json"), "--log", str(folder / "run.log"),
                *goals,
            ]
            if task_file is not None:
                command.extend(("--task-file", str(task_file)))
            with (folder / "check.log").open("w") as check_log:
                return subprocess.run(command, stdout=check_log, stderr=subprocess.STDOUT).returncode
        finally:
            stop_scene(scene)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--only", choices=CASES)
    parser.add_argument("--output", type=Path, default=ROOT / "results")
    parser.add_argument("--task-file", type=Path)
    args = parser.parse_args()
    codes = []
    for label in (args.only,) if args.only else ("A", "B", "regression"):
        code = trial(label, args.output.resolve(), args.task_file)
        codes.append(code)
        print(f"{label}: {'PASS' if code == 0 else 'FAIL'} (код {code}), {args.output / label}",
              flush=True)
    return 0 if all(code == 0 for code in codes) else 1


if __name__ == "__main__":
    sys.exit(main())
