"""Copy the autos you tuned on the robot back into the code, so you can commit them.

    python tools/pull_autos.py

Connect to the robot's wifi first. If you don't do this, your edits stay on the robot
(they still run), but they aren't in git.
"""

import json
import re
import sys
import urllib.request
from pathlib import Path

ROBOT = sys.argv[1] if len(sys.argv) > 1 else "192.168.43.1"
FOLDER = Path(__file__).resolve().parent.parent / "TeamCode" / "src" / "main" / "assets" / "auto"
ALLOWED = re.compile(r"shared\.json|autos/[A-Za-z0-9][A-Za-z0-9 _()'+-]{0,59}\.json")


def main():
    url = f"http://{ROBOT}:8123/api/export"
    try:
        with urllib.request.urlopen(url, timeout=5) as response:
            files = json.load(response)["files"]
    except OSError as error:
        sys.exit(f"Couldn't reach the robot at {ROBOT} ({error}). Are you on its wifi?")

    changed = 0
    for name, text in sorted(files.items()):
        if not ALLOWED.fullmatch(name):
            print(f"skipped a file with an odd name: {name!r}")
            continue
        target = FOLDER / name
        old = target.read_text(encoding="utf-8") if target.is_file() else None
        if old == text.replace("\r\n", "\n"):
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text, encoding="utf-8", newline="\n")
        print(("updated " if old is not None else "new     ") + name)
        changed += 1

    print(f"{changed} file(s) changed." if changed else "The code already matches the robot.")


if __name__ == "__main__":
    main()
