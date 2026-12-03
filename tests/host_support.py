"""Host checks compile the selected production functions with hardware mocks."""
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile


def function(path, name):
    source = Path(path).read_bytes().decode("latin1")
    match = re.search(r"(?m)^[a-zA-Z_][^;{}\n]*\b" + name + r"\s*\([^;{}]*\)\s*\{", source)
    if match is None:
        raise AssertionError(f"Function not found: {name}")
    depth = 1
    end = match.end()
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end]


def compile_run(source, *, includes=(), extra_sources=()):
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        unit = root / "check.c"
        binary = root / "check"
        unit.write_text(source, encoding="utf-8")
        command = shlex.split(os.environ.get("CC", "cc"))
        command += ["-std=c99", "-Wall", "-Wextra", "-O2"]
        command += ["-I" + str(p) for p in includes]
        command += [str(unit), *map(str, extra_sources), "-o", str(binary)]
        try:
            subprocess.run(command, check=True, capture_output=True, text=True)
            subprocess.run([str(binary)], check=True, capture_output=True, text=True, timeout=5)
        except subprocess.CalledProcessError as exc:
            raise AssertionError(exc.stderr or str(exc)) from exc
