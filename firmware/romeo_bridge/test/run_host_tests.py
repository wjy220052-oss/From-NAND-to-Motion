#!/usr/bin/env python3
"""Build and run the bridge_core host unit tests, and build bridge_core.dll.

Usage (from anywhere):  python firmware/romeo_bridge/test/run_host_tests.py
Writes artifacts/firmware/host_test_report.txt; exits nonzero on any failure.
"""
import os
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
FW = HERE.parent
REPO = FW.parent.parent
BUILD = REPO / "build" / "firmware"
REPORT = REPO / "artifacts" / "firmware" / "host_test_report.txt"
CORE = FW / "main" / "bridge_core.c"
TEST = HERE / "host_test.c"
WARN = ["-std=c99", "-Wall", "-Wextra", "-Wpedantic", "-Werror", "-O2"]


def find_gcc():
    for cand in (os.environ.get("CC"), "C:/msys64/ucrt64/bin/gcc.exe", shutil.which("gcc")):
        if cand and Path(cand).exists():
            return cand
    sys.exit("gcc not found (set CC)")


def run(cmd, log, env=None):
    log.append("$ " + " ".join(str(c) for c in cmd))
    p = subprocess.run([str(c) for c in cmd], capture_output=True, text=True, env=env)
    out = (p.stdout or "") + (p.stderr or "")
    if out.strip():
        log.append(out.rstrip())
    return p.returncode, out


def main():
    gcc = find_gcc()
    env = dict(os.environ)
    gcc_dir = str(Path(gcc).parent)
    env["PATH"] = gcc_dir + os.pathsep + env.get("PATH", "")
    BUILD.mkdir(parents=True, exist_ok=True)
    REPORT.parent.mkdir(parents=True, exist_ok=True)
    exe = BUILD / ("host_test.exe" if os.name == "nt" else "host_test")
    dll = BUILD / ("bridge_core.dll" if os.name == "nt" else "bridge_core.so")
    log = []
    ok = True

    rc, _ = run([gcc, *WARN, "-o", exe, TEST, CORE], log, env)
    if rc != 0:
        log.append("BUILD FAILED (host_test)")
        ok = False
    else:
        rc, out = run([exe], log, env)
        if rc != 0:
            ok = False
        if "HOST_TEST SUMMARY" not in out:
            log.append("no summary line from host_test")
            ok = False

    rc, _ = run([gcc, "-std=c99", "-O2", "-shared", "-o", dll, CORE], log, env)
    if rc != 0 or not dll.exists():
        log.append("BUILD FAILED (shared library)")
        ok = False
    else:
        log.append(f"shared library: {dll}")

    log.append("RESULT: " + ("PASS" if ok else "FAIL"))
    text = "\n".join(log) + "\n"
    REPORT.write_text(text, encoding="utf-8")
    print(text, end="")
    print(f"report: {REPORT}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
