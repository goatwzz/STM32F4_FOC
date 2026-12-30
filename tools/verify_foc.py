"""Repeat software checks and save auditable results; never flashes the board."""
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
from datetime import datetime, timezone, timedelta

ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT / "build" / "verification"


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    LOGS.mkdir(parents=True, exist_ok=True)
    shell = ["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File"]
    checks = [
        ("host_tests", shell + ["tests/run_host_tests.ps1"]),
        ("ui_render_tests", [sys.executable, "tests/test_ui_render.py"]),
        ("reference_equivalence", [sys.executable, "tools/run_reference_audit.py"]),
        ("uart_analysis_tests", [sys.executable, "tests/test_uart_analysis.py"]),
        ("uart_trial_tests", [sys.executable, "tests/test_foc_trial.py"]),
        ("desktop_serial", [sys.executable, "tests/test_demo_link.py"]),
        ("axis_feedback", [sys.executable, "tests/test_axis_feedback.py"]),
        ("uart_capture_tests", shell + ["tests/test_uart_capture_state.ps1"]),
        ("debug_clean", shell + ["tools/build_foc.ps1", "-Preset", "DAPLinkDebug", "-Clean"]),
        ("debug_incremental", shell + ["tools/build_foc.ps1", "-Preset", "DAPLinkDebug"]),
        ("release_clean", shell + ["tools/build_foc.ps1", "-Preset", "DAPLinkRelease", "-Clean"]),
    ]
    qt_python = ROOT / "build/console-env/Scripts/python.exe"
    if qt_python.is_file():
        for test in ("console_layout", "knob_ui", "recovery_ui", "live_current_ui"):
            checks.append((test, [str(qt_python), f"tests/test_{test}.py"]))
    else:
        print("Qt UI tests skipped: build the console environment first.", flush=True)
    results = []
    for name, command in checks:
        print(f"Running {name} ...", flush=True)
        completed = subprocess.run(command, cwd=ROOT, capture_output=True)
        output = completed.stdout + b"\nSTDERR:\n" + completed.stderr
        (LOGS / f"{name}.log").write_bytes(output)
        result = {"check": name, "command": command, "exit_code": completed.returncode,
                  "log": f"build/verification/{name}.log"}
        match = re.search(rb"PASS: (\d+) (?:assertions|UI render assertions|pinned-reference comparisons)", output)
        if match:
            result["assertions"] = int(match.group(1))
        result["compiler_warning_count"] = len(re.findall(rb"warning:", output))
        results.append(result)
        print(f"{name}: exit {completed.returncode}", flush=True)
        if completed.returncode:
            print(output.decode(errors="replace"), flush=True)
            break
    artifacts = []
    for preset in ("DAPLinkDebug", "DAPLinkRelease"):
        path = ROOT / "build" / preset / "FOC_V1.0.elf"
        if path.exists():
            artifacts.append({"path": path.relative_to(ROOT).as_posix(),
                              "bytes": path.stat().st_size, "sha256": sha256(path)})
    sources = list((ROOT / "Core").rglob("*.c")) + list((ROOT / "Core").rglob("*.h"))
    sources += [ROOT / "CMakeLists.txt", ROOT / "CMakePresets.json", ROOT / "FOC_V1.0.ioc"]
    sources += list((ROOT / "tests").rglob("*")) + [ROOT / "tools/build_foc.ps1"]
    sources += list((ROOT / "tools").glob("*.py"))
    sources += list((ROOT / "tools").glob("*.ps1"))
    sources += list((ROOT / "audit").rglob("*.cpp")) + list((ROOT / "audit").rglob("*.h"))
    sources += [ROOT / "docs/measurements/uart1_current_failure_20261110.txt"]
    sources += [ROOT / "docs/measurements/uart1_20261110_094139_509_COM24.txt"]
    sources += [ROOT / "docs/measurements/uart1_20261111_094845_507_COM24.txt"]
    sources += [ROOT / "docs/measurements/uart1_20261111_101245_368_COM24.txt"]
    sources += [ROOT / "docs/measurements/uart1_20261111_115125_098_COM24.txt"]
    sources += [ROOT / "docs/measurements/uart1_20261111_121854_165_COM24.txt"]
    sources += [ROOT / "docs/measurements/uart1_20261111_124435_602_COM24.txt"]
    sources += [ROOT / "docs/measurements/uart1_20261111_163725_293_COM24.txt"]
    report = {
        "timestamp_china": datetime.now(timezone(timedelta(hours=8))).isoformat(),
        "all_passed": len(results) == len(checks) and all(r["exit_code"] == 0 for r in results),
        "checks": results,
        "artifacts": artifacts,
        "qt_tests_included": qt_python.is_file(),
        "source_sha256": {p.relative_to(ROOT).as_posix(): sha256(p) for p in sorted(sources)
                          if p.is_file() and "__pycache__" not in p.parts},
        "hardware_validation": "SOFTWARE CHECKS ONLY: this script does not flash, reset or measure the board. See docs/PHASE_FAIL_DEBUG.md for user-reported hardware status.",
    }
    (ROOT / "docs/verification_results.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print("Report: docs/verification_results.json", flush=True)
    return 0 if report["all_passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
