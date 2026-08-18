#!/usr/bin/env python3
"""Smoke-test the opt-in Haas mill parser with grblHAL Simulator."""

from __future__ import annotations

import argparse
import pathlib
import subprocess
import sys
import tempfile


ACCEPT = (
    "%",
    "O12345",
    "N10 O12345",
    "G90 G17 G21 G40 G49 G80 G94",
    "G0 X1. Y2.",
    "G1 X1. F100.",
    "G04 P10",
    "G04 P10.",
    "G28",
    "G21 G90 G10 L10 P1 R1.",
    "G21 G90 G10 L12 P1 R2.",
    "G41 D0",
    "G43 H0",
    "G43 H1",
    "G50",
    "G51 X0. Y0. P1.5",
    "G73 X1. Y1. Z-1. R0.1 Q0.1 F10.",
    "G81 X1. Y1. Z-1. R0.1 F10.",
    "G82 X1. Y1. Z-1. R0.1 P1. F10.",
    "G83 X1. Y1. Z-1. R0.1 Q0.1 F10.",
    "G103",
    "G103 P0",
    "G110",
    "G111",
    "G112",
    "G154 P1",
    "G154 P3",
    "G187",
    "G187 P1",
    "G187 P2 E0.005",
    "G187 P3",
    "M0",
    "M1",
    "M2",
    "M3",
    "M4",
    "M5",
    "M8",
    "M9",
    "M30",
)

REJECT = {
    "G1 X1 F100.": "error:2",
    "G51 X0. Y0.": "error:28",
    "G51 P0": "error:19",
    "G51 P-1.": "error:19",
    "G51 P0.0001": "error:39",
    "G51 P999999.": "error:39",
    "G50 X1.": "error:20",
    "G1 G51 X0. Y0. P2.": "error:20",
    "G51 G1 X0. Y0. P2.": "error:20",
    "G82 X1. Y1. Z-1. R0.1 P1 F10.": "error:2",
    "G103 P1": "error:20",
    "G154": "error:28",
    "G154 P4": "error:29",
    "G187 P1.5": "error:23",
    "G187 P4": "error:39",
    "G187 E-0.1": "error:4",
    "G187 E0.02": "error:39",
    "G43": "error:28",
    "G43 H1.5": "error:23",
    "G43 H-1": "error:4",
    "G43 H3000000000": "error:38",
    "G10": "error:28",
    "G10 L10 R1.": "error:28",
    "G10 L10 P1": "error:28",
    "G10 L10 P1.5 R1.": "error:23",
    "G10 L10 P1.0005 R1.": "error:23",
    "G21 G90 G10.004 L10 P1 R1.": "error:23",
    "G21 G90 G10 L10.004 P1 R1.": "error:23",
    "G10 L10 P-1 R1.": "error:4",
    "G10 L10 P0 R1.": "error:38",
    "G21 G90 G10 L10 P33 R1.": "error:38",
    "G10 L10 P1 R1": "error:2",
    "G10 L10 P1 R1. Z0.": "error:20",
    "G10 L11 P1 R1.": "error:20",
    "G10 L12 P1 R1.": "error:28",
    "G10 L13 P1 R1.": "error:20",
    "G90 G10 L10 P1 R1.": "error:28",
    "G21 G10 L10 P1 R1.": "error:28",
    "H00": "error:36",
    "T3000000000 M6": "error:38",
    "N3000000000": "error:27",
    "O3000000000": "error:39",
    "G1 X1. F10. M5": "error:20",
    "G2 I1. J0. F10. M5": "error:20",
    "G4 P1. M5": "error:20",
    "G28 M5": "error:20",
    "G55 M3": "error:20",
    "M3 M8": "error:21",
    "M7": "error:20",
    "M42": "error:20",
    "M104": "error:20",
    "M97 P100": "error:20",
    "M98 P100": "error:20",
    "M99": "error:20",
    "G41": "error:28",
    "G42": "error:28",
    "G1 G41 D1.5 X1. Y0. F10.": "error:23",
    "G41.1 D1": "error:20",
    "G42.1 D1": "error:20",
}

COLLISIONS = (
    "G5",
    "G7",
    "G8",
    "G10 L2 P1 X0.",
    "G28.1",
    "G30",
    "G33",
    "G38.2 X1. F10.",
    "G43.1 Z1.",
    "G43.2 H1",
    "G59.1",
    "G59.2",
    "G59.3",
    "G61",
    "G64",
    "G65 P100",
    "G66 P100",
    "G67",
    "G70",
    "G71",
    "G72",
    "G76",
    "G84 X0. Y0. Z-1. R0.1 F10.",
    "G85 X0. Y0. Z-1. R0.1 F10.",
    "G86 X0. Y0. Z-1. R0.1 F10.",
    "G89 X0. Y0. Z-1. R0.1 F10.",
    "G92 X0.",
    "G92.1",
    "G92.2",
    "G92.3",
    "G96 S100.",
    "G97 S100.",
    "U1.",
    "V1.",
    "W1.",
    "G0 A1.",
    "G0 B1.",
    "G0 C1.",
    "M48",
    "M49",
    "M50",
    "M51",
    "M53",
    "M56",
    "M60",
    "M61",
    "M62 P0",
    "M63 P0",
    "M64 P0",
    "M65 P0",
    "M66 P0 L0",
    "M67 E0 Q0.",
    "M68 E0 Q0.",
    "M70",
    "M71",
    "M72",
    "M73",
)

NGC_REJECT = (
    "#100=2",
    "G1 X[#100] F10.",
    "O100 IF[1]",
    "O100 ENDIF",
)

STOCK_ACCEPT = (
    "G1 X1 F5",
    "G10 L2 P1 X0",
    "G28.1",
    "G61",
    "G85 X0 Y0 Z-1 R0.1 F5",
    "M48",
)


def simulator_output(simulator: pathlib.Path, line: str, *, check_mode: bool = True) -> str:
    payload = (("$C\n" if check_mode else "") + line + "\n\x06").encode()
    with tempfile.TemporaryDirectory(prefix="grblhal-haas-") as workdir:
        result = subprocess.run(
            [str(simulator), "-n", "-t", "0"],
            input=payload,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            cwd=workdir,
            timeout=5,
            check=False,
        )

    if result.returncode != 0:
        raise RuntimeError(
            f"simulator exited {result.returncode}: {result.stderr.decode(errors='replace')}"
        )

    return result.stdout.decode(errors="replace")


def response(simulator: pathlib.Path, line: str, *, check_mode: bool = True) -> str:
    output = simulator_output(simulator, line, check_mode=check_mode)

    replies = [
        item.strip()
        for item in output.replace("\r", "").splitlines()
        if item.strip() == "ok" or item.strip().startswith("error:")
    ]
    if not replies:
        raise RuntimeError(f"no parser response for {line!r}")
    return replies[-1]


def check_binary(path: str) -> pathlib.Path:
    binary = pathlib.Path(path).expanduser().resolve()
    if not binary.is_file():
        raise SystemExit(f"simulator not found: {binary}")
    return binary


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("simulator", help="Haas-enabled grblHAL_sim executable")
    parser.add_argument("--stock", help="optional stock grblHAL_sim executable")
    parser.add_argument("--ngc", action="store_true", help="also check fail-closed behavior in an NGC-expression build")
    args = parser.parse_args()

    simulator = check_binary(args.simulator)
    failures: list[str] = []

    for line in ACCEPT:
        actual = response(simulator, line)
        if actual != "ok":
            failures.append(f"accept {line!r}: got {actual}")

    for line, expected in REJECT.items():
        actual = response(simulator, line)
        if actual != expected:
            failures.append(f"reject {line!r}: got {actual}, expected {expected}")

    for line in COLLISIONS:
        actual = response(simulator, line)
        if actual != "error:20":
            failures.append(f"collision {line!r}: got {actual}, expected error:20")

    if args.ngc:
        for line in NGC_REJECT:
            actual = response(simulator, line)
            if actual != "error:20":
                failures.append(f"NGC collision {line!r}: got {actual}, expected error:20")

    actual = response(simulator, "G28", check_mode=False)
    if actual != "error:46":
        failures.append(f"unhomed real-mode G28: got {actual}, expected error:46")

    actual = response(simulator, "G53 G0 X1.", check_mode=False)
    if actual != "error:46":
        failures.append(f"unhomed real-mode G53: got {actual}, expected error:46")

    parameters = simulator_output(simulator, "$#", check_mode=False)
    parameters_after_startup = parameters.split("GrblHAL", 1)[-1]
    for marker in ("[T:1|", "[T:16|", "[TLO:"):
        if marker not in parameters_after_startup:
            failures.append(f"$# report missing {marker!r}")
    if "error:" in parameters_after_startup:
        failures.append("$# report returned an error")

    if args.stock:
        stock = check_binary(args.stock)
        for line in STOCK_ACCEPT:
            actual = response(stock, line)
            if actual != "ok":
                failures.append(f"stock regression {line!r}: got {actual}")

    if failures:
        print("Haas parser smoke tests failed:", file=sys.stderr)
        for failure in failures:
            print(f"  - {failure}", file=sys.stderr)
        return 1

    count = len(ACCEPT) + len(REJECT) + len(COLLISIONS) + 3
    if args.ngc:
        count += len(NGC_REJECT)
    if args.stock:
        count += len(STOCK_ACCEPT)
    print(f"Haas parser smoke tests passed ({count} cases).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
