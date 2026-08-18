# Haas host tests

The parser smoke test drives already-built Simulator binaries:

```sh
python3 tests/haas/test_parser.py /path/to/haas/grblHAL_sim \
  --stock /path/to/default/grblHAL_sim
```

For a build with native NGC expressions enabled, add `--ngc` to verify that
the incompatible expression and flow-control surface remains rejected.

The core integration test is a standalone host build. It supplies a minimal
Simulator-style HAL and a seekable in-memory VFS test double, so it exercises local-target
registration, prescan, successful and failed stream repositioning, `L`
repeats, `M99` returns, missing/stale target guards, transactional prescan,
G51/G187 and canned-cycle state, persistent/shadow H and D registers,
cutter-compensation parser/adapter/planner behavior, lifecycle restoration,
reset behavior, and fail-closed hardware behavior without machine hardware.
The companion `haas_cutter_comp_engine` target checks line/arc geometry and
lead boundaries directly:

```sh
cmake -S tests/haas -B /tmp/grblhal-haas-host-tests
cmake --build /tmp/grblhal-haas-host-tests --target haas_m97_integration -j
ctest --test-dir /tmp/grblhal-haas-host-tests --output-on-failure
```

The test project always compiles the containing core checkout with
`HAAS_MILL_GCODE_ENABLE=1`; it does not modify the core build configuration or
require a separate Simulator checkout.

For AddressSanitizer and UndefinedBehaviorSanitizer on a host compiler:

```sh
cmake -S tests/haas -B /tmp/grblhal-haas-host-tests-asan \
  -DCMAKE_C_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
  -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined"
cmake --build /tmp/grblhal-haas-host-tests-asan -j
ASAN_OPTIONS=detect_leaks=0 ctest \
  --test-dir /tmp/grblhal-haas-host-tests-asan --output-on-failure
```
