# Haas mill compatibility profile

This is an opt-in compatibility profile for a conservative subset of Haas mill G-code. It is not a Haas control emulator, a Haas lathe dialect, or a substitute for proving a program in check mode and then running it above the workpiece at restricted overrides. Tool-length behavior targets traditional explicit-`G43 Hn` Haas posts (the pre-NGC-100.21/workbook model); it does not implement newer NGC automatic offset application on tool change or persistent group-8 state.

The profile fails closed when a Haas command conflicts with an existing grblHAL meaning. Unsupported motion, tool-change, pallet, workholding, relay, probing and tapping commands return an error instead of being ignored or executed with native grblHAL semantics.

## Enabling the profile

Build the selected hardware driver and core with:

```text
-DHAAS_MILL_GCODE_ENABLE=1
```

For the verified BigTreeTech Octopus Max EZ toolchain, dependency pins, target
commands, image checks and Linux setup, follow the
[hardware build guide](../BUILD.md).

The profile requires `COMPATIBILITY_LEVEL <= 1` and enables `ENABLE_ACCELERATION_PROFILES`. Fresh settings default the subroutine pre-scan option to enabled. After installing it over an existing build, reset settings or enable bit 0 of setting `$700` so seekable-file M97 calls can resolve their local `N` targets.

Optional compile-time settings are:

```text
HAAS_MILL_STRICT_NUMBERS=1   Reject ambiguous non-zero literals without a decimal point
HAAS_MILL_ALLOW_USER_MCODES=0  Block native user-M-code handlers unless explicitly audited
HAAS_MILL_NATIVE_M98_ENABLE=0  Block the non-Haas native file-macro resolver by default
HAAS_MILL_M7_SHOWER_COOLANT_ENABLE=0  Reject M07 unless native mist is wired as shower coolant
HAAS_M97_STACK_DEPTH=10      Maximum nested M97 calls
HAAS_G187_DEFAULT_PROFILE=2  Profile restored by bare G187, reset, M02 or M30
HAAS_MILL_TOOL_REGISTERS=16  Persistent H/D-register count (configurable through 32)
HAAS_MILL_CUTTER_COMP_ENABLE=1  Enable the bounded 2D cutter-compensation engine
```

The profile enables 16 built-in persistent H/D tool records by default. This count
fits the core's default 2 KiB NVS allocation for 3- through 8-axis builds;
boards with enough NVS may configure up to 32. A board may define `N_TOOLS`
directly, and an external writable table provider may use `N_TOOLS=0`.
`GRBL_NVS_SIZE` plus driver/plugin allocations must fit the physical NVS.
Changing the built-in table size changes the NVS layout, so back up settings
and offsets before reflashing and perform the driver's required settings reset
afterward. The built-in G10 writer rejects a live write when the RAM NVS buffer
has no physical EEPROM/FRAM/flash backing; it will not label a reboot-volatile
value as persistent.

## Implemented Haas behavior

| Area | Behavior in this profile |
| --- | --- |
| Program framing | `%`, slash block delete, comments, `N` lines, and numeric `O00000` through `O99999` program headers are accepted. |
| Basic mill motion | In `Mode_Standard`, existing grblHAL `G00`-`G03`, `G17`-`G21`, `G40`-`G42`, `G49`, integer `G53`-`G59`, `G73`, `G80`-`G83`, `G90`, `G91`, `G93`, `G94`, `G98` and `G99` remain available subject to normal driver capabilities and the cutter-compensation restrictions below. `G53` requires every selected axis to be homed and is rejected while G51 scaling is active. Laser/lathe modes, `G92`, `G96`/`G97`, rotary `A`/`B`/`C`, and native lathe `U`/`V`/`W` semantics are rejected. `G73` and `G83` accept the audited Q-only peck form with zero implicit dwell; all supported drilling cycles require `G17`, and plane changes during an active canned cycle require `G80` first. |
| Dwell | Haas lexical P behavior is preserved for literal `G04`: `P10` is 10 ms while `P10.` is 10 seconds. NGC/Haas macro expressions are outside this profile and are rejected. |
| Return to zero | `G28` requires the requested axes to be homed, performs an optional intermediate move, then rapids the selected axes (or all axes when none are named) to grblHAL's safe post-homing reference. That reference is used instead of literal coordinate zero so the move cannot undo the configured switch pull-off. It then cancels tool-length compensation under the profile's traditional/workbook semantics. Native stored-position `G28.1` is rejected. `G29` is not implemented. |
| Scaling | `G50` cancels scaling and accepts no value words. `G51 [Xcenter] [Ycenter] [Zcenter] Pfactor` uses a work-coordinate center and one factor in the Haas range `0.001` through `999.999`. Omitted `P`, native `IJK` factors, setting-derived factors, rotary axes and canned cycles while scaling is active are rejected. Changes commit only after the whole block validates. |
| Extended work offsets | `G110`, `G111`, `G112` and `G154 P1` through `P3` map to the three persistent extended core slots and are reported canonically as `G110` through `G112`, so modal output round-trips through the Haas parser. `G154 P4` through `P99` are rejected because the current NVS layout has no storage for them. |
| Look-ahead limiting | Bare `G103` and `G103 P0` are accepted because they remove a limit. Positive limits are rejected; they would require file-interpreter and planner-buffer semantics that core does not expose. |
| Smoothing | `G187 P1`, `P2`, and `P3` select deterministic rough, medium and finish acceleration factors for programmed toolpath acceleration and junction limits. `E` is converted to millimetres and may only tighten the configured junction deviation; the conservative minimum of both adjoining segments is used at a junction. Machine-managed homing, parking and tool-change moves are unaffected. Bare `G187` restores configured defaults. See the approximation note below. |
| Tool registers | `G20/G21 G90/G91 G10 L10 Pn Rvalue` programs H length geometry. `L12` programs signed D diameter geometry; core stores half that value as radius. Every write must spell out its unit and distance modes. H writes require `G49`; D writes require `G40`. `$#` reports each combined tool record and active TLO, while `$RST=#` asks the active provider to clear every record together with coordinate offsets. Check mode uses a full-record RAM shadow, so following `G43 Hn` and `G41/G42 Dn` blocks see validated values without writing NVS. Put all G10 writes before the first M97; writes after it or in its scanned tail are rejected. |
| Cutter compensation | `G41 Dn` and `G42 Dn` select signed D geometry and offset left/right relative to travel; a negative stored D reverses the side. Entry and `G40`/`D00` departure must be a same-block `G01` XY move at least as long as the absolute effective radius. While active, the bounded subset accepts only continuous `G01`/`G02`/`G03` XY contour blocks in `G17` and `G94`; stops, tool changes, spindle/coolant actions and other modal changes are rejected until a valid departure completes. See the limits below. |
| Tool length | `G43 Hn` requires an explicit integer `H`, uses only the Z offset from the configured persistent tool table, and applies the newly selected offset when motion shares the block. Nonzero X/Y vector offsets are rejected because those belong to unsupported `G143`. `G43 H0` (including zero-padded `G43 H00`) and `G49` cancel compensation; a standalone `H00` is rejected. Under this profile's traditional/workbook model, `G28`, `M02`, `M30`, and parser reset also cancel it. A missing table, missing H or invalid nonzero H is an error. |
| Local subprograms | In a seekable VFS/SD file, `M97 Pnnnn [Lcount]` calls a forward or backward local `Nnnnn` target with repeat and nested-call support. Bare `M99` returns. The pre-scan indexes standalone targets; each target `N` label must be on its own block. Missing targets are rejected before the first runtime block. Pre-scan validation is transactional, so a trailing subroutine cannot alter the main program's initial modal state. Missing seek callbacks, failed seeks, closed files and stale return frames are errors. |
| Program stops | Executed `M00` and enabled `M01` stop every spindle and all coolant before pausing. |
| Tool change | `M06` stops every spindle and all coolant before invoking the configured ATC or manual tool-change implementation. Tool-change Z motion, spindle orientation, clamp feedback and interlocks remain the responsibility of that implementation. |
| Coolant | `M08` requires an advertised flood-coolant output and `M09` turns coolant off. `M07` is rejected by default because Haas defines it as shower coolant while core calls the output mist; it is available only with the explicit audited mapping option above. |
| Program end | `M02`/`M30` perform the supported deterministic reset, including cancelling G51 and tool-length compensation, cancelling any canned cycle, restoring G98, and restoring the configured G187 profile. The native optional `M30` pallet-shuttle callback is suppressed; pallet functions remain unsupported. |
| M-code rule | More than one M-code in a block is rejected. Because native core executes several M groups before G-code actions while Haas executes M codes at block end, this profile also rejects G and M commands combined in one block. Keep M codes on dedicated blocks. |

### Programming H and D registers

Cancel compensation before editing a register, then use Haas `G10 L10`:

```gcode
G49
G21 G90 G10 L10 P1 R123.456  (set H01 to 123.456 mm)
G21 G91 G10 L10 P1 R-0.010   (subtract 0.010 mm from H01)
G90
G43 H1                       (apply H01)
```

The unit (`G20`/`G21`) and distance (`G90`/`G91`) word are required on every
register-write block so check mode and file pre-scan cannot inherit a different
modal interpretation. In inch mode, `R` is converted from inches.
`G90 ... R0.` clears one H
register. Use `$#` to inspect all entries. `$RST=#` clears every tool entry,
but also clears coordinate offsets and is therefore not a per-tool command.
For a file that uses `M97`, keep these register writes in the main body before
the first `M97`; local-subprogram writes and later main-body writes fail closed.

Program D geometry only while `G40` is active. This profile fixes Haas Setting
40 semantics to **diameter input**: `R` is the displayed diameter and the core
stores its signed radius internally.

```gcode
G40
G21 G90 G10 L12 P1 R12.000  (set D01 diameter geometry to 12 mm)
G21 G91 G10 L12 P1 R-0.020  (reduce D01 diameter by 0.020 mm)
G90
G01 G41 D1 X20. Y0. F200.  (left-compensated lead-in)
```

The core table stores one combined Z length and one signed radius per tool
record. Separate Haas length wear (`L1`/`L11`), diameter wear (`L13`), and
max-RPM (`L14`) registers are not represented and are rejected rather than merged silently.
Tool names and changer pockets are provider metadata and are not programmed by
this command.

The built-in table has transactional write and host-tested NVS behavior. An
external table used with `N_TOOLS=0` must publish a nonzero `n_tools`, provide
`get_tool`, `get_tool_by_idx`, `set_tool`, and `clear`, return an entry whose
`tool_id` matches `P`, and make a failed `set_tool` atomic (no RAM or
backing-store change). The current table API has no separate dry-run validation
callback, so check mode validates an external entry and its computed value but
cannot prove that provider's later live write will succeed.

`M97` cannot work on a one-pass serial stream. It needs a seekable, readable file provider that performs the core subroutine pre-scan, and streamed files must end in CR or LF; an unterminated final block is rejected before execution because the stock SD provider otherwise changes pass state before delivering its synthetic newline. Missing targets, duplicate targets, code on a target-label block and stack overflow are errors. `M99 P` jumps are not implemented. A bare main-program `M99` can rewind only when the active file provider implements the existing program-completion callback; otherwise it is rejected.

Haas `M98` is rejected by default. The stock SD provider falls back to `/Pnnnn.macro`, which is not Haas `Onnnnn` program resolution, and its independent call stack cannot be unwound safely by core after every parser failure. `HAAS_MILL_NATIVE_M98_ENABLE=1` exposes that native behavior only for a build with an audited provider; it does not by itself make the resolver Haas-compatible.

`G187` is necessarily an analogue. Haas does not publish its HSM trajectory algorithm or acceleration percentages. This implementation maps P1/P2/P3 to 100%, 60% and 20% of configured acceleration and maps `E` to grblHAL junction deviation. `E` must be no greater than the configured `$11` value, so it can tighten but never loosen the machine's corner limit. The conservative minimum of adjacent blocks' profile factors and effective `E` tolerances is used at each junction. It cannot reproduce a Haas toolpath exactly.

### Cutter-compensation limits

This is a bounded, opt-in 2D implementation, not an exact clone of Haas
Setting 58 interference handling. It uses roll corners and one local junction
of look-ahead; Haas documents checking the current and next two XY moves.
Global experimental look-ahead in the imported geometry engine is disabled.

- Compensation is `G17`/XY and `G94` only. Z/helical motion, rotary axes,
  full-circle arcs, multi-turn `P` arcs, `G41.1` and `G42.1` are rejected.
- Activate with explicit nonzero `D1` through the configured table limit on a
  `G01` XY lead-in. The lead must be at least `abs(D radius)`.
- Cancel with `G40` or `D00` on a `G01` XY departure meeting the same length
  rule. Standalone `G40` remains accepted only when compensation is already off.
- Between entry and departure, use only `G01`, `G02` and `G03` XY contour
  moves (plus `F`, `N` and comments). Dwell, rapid, WCS/plane/unit/distance
  changes, scaling, canned cycles, G10, spindle/coolant M codes, tool change,
  program stop/end and M97 are rejected because the engine buffers one move.
- Single-block mode is rejected while entering, running or leaving a
  compensated contour; its stop-after-each-source-block behavior is not
  compatible with the engine's one-move geometry delay.
- Inside arcs must be larger than the effective cutter radius. Geometry errors
  return cutter-compensation error 92. Check mode runs compensated endpoints
  through native motion validation without queuing physical motion. A live
  geometry error discards the delayed contour, selects `G40`, and reconciles
  parser position to the last planner endpoint; reset and re-establish the
  intended start point before continuing the job.
- Complete the contour with `G40`/`D00` before `M02` or `M30`. Cutter
  compensation inside an M97 local subprogram or its linear pre-scan is not
  supported. Opening a streamed job while compensation is already active is
  rejected. Closing `%` or file EOF with compensation active is an error; EOF
  discards the incomplete buffered geometry and resets the parser to `G40`.

## Decimal-point safety

Haas Setting 162 changes the meaning of omitted decimal points, and feed values have related Setting 77 behavior. Core does not have those run-time settings. With `HAAS_MILL_STRICT_NUMBERS=1`, a non-zero literal without a decimal point is rejected for dimensional axes, arc/cycle words and feed:

```gcode
G01 X1. F20.     (accepted)
G01 X1 F20.      (rejected as ambiguous)
```

Zero, integer identifiers such as `H`, `L`, `N`, `P`, `S` and `T`, and expression results are not subject to that check. A non-zero G82 dwell `P` must contain a decimal point. Set `HAAS_MILL_STRICT_NUMBERS=0` only when the input is known to use default-to-float address semantics.

## Commands intentionally rejected

The following native commands are intercepted because their Haas mill meanings differ or the implementation is incomplete:

- G-code: `G05`, `G07`, `G08`, unsupported `G10` forms (`L1`, `L2`, `L11`, `L13`, `L14`, `L20`, and axis-word forms), `G28.1`, `G30`, `G33`, `G38.x`, `G41.1`/`G42.1`, `G43.1`/`G43.2`, direct `G59.1`-`G59.3`, `G61`, `G64`, `G65`-`G67`, mill pattern cycles `G70`-`G72`, `G76`, `G84`-`G86`, `G89`, and all `G92` coordinate-shift forms. Native persisted G92 data is ignored while the profile is active so it cannot become a hidden transform that Haas G-code cannot clear.
- M-code: `M48`-`M51`, `M53`, `M56`, `M60`-`M68`, `M70`-`M73`, and native `M98` unless its explicitly audited option is enabled.
- Unsupported Haas features also include full `G154 P1`-`P99`, `G09`, `G12`/`G13`, `G29`, `G31`, positive `G103` limits, rotary/5-axis functions, parameter assignment and flow-control syntax from full Haas macros, Haas system variables, and most machine-option M-codes.

In particular, core's parsed `G85`, `G86` and `G89` modes do not currently have matching motion dispatch, and its `G84` is not encoder-synchronised Haas rigid tapping. This profile therefore rejects them.

## Hardware boundaries

ATC motion, spindle orientation, rigid tapping, probing, tool setters, through-spindle coolant, brakes, conveyors, relays, doors, workholding, pallet changers and robots need explicit HAL capabilities, mapped I/O and machine-specific interlocks. A postprocessor cannot safely infer those capabilities. Add such functions in the target driver or a dedicated plugin and return an error whenever required hardware or feedback is unavailable.

Native user-M-code handlers are blocked by default because common grblHAL plugins assign non-Haas meanings to codes such as M42 or M104. Set `HAAS_MILL_ALLOW_USER_MCODES=1` only for a build whose complete handler chain implements the intended Haas machine semantics. Likewise, set `HAAS_MILL_M7_SHOWER_COOLANT_ENABLE=1` only when the output core names `mist` is physically wired and interlocked as Haas shower coolant.

Before real motion:

1. Validate the complete file in check mode.
2. Confirm every tool, work offset and unit mode.
3. Run above the workpiece with spindle disabled and reduced rapid/feed overrides.
4. Verify each machine-specific M-code and tool-change interlock independently.

## Compatibility references

This profile was checked against Haas's official [mill G-code list](https://www.haascnc.com/service/online-operator-s-manuals/mill-operator-s-manual/mill---g-codes.html), [mill M-code list](https://www.haascnc.com/service/online-operator-s-manuals/mill-operator-s-manual/mill---m-codes.html), and [basic programming guide](https://www.haascnc.com/service/online-operator-s-manuals/mill-operator-s-manual/mill---basic-programming.html). The implemented special cases use the official pages for [G10 offset programming](https://www.haascnc.com/service/codes-settings.type%3Dgcode.machine%3Dmill.value%3DG10.html), [G41 cutter compensation](https://www.haascnc.com/service/codes-settings.type%3Dgcode.machine%3Dmill.value%3DG41.html), [Setting 40 diameter/radius display](https://www.haascnc.com/service/codes-settings.type%3Dsetting.machine%3Dmill.value%3DS40.html), [G51 scaling](https://www.haascnc.com/service/codes-settings.type%3Dgcode.machine%3Dmill.value%3DG51.html), [G187 accuracy control](https://www.haascnc.com/service/codes-settings.type%3Dgcode.machine%3Dmill.value%3DG187.html), [M97 local subprograms](https://www.haascnc.com/service/codes-settings.type%3Dmcode.machine%3Dmill.value%3DM97.html), and [Setting 162 decimal interpretation](https://www.haascnc.com/service/codes-settings.type%3Dsetting.machine%3Dlathe.value%3DS162.html).

Tool-length cancellation follows Haas's [2015 mill programming workbook](https://www.haascnc.com/content/dam/haascnc/en/service/reference/programming-workbooks/mill---programming-workbook.pdf). Haas documents different automatic/persistent behavior beginning with NGC software 100.21.000.1100 on its current [G44 tool-length page](https://www.haascnc.com/service/codes-settings.type%3Dgcode.machine%3Dmill.value%3DG44.html); that newer behavior is deliberately outside this profile.

## Host smoke tests

Build the grblHAL Simulator once with this core and `-DHAAS_MILL_GCODE_ENABLE=1`, then run:

```text
python3 tests/haas/test_parser.py /path/to/grblHAL_sim
```

Pass a stock simulator with `--stock /path/to/stock/grblHAL_sim` to also check that the default, non-Haas build retains its native behavior.
Pass `--ngc` when the Haas binary was built with `NGC_EXPRESSIONS_ENABLE=1` to verify that incompatible native expression and flow-control syntax remains fail-closed.

The standalone host integration harness verifies M97 pre-scan/seek/repeat/return behavior, forward and backward targets, missing targets, seek and lifecycle failures, transactional pre-scan/G51/G187/canned-cycle updates, persistent and shadow H/D-register programming, cutter-compensation parser/adapter/planner geometry, one-shot state restoration, reset semantics and hardware fail-closed behavior. A second target exercises the geometry engine directly:

```text
cmake -S tests/haas -B /tmp/grblhal-haas-host-tests
cmake --build /tmp/grblhal-haas-host-tests -j
ctest --test-dir /tmp/grblhal-haas-host-tests --output-on-failure
```
