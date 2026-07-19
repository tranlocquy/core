# FANUC G-code compatibility

This fork enables `FANUC_GCODE_DIALECT` by default. The option is compile-time configurable in
`config.h` and adds the FANUC-specific parsing rules that differ from normal grblHAL behavior.

## Added dialect behavior

- Standalone numeric program headers such as `O1234` and `N10 O1234` are accepted as metadata.
- `%` program delimiters use grblHAL's existing program start/end handling.
- `G4 X1.5` dwells for 1.5 seconds.
- `G4 P1500` dwells for 1.5 seconds; FANUC `P` dwell values are milliseconds.
- `P` dwell values in `G82`, `G84`, `G86`, and `G89` canned cycles are also milliseconds.

Set `FANUC_GCODE_DIALECT=Off` in the driver build to restore native grblHAL dwell semantics, where
`G4` requires `P` and `P` is measured in seconds.

## Already supported by grblHAL

The core already implements the commonly used FANUC machining subset, including:

- `G0`-`G3`, planes, inch/mm, absolute/incremental distance, and work offsets
- `G40`, `G43 H...`, `G49`, and tool tables when enabled by the driver
- `G64`, `G73`, `G80`-`G86`, `G89`, `G98`, and `G99`
- `M3`-`M6`, `M8`, `M9`, and manual or automatic tool-change workflows
- Macro parameters and expressions when `NGC_EXPRESSIONS_ENABLE=On`
- `M98 P... L...` and `M99` through the SD card or littlefs plugin

For internal `M98` subprograms, enable the local filesystem plugin and set `$700=1`. The main
program must end with `M2` or `M30`, and subprograms must follow it:

```gcode
%
O1000
G21 G17 G40 G49 G80 G90
M98 P2000 L2
M30

O2000
G91 G1 X10 F500
G90
M99
%
```

With `$700=0`, `M98 P2000` resolves an external `P2000.macro` file instead.

## Not emulated

This option does not silently ignore unsupported machine functions. Controller-specific features,
PMC commands, proprietary high-speed modes, and FANUC Macro B `IF ... GOTO` syntax still require a
postprocessor or plugin. grblHAL's expression flow control uses its documented O-word syntax.
