# Building Haas-enabled firmware

This repository is the grblHAL **core**. A board-specific driver repository is
required to produce firmware. The procedure below builds this branch for the
BigTreeTech Octopus Max EZ v1.0 with the external
[`dresco/STM32H7xx`](https://github.com/dresco/STM32H7xx) driver.

The documented configuration is deliberately pinned because the current
STM32H7xx driver checkout and its default submodules predate this core's VFS and
task callback APIs. A stock driver clone will not build this branch without the
dependency updates and compatibility patch below.

These targets have been compiled, statically inspected, and host-tested. They
have **not yet been exercised on a physical Octopus Max EZ machine**. Treat the
first board and machine runs as controlled bring-up tests, not production
validation. The generic grblHAL Web Builder does not include this fork's Haas
core or the required driver patch; use the local workflow in this document.

## Workflow at a glance

1. Install the pinned PlatformIO Core in a Python virtual environment.
2. Fetch the STM32H7xx driver, this core branch, and the pinned plugins.
3. Apply the supplied driver compatibility/toolchain patch.
4. Build the target matching the installed EZ2209 or EZ5160 modules.
5. Extract and verify the raw bootloader-safe image from the ELF.
6. Run the host tests, then flash by FAT32 microSD and perform controlled
   first-boot checks.

## Supported build matrix

| Item | Verified configuration |
|---|---|
| Board | BigTreeTech Octopus Max EZ v1.0 |
| MCU | STM32H723ZET6, 25 MHz HSE |
| Bootloader | Factory 128 KiB SD bootloader preserved |
| Application address range | `0x08020000` through `0x0807FFFF` |
| Application capacity | 393,216 bytes (384 KiB) |
| Default machine shape | 3 axes; the driver map exposes at most 6 motors/axes |
| Stepper-driver variants | EZ2209/TMC2209 UART or EZ5160/TMC5160 SPI |
| Host build tool | PlatformIO Core 6.1.19 |
| PlatformIO STM32 platform | `ststm32` 19.7.1 |
| ARM compiler | `toolchain-gccarmnoneeabi` 1.140201.0 (GCC 14.2.1) |
| Haas feature flag | `HAAS_MILL_GCODE_ENABLE=1` |

The MCU is rated for 550 MHz, while the current STM32H7xx driver configures this
board at 480 MHz. The produced image includes USB CDC, SD-card support, the
Trinamic plugin, onboard 24C32 EEPROM support, 16 persistent H/D registers, and
the bounded G17 cutter-compensation engine.

> **Do not guess the stepper-driver variant.** Build and flash only the target
> matching the EZ driver modules physically installed on the board. Ask for a
> separate configuration before using another driver family or a 4- through
> 6-axis machine.

## Prerequisites

### Required for firmware builds

- Git with submodule support.
- Python 3.9 or newer. PlatformIO documents Python 3.7 as its minimum, but the
  workflow here was validated with Python 3.9.
- PlatformIO Core 6.1.19 installed in a virtual environment.
- Internet access for the initial PlatformIO framework/toolchain download and
  for fetching Git submodules.
- At least 3 GB of free disk space for the source, STM32 framework,
  compiler, and build trees.

### Required only for flashing and first-boot checks

- A FAT32-formatted microSD card.
- A USB serial terminal or compatible grblHAL sender for post-flash checks.
- A known-good prior firmware image and a backup of the machine settings.

Do not install PlatformIO with `sudo`. PlatformIO's
[recommended installer](https://docs.platformio.org/en/stable/core/installation/methods/installer-script.html)
and a normal Python virtual environment both keep it isolated from the system
Python installation.

### Optional, but required for host regression tests

- CMake 3.15 or newer.
- A C11 compiler and normal build tool (`gcc`/`make`, Clang, or Ninja).

## Linux setup

Linux is the recommended command-line build environment. The SD-card firmware
build itself needs Git, Python, and PlatformIO; CMake and a native compiler are
only needed for the host test suite.

### Ubuntu, Debian, and WSL2 Ubuntu

```bash
sudo apt-get update
sudo apt-get install --yes git ca-certificates python3 python3-venv

# Optional host-test dependencies:
sudo apt-get install --yes cmake build-essential

python3 -m venv "$HOME/.venvs/grblhal-pio"
source "$HOME/.venvs/grblhal-pio/bin/activate"
python -m pip install --upgrade pip
python -m pip install "platformio==6.1.19"

pio --version
python --version
git --version
```

For a firmware-only Fedora setup, install `ca-certificates git python3
python3-pip`; add `cmake gcc make` for host tests. For a firmware-only Arch
Linux setup, install `ca-certificates git python python-pip`; add `cmake
base-devel` for host tests. Then create and use the same virtual environment
shown above.

USB permissions are not needed to compile or to use the SD-card bootloader. If
you also want direct USB serial/DFU access, install PlatformIO's official
[`99-platformio-udev.rules`](https://docs.platformio.org/en/stable/core/installation/udev-rules.html)
and inspect the device and its owning group:

```bash
pio device list
ls -l /dev/ttyACM0

# Debian/Ubuntu and Fedora commonly use dialout:
sudo usermod -aG dialout "$USER"

# Arch commonly uses uucp instead:
# sudo usermod -aG uucp "$USER"
```

Use the group actually shown on your system, then log out and back in. These
steps are optional for the documented SD-card path. In WSL2, build in WSL but
copy the finished image to the microSD card from Windows unless the card is
explicitly mounted in WSL.

### Linux environment check

```bash
pio system info
```

Do not install a separate system-wide ARM compiler. The pinned PlatformIO
package supplies the compiler used by this build.

## macOS setup

Install Apple's command-line tools, then use either Homebrew Python or another
current Python 3 installation:

```bash
xcode-select --install

# If Homebrew is available:
brew install git python cmake

python3 -m venv "$HOME/.venvs/grblhal-pio"
source "$HOME/.venvs/grblhal-pio/bin/activate"
python -m pip install --upgrade pip
python -m pip install "platformio==6.1.19"
pio --version
```

Apple Silicon requires the ARM-native compiler package pinned by the supplied
driver patch. Without it, the driver selects an old Intel-only GCC 7 package
and fails with `Bad CPU type in executable`.

## Windows setup

WSL2 Ubuntu is recommended and uses the Linux instructions above. A native
Windows build can use Git for Windows, Python 3, and PlatformIO Core, but the
commands below assume a POSIX shell and have not been validated in PowerShell.
The PlatformIO IDE extension for VS Code includes PlatformIO Core; run the same
`pio` commands from its terminal after applying the documented source changes.

## Fetch the validated dependency set

Create a dedicated build directory. The commands below do not modify your main
core checkout.

```bash
mkdir -p "$HOME/src/grblhal-haas-fw"
cd "$HOME/src/grblhal-haas-fw"

git clone --recurse-submodules https://github.com/dresco/STM32H7xx.git
cd STM32H7xx
git checkout --detach bfe5d4f6ec271cc9929336244c3b1c8e55d1d040
git submodule update --init --recursive
```

Replace only the driver's pinned core revision with the Haas branch from this
fork:

```bash
git -C grbl fetch https://github.com/tranlocquy/core.git codex/haas-gcode-support
git -C grbl checkout --detach FETCH_HEAD
git -C grbl rev-parse HEAD
```

The Haas branch is intentionally fetched at its current tip so ongoing test
changes can be built. Record the printed core SHA with every firmware artifact;
the initial implementation commit was
`c686d29666090bd1208b982cae6da50796c84237`, but later documentation or fixes
may move the branch. The driver, plugin, platform, framework, and compiler
inputs remain pinned below.

To reproduce the original 2026-08-18 feature snapshot rather than branch tip,
check it out explicitly after obtaining this guide and patch:

```bash
git -C grbl checkout --detach c686d29666090bd1208b982cae6da50796c84237
```

Pin the plugin revisions used by the verified firmware builds:

```bash
git -C sdcard fetch origin
git -C sdcard checkout --detach 03f4f5d7be30fe9fef4c09b829420f141874e0a1

git -C plugins fetch origin
git -C plugins checkout --detach bacbc68e302b762861c26135d3647370b8898534

git -C eeprom fetch origin
git -C eeprom checkout --detach 0c278db74edc38303b9d86583a7d51a1ec1be51e

git -C motors checkout --detach 7567c340cf97c7d2e1c212d1b1f94b023fd51cbe
git -C trinamic checkout --detach 9b304175318d93818c8967faadc89dd101b17e92
```

The detached checkouts are intentional: they make the firmware inputs
reproducible and prevent a later upstream update from silently changing the
binary.

### Building unpushed local core changes

The remote-branch method above is portable and recommended for test releases.
To compile an unpushed core working tree on macOS or Linux, replace the driver's
`grbl` directory with a symlink after preserving its original checkout:

```bash
mv grbl grbl-pinned-core
ln -s /absolute/path/to/grblHAL-haas grbl
```

Use an absolute path. Do not delete `grbl-pinned-core`; it is the recoverable
copy of the driver's original submodule checkout. Native Windows users should
push the development branch and use the remote-branch method instead.

## Apply the driver compatibility/build patch

From the `STM32H7xx` root, apply the patch carried by this core branch:

```bash
git apply --check grbl/docs/patches/stm32h7xx-octopus-max-haas.patch
git apply grbl/docs/patches/stm32h7xx-octopus-max-haas.patch
```

The patch does two things:

1. Updates `disk_timerproc()` to the current core task callback signature.
2. Pins the PlatformIO STM32 platform and ARM GCC 14.2.1 package, including the
   Apple Silicon build.

It is intended for the driver revision pinned above. If `git apply --check`
fails, stop rather than forcing it: either the patch was already applied or the
driver revision differs from the documented input.

## Build firmware

Activate the PlatformIO environment if this is a new shell:

```bash
source "$HOME/.venvs/grblhal-pio/bin/activate"
cd "$HOME/src/grblhal-haas-fw/STM32H7xx"
```

Both variants use the driver's factory-bootloader target
`btt_octopus_max_h723_tmc2209_bl128`. Scoped PlatformIO environment variables
enable Haas mode and, for EZ5160, replace the TMC2209 compile definition. This
avoids maintaining duplicate board environments. The full blocks below clean
the shared build directory first, so run them one at a time.

> **Never run `pio run -t upload` for this board configuration.** The generic
> PlatformIO board does not carry the factory bootloader upload offset, so a
> direct upload can target `0x08000000` and overwrite the bootloader. Build an
> ELF, extract a raw binary, and use only the SD-card process documented below.

### EZ2209 / TMC2209 UART

```bash
TARGET=btt_octopus_max_h723_tmc2209_bl128
OUT=out/ez2209
mkdir -p "$OUT"

pio run -e "$TARGET" -t clean
PLATFORMIO_BUILD_FLAGS='-DHAAS_MILL_GCODE_ENABLE=1' \
  pio run -e "$TARGET"

pio pkg exec -p toolchain-gccarmnoneeabi -- \
  arm-none-eabi-objcopy -O binary \
  ".pio/build/${TARGET}/firmware.elf" "${OUT}/firmware.bin"
cp ".pio/build/${TARGET}/firmware.elf" "$OUT/firmware.elf"
```

### EZ5160 / TMC5160 SPI

```bash
TARGET=btt_octopus_max_h723_tmc2209_bl128
OUT=out/ez5160
mkdir -p "$OUT"

pio run -e "$TARGET" -t clean
PLATFORMIO_BUILD_UNFLAGS='-DTRINAMIC_ENABLE=2209' \
PLATFORMIO_BUILD_FLAGS='-DHAAS_MILL_GCODE_ENABLE=1 -DTRINAMIC_ENABLE=5160' \
  pio run -e "$TARGET"

pio pkg exec -p toolchain-gccarmnoneeabi -- \
  arm-none-eabi-objcopy -O binary \
  ".pio/build/${TARGET}/firmware.elf" "${OUT}/firmware.bin"
cp ".pio/build/${TARGET}/firmware.elf" "$OUT/firmware.elf"
```

The EZ5160 command deliberately overrides the driver type while retaining the
bootloader-safe linker from the TMC2209 environment. The driver's stock
`btt_octopus_max_h723_tmc5160` environment links at `0x08000000`; never use that
target for this SD-card update procedure.

## Produce the SD-card image

PlatformIO adds a 16-byte DFU suffix to its own
`.pio/build/.../firmware.bin` because the driver declares
`upload_protocol = dfu`. The build blocks above intentionally regenerate a raw
application image from the ELF into `out/ez2209/firmware.bin` or
`out/ez5160/firmware.bin`. Use that `out` file for the microSD card; do not copy
PlatformIO's DFU-suffixed binary. Keep the matching ELF for debugging and symbol
lookup, but never put `firmware.elf` on the card.

## Verify before flashing

The PlatformIO size summary compares against the MCU's full 512 KiB flash, not
the 384 KiB application partition left by the bootloader. Perform the explicit
partition and vector checks below:

```bash
# Select the variant just built.
OUT=out/ez2209
# OUT=out/ez5160
RAW="$OUT/firmware.bin"
ELF="$OUT/firmware.elf"

bytes=$(wc -c < "$RAW")
printf 'Raw firmware size: %s bytes\n' "$bytes"
test "$bytes" -le 393216

pio pkg exec -p toolchain-gccarmnoneeabi -- \
  arm-none-eabi-objdump -h "$ELF"

od -An -tx4 -N8 "$RAW"
sha256sum "$RAW"
```

Run this portable check as well. It verifies the exact raw-image limit, stack
pointer, reset vector, and absence of PlatformIO's DFU suffix:

```bash
python - "$RAW" <<'PY'
from pathlib import Path
import struct
import sys

path = Path(sys.argv[1])
image = path.read_bytes()
assert len(image) >= 8, "image is too short"
stack, reset = struct.unpack_from("<II", image)
end = 0x08020000 + len(image)
assert len(image) <= 0x60000, "image exceeds the 384 KiB application region"
assert stack == 0x24050000, f"unexpected stack pointer: 0x{stack:08X}"
assert reset & 1, "reset vector is not a Thumb address"
assert 0x08020001 <= reset < 0x08080000, "reset vector is outside the application region"
assert image[-8:-5] != b"UFD", "DFU suffix present: use the ELF-derived raw image"
print(
    f"{path}: {len(image)} bytes, SP=0x{stack:08X}, "
    f"reset=0x{reset:08X}, end=0x{end:08X}"
)
PY

pio pkg exec -p toolchain-gccarmnoneeabi -- \
  arm-none-eabi-nm "$ELF" | \
  grep -E 'cc_adapter_reset|haas_file_restore_snapshot'
```

Confirm all of the following:

- `.isr_vector` has VMA/LMA `08020000`.
- The raw image is no larger than 393,216 bytes.
- The first vector word points into STM32 RAM (the verified build starts with
  `24050000`).
- The second vector word is an odd Thumb address inside the application region
  (`0802xxxx` through `0807xxxx`). Its exact value can change between builds.
- The command exits successfully and `sha256sum` is recorded with the test
  notes. On macOS use `shasum -a 256 "$RAW"`.

Reference sizes from the 2026-08-18 build were 346,060 bytes for EZ2209 and
345,700 bytes for EZ5160. Size changes are expected as code changes, but the
partition limit and vector origin must not change.

## Run host regression tests

From the STM32H7xx root:

```bash
cmake -S grbl/tests/haas -B .build/haas-host -DCMAKE_BUILD_TYPE=Release
cmake --build .build/haas-host -j
ctest --test-dir .build/haas-host --output-on-failure
```

Both `haas_m97_integration` and `haas_cutter_comp_engine` must pass. These tests
validate the parser, program flow, tool registers, cutter-compensation geometry,
NVS behavior, and fail-closed cases. They do not replace target compilation or
physical-machine testing.

For a clean target rebuild, repeat the complete EZ2209 or EZ5160 block above;
each begins with PlatformIO's non-destructive clean target and preserves the
source checkout.

## Flash with the factory SD bootloader

BigTreeTech's official
[Octopus Max EZ update procedure](https://github.com/bigtreetech/docs/blob/master/docs/Octopus%20MAX%20EZ.md#firmware-update)
uses a FAT32 microSD card:

1. De-energize spindle, coolant, heaters, and motor power. Keep only the
   controller power needed for the update.
2. Format the microSD card as FAT32.
3. Archive old `firmware.bin`/`FIRMWARE.CUR` files somewhere off the card, then
   make sure neither filename remains in the card root.
4. Copy the verified raw image to the card root with the exact lowercase name
   `firmware.bin`.
5. Power the controller off, insert the card, and power it on.
6. Wait for the status LED to stop flashing.
7. Power off and inspect the card. Success is indicated by the bootloader
   renaming the file to `FIRMWARE.CUR`.

If the file is not renamed, treat the update as failed. Do not energize machine
outputs. Recheck FAT32 formatting, the exact filename, the application origin,
and whether the factory bootloader is still present.

Keep a known-good prior raw image. Because this firmware preserves the factory
bootloader, that image can be copied back as `firmware.bin` for rollback.
Keep an SWD/ST-LINK recovery path available before experimenting with direct
flash tools. If the factory bootloader is overwritten, the SD-card recovery
procedure above is no longer available.

## First boot and machine validation

Compilation proves only that the source and target configuration are
consistent. Before enabling machine power:

1. Connect over USB CDC and capture the startup/build information.
2. Back up and review all grblHAL settings; a settings-layout change may require
   re-entering or resetting settings.
3. Confirm the expected 3-axis configuration and matching TMC2209/TMC5160
   driver mode.
4. Verify limit, reset, feed-hold, cycle-start, probe, safety-door, spindle,
   direction, coolant, and step/enable pins individually.
5. Verify homing direction and travel with motors decoupled or the machine in a
   safe state.
6. Read [`docs/haas-mill-compatibility.md`](docs/haas-mill-compatibility.md),
   reset settings or enable bit 0 of `$700` for seekable-file M97 pre-scan, and
   validate posted programs in check mode.
7. Perform the first motion test above the workpiece at restricted overrides.

The current board map assigns spindle PWM to FAN4/PA1, spindle direction to
FAN1/PA5, spindle enable to FAN0/PA6, flood coolant to HE0/PF6, and mist
coolant to HE1/PA0. These are powered fan/heater connectors, not automatically
safe logic-level VFD or relay interfaces. Leave loads disconnected during the
first boot and use correctly rated, isolated interface hardware. On EZ5160,
the Trinamic drivers and SD card share SPI4; target compilation does not prove
simultaneous electrical operation, so validate both functions on the actual
board before machine use.

The Octopus Max EZ PCB has ten driver sockets, but this grblHAL board map
supports at most six motors/axes. The documented binaries are default 3-axis
builds; additional axes require a separate audited target configuration.

## Troubleshooting

### `pio: command not found`

Reactivate the virtual environment used for this guide:

```bash
source "$HOME/.venvs/grblhal-pio/bin/activate"
pio --version
```

### `Bad CPU type in executable` on Apple Silicon

The ARM-native toolchain pin was not applied. Confirm `platformio.ini` contains
`toolchain-gccarmnoneeabi @ 1.140201.0`, then clean and rebuild the selected
environment.

### `vfs_mount` or `vfs_unmount` argument errors

The SD-card plugin is stale. Confirm:

```bash
git -C sdcard rev-parse HEAD
```

It must report `03f4f5d7be30fe9fef4c09b829420f141874e0a1` for this pinned build.

### `task_add_systick` incompatible callback error

The driver compatibility patch was not applied. Check that
`disk_timerproc(void *data)` is present in `Src/diskio.c`.

### Firmware links at `0x08000000`

Stop and do not flash it by SD card. The environment used the direct-flash
linker instead of `STM32H723ZETX_BL_NONVS_FLASH.ld`.

### Image exceeds 393,216 bytes

Do not flash it. Disable optional features or reduce the build before trying
again. PlatformIO's percentage against the full MCU flash does not override the
bootloader partition boundary.

### Build is unexpectedly different

Record and compare all inputs:

```bash
git rev-parse HEAD
git -C grbl rev-parse HEAD
git -C sdcard rev-parse HEAD
git -C plugins rev-parse HEAD
git -C motors rev-parse HEAD
git -C trinamic rev-parse HEAD
git -C eeprom rev-parse HEAD
pio --version
pio pkg list
```

Do not use `git submodule update --remote` in a release build: it discards the
pinned dependency set and creates an unreviewed firmware input.
