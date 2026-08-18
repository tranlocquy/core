/*
  Host integration tests for the opt-in Haas M97 implementation.

  The minimal HAL below is based on grblHAL/Simulator's validator driver.
  Keeping it here lets the core test prescan and in-memory VFS seek behavior
  without patching a Simulator checkout or depending on machine hardware.
*/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "crc.h"
#include "errors.h"
#include "hal.h"
#include "nvs.h"
#include "nvs_buffer.h"
#include "planner.h"
#include "protocol.h"
#include "report.h"
#include "spindle_control.h"
#include "state_machine.h"
#include "vfs.h"

static unsigned assertions = 0;
static unsigned failures = 0;
static unsigned pallet_calls = 0;
static unsigned staged_seek_calls = 0;
static spindle_id_t test_spindle_id;
static bool prior_open_changes_units = false;
static bool prior_stream_rebinds_file = false;
static vfs_file_t *prior_stream_file = NULL;
static tool_data_t test_tools[3];
static tool_table_entry_t test_tool_entries[3];
static set_tool_data_ptr persistent_tool_set = NULL;
static unsigned tool_set_calls = 0;
static bool tool_set_should_fail = false;
static clear_tool_data_ptr persistent_tool_clear = NULL;
static unsigned tool_clear_calls = 0;
static unsigned travel_limit_checks = 0;
static float travel_limit_max_abs_y = 0.0f;

#define TEST_PHYSICAL_NVS_SIZE 8192
static uint8_t physical_nvs_store[TEST_PHYSICAL_NVS_SIZE];
static uint32_t expected_tool_sync_address = UINT32_MAX;
static bool expected_tool_sync_seen = false;

static bool physical_memcpy_to_nvs (uint32_t destination, uint8_t *source, uint32_t size, bool with_checksum)
{
    uint32_t stored_size = size + (with_checksum ? NVS_CRC_BYTES : 0);

    if(destination + stored_size > sizeof(physical_nvs_store))
        return false;

    memcpy(&physical_nvs_store[destination], source, size);

    if(with_checksum) {
        uint16_t checksum = calc_checksum(source, size);
        physical_nvs_store[destination + size] = checksum & 0xFF;
#if NVS_CRC_BYTES > 1
        physical_nvs_store[destination + size + 1] = checksum >> 8;
#endif
    }

    if(destination == expected_tool_sync_address)
        expected_tool_sync_seen = true;

    return true;
}

static bool physical_memcpy_from_nvs (uint8_t *destination, uint32_t source, uint32_t size, bool with_checksum)
{
    uint32_t stored_size = size + (with_checksum ? NVS_CRC_BYTES : 0);

    if(source + stored_size > sizeof(physical_nvs_store))
        return false;

    memcpy(destination, &physical_nvs_store[source], size);

    if(!with_checksum)
        return true;

    uint16_t checksum = calc_checksum(destination, size);

#if NVS_CRC_BYTES == 1
    return physical_nvs_store[source + size] == (uint8_t)checksum;
#else
    return (physical_nvs_store[source + size] |
            (physical_nvs_store[source + size + 1] << 8)) == checksum;
#endif
}

typedef struct {
    vfs_file_t file;
    size_t position;
    const char *contents;
} test_vfs_file_t;

static size_t test_file_read (void *buffer, size_t size, size_t count, vfs_file_t *file)
{
    test_vfs_file_t *test_file = (test_vfs_file_t *)file;
    size_t bytes = size * count;
    size_t remaining = file->size > test_file->position ? file->size - test_file->position : 0;

    if(bytes > remaining)
        bytes = remaining;

    if(bytes && test_file->contents)
        memcpy(buffer, test_file->contents + test_file->position, bytes);

    test_file->position += bytes;

    return size ? bytes / size : 0;
}

static size_t test_file_tell (vfs_file_t *file)
{
    return ((test_vfs_file_t *)file)->position;
}

static int test_file_seek (vfs_file_t *file, size_t offset)
{
    ((test_vfs_file_t *)file)->position = offset;

    return 0;
}

static int test_file_seek_returns_position (vfs_file_t *file, size_t offset)
{
    ((test_vfs_file_t *)file)->position = offset;

    return (int)offset;
}

static size_t fake_tell (vfs_file_t *file)
{
    (void)file;

    return 50;
}

static int fake_seek_failure (vfs_file_t *file, size_t offset)
{
    (void)file;
    (void)offset;

    return -1;
}

static int fake_return_seek_failure (vfs_file_t *file, size_t offset)
{
    (void)file;
    (void)offset;

    return staged_seek_calls++ == 0 ? 0 : -1;
}

static const vfs_t nonseekable_fs = {0};
static const vfs_t failing_seek_fs = {
    .ftell = fake_tell,
    .fseek = fake_seek_failure
};
static const vfs_t failing_return_fs = {
    .ftell = fake_tell,
    .fseek = fake_return_seek_failure
};
static const vfs_t test_file_fs = {
    .fread = test_file_read,
    .ftell = test_file_tell,
    .fseek = test_file_seek
};
static const vfs_t position_returning_file_fs = {
    .fread = test_file_read,
    .ftell = test_file_tell,
    .fseek = test_file_seek_returns_position
};

static tool_table_entry_t *test_get_tool (tool_id_t tool_id)
{
    static tool_table_entry_t missing = {0};

    return tool_id < sizeof(test_tool_entries) / sizeof(test_tool_entries[0])
        ? &test_tool_entries[tool_id]
        : &missing;
}

static bool check_travel_limits_spy (float *target, axes_signals_t axes, bool is_cartesian, work_envelope_t *envelope)
{
    (void)axes;
    (void)is_cartesian;
    (void)envelope;

    travel_limit_checks++;
    if(fabsf(target[Y_AXIS]) > travel_limit_max_abs_y)
        travel_limit_max_abs_y = fabsf(target[Y_AXIS]);

    return true;
}

static bool check_travel_limits_allow (float *target, axes_signals_t axes, bool is_cartesian, work_envelope_t *envelope)
{
    (void)target;
    (void)axes;
    (void)is_cartesian;
    (void)envelope;

    return true;
}

static bool test_set_tool (tool_data_t *tool_data)
{
    tool_set_calls++;

    return !tool_set_should_fail && persistent_tool_set && persistent_tool_set(tool_data);
}

static bool test_clear_tools (void)
{
    tool_clear_calls++;

    return persistent_tool_clear && persistent_tool_clear();
}

static void discard_output (const char *text)
{
    (void)text;
}

static bool stream_disconnected (void)
{
    return false;
}

static bool suspend_read (bool await)
{
    (void)await;

    return true;
}

static message_code_t discard_feedback (message_code_t message)
{
    return message;
}

static status_code_t discard_status (status_code_t status)
{
    return status;
}

static status_code_t prior_file_open (const char *filename, vfs_file_t *file, bool stream)
{
    (void)filename;
    (void)file;
    (void)stream;

    if(prior_open_changes_units)
        gc_state.modal.units_imperial = true;

    return Status_Unhandled;
}

static void prior_stream_changed (stream_type_t type)
{
    (void)type;

    if(prior_stream_rebinds_file) {
        hal.stream.type = StreamType_File;
        hal.stream.file = prior_stream_file;
    }
}

static void driver_delay_ms (uint32_t ms, void (*callback)(void))
{
    (void)ms;

    if(callback)
        callback();
}

static void stepper_enable (axes_signals_t enable, bool hold)
{
    (void)enable;
    (void)hold;
}

static void stepper_wake_up (void)
{
}

static void stepper_go_idle (bool clear_signals)
{
    (void)clear_signals;
}

static void stepper_cycles_per_tick (uint32_t cycles_per_tick)
{
    (void)cycles_per_tick;
}

static void stepper_pulse_start (stepper_t *stepper)
{
    (void)stepper;
}

static void limits_enable (bool on, axes_signals_t homing_cycle)
{
    (void)on;
    (void)homing_cycle;
}

static limit_signals_t limits_get_state (void)
{
    return (limit_signals_t){0};
}

static control_signals_t control_get_state (void)
{
    return (control_signals_t){0};
}

static void probe_configure (bool is_probe_away, bool probing)
{
    (void)is_probe_away;
    (void)probing;
}

static probe_state_t probe_get_state (void)
{
    return (probe_state_t){ .connected = Off, .triggered = Off };
}

static void driver_coolant_set_state (coolant_state_t mode)
{
    (void)mode;
}

static coolant_state_t coolant_get_state (void)
{
    return (coolant_state_t){0};
}

static atc_status_t atc_get_state (void)
{
    return ATC_None;
}

static void pallet_shuttle (void)
{
    pallet_calls++;
}

static void bits_set_atomic (volatile uint_fast16_t *value, uint_fast16_t bits)
{
    *value |= bits;
}

static uint_fast16_t bits_clear_atomic (volatile uint_fast16_t *value, uint_fast16_t bits)
{
    uint_fast16_t previous = *value;

    *value &= ~bits;

    return previous;
}

static uint_fast16_t value_set_atomic (volatile uint_fast16_t *value, uint_fast16_t new_value)
{
    uint_fast16_t previous = *value;

    *value = new_value;

    return previous;
}

static void driver_settings_changed (settings_t *new_settings, settings_changed_flags_t changed)
{
    (void)new_settings;
    (void)changed;
    spindle_select(test_spindle_id);
}

static bool driver_setup (settings_t *new_settings)
{
    (void)new_settings;

    return true;
}

bool driver_init (void)
{
    hal.info = "Haas M97 host test";
    hal.driver_version = "260818";
    hal.driver_setup = driver_setup;
    hal.rx_buffer_size = 1024;
    hal.f_step_timer = F_CPU;
    hal.delay_ms = driver_delay_ms;
    hal.settings_changed = driver_settings_changed;

    hal.stepper.wake_up = stepper_wake_up;
    hal.stepper.go_idle = stepper_go_idle;
    hal.stepper.enable = stepper_enable;
    hal.stepper.cycles_per_tick = stepper_cycles_per_tick;
    hal.stepper.pulse_start = stepper_pulse_start;

    hal.limits.enable = limits_enable;
    hal.limits.get_state = limits_get_state;
    hal.control.get_state = control_get_state;

    hal.coolant.set_state = driver_coolant_set_state;
    hal.coolant.get_state = coolant_get_state;
    hal.pallet_shuttle = pallet_shuttle;
    hal.tool.atc_get_state = atc_get_state;

    hal.probe.get_state = probe_get_state;
    hal.probe.configure = probe_configure;
    hal.stream.suspend_read = suspend_read;

    hal.nvs.type = NVS_None;

    hal.set_bits_atomic = bits_set_atomic;
    hal.clear_bits_atomic = bits_clear_atomic;
    hal.set_value_atomic = value_set_atomic;

    hal.signals_cap.safety_door_ajar = On;
    hal.driver_cap.amass_level = 3;
    hal.coolant_cap.flood = On;
    hal.coolant_cap.mist = On;
    hal.driver_cap.control_pull_up = On;
    hal.driver_cap.limits_pull_up = On;
    hal.driver_cap.probe_pull_up = On;

    test_spindle_id = spindle_add_null();

    return hal.version == HAL_VERSION;
}

static status_code_t execute (const char *line)
{
    char block[160];

    if(strlen(line) >= sizeof(block))
        return Status_LineLengthExceeded;

    strcpy(block, line);

    return gc_execute_block(block);
}

static void expect_status (const char *name, const char *line, status_code_t expected)
{
    status_code_t actual = execute(line);

    assertions++;

    if(actual == expected)
        printf("PASS %-38s status=%u\n", name, (unsigned)actual);
    else {
        fprintf(stderr, "FAIL %-38s line=%s status=%u expected=%u\n",
                name, line, (unsigned)actual, (unsigned)expected);
        failures++;
    }
}

static void expect_position (const char *name, vfs_file_t *file, size_t expected)
{
    size_t actual = vfs_tell(file);

    assertions++;

    if(actual == expected)
        printf("PASS %-38s position=%zu\n", name, actual);
    else {
        fprintf(stderr, "FAIL %-38s position=%zu expected=%zu\n", name, actual, expected);
        failures++;
    }
}

static void expect_float (const char *name, float actual, float expected)
{
    assertions++;

    if(fabsf(actual - expected) < 0.0001f)
        printf("PASS %-38s value=%.6f\n", name, (double)actual);
    else {
        fprintf(stderr, "FAIL %-38s value=%.6f expected=%.6f\n",
                name, (double)actual, (double)expected);
        failures++;
    }
}

static void expect_unsigned (const char *name, unsigned actual, unsigned expected)
{
    assertions++;

    if(actual == expected)
        printf("PASS %-38s value=%u\n", name, actual);
    else {
        fprintf(stderr, "FAIL %-38s value=%u expected=%u\n", name, actual, expected);
        failures++;
    }
}

static void expect_string (const char *name, const char *actual, const char *expected)
{
    assertions++;

    if(strcmp(actual, expected) == 0)
        printf("PASS %-38s value=%s\n", name, actual);
    else {
        fprintf(stderr, "FAIL %-38s value=%s expected=%s\n", name, actual, expected);
        failures++;
    }
}

static bool seek_to (vfs_file_t *file, size_t position)
{
    int result = vfs_seek(file, position);

    if(result >= 0 && vfs_tell(file) == position)
        return true;

    fprintf(stderr, "Unable to seek test file to %zu\n", position);
    failures++;

    return false;
}

static void parser_reset (vfs_file_t *file)
{
    grbl.on_macro_execute = NULL;
    grbl.on_macro_return = NULL;
    grbl.on_program_completed = NULL;
    hal.stream.file = file;
    hal.stream.state.m98_macro_prescan = false;
    sys.cold_start = true;
    state_set(STATE_IDLE);
    gc_init(false);
    if(file)
        grbl.on_file_open("test.nc", file, true);
}

static void register_local_target (vfs_file_t *file, const char *call, size_t position, const char *target)
{
    state_set(STATE_CHECK_MODE);
    expect_status("register local M97 call", call, Status_OK);

    hal.stream.state.m98_macro_prescan = true;
    if(seek_to(file, position))
        expect_status("resolve standalone N target", target, Status_OK);
    hal.stream.state.m98_macro_prescan = false;
}

static status_code_t fake_macro_execute (macro_id_t macro, line_number_t line_number, parameter_words_t args, uint32_t repeats)
{
    (void)macro;
    (void)line_number;
    (void)args;
    (void)repeats;

    return Status_Handled;
}

static void fake_macro_return (void)
{
}

static void fake_program_completed (program_flow_t program_flow, bool check_mode)
{
    (void)program_flow;
    (void)check_mode;
}

static void fake_start_prescan (program_flow_t program_flow, bool check_mode)
{
    if(check_mode && (program_flow == ProgramFlow_CompletedM2 || program_flow == ProgramFlow_CompletedM30))
        hal.stream.state.m98_macro_prescan = true;
}

static void test_prescan_seek_and_repeat (vfs_file_t *file)
{
    parser_reset(file);
    register_local_target(file, "N10 M97 P100 L3", 400, "N100");

    state_set(STATE_IDLE);
    if(!seek_to(file, 80))
        return;

    expect_status("seek to local target", "N10 M97 P100 L3", Status_OK);
    expect_position("first M97 target", file, 400);

    expect_status("first M99 repeat", "M99", Status_OK);
    expect_position("first repeat target", file, 400);

    expect_status("second M99 repeat", "M99", Status_OK);
    expect_position("second repeat target", file, 400);

    expect_status("final M99 return", "M99", Status_OK);
    expect_position("return to caller", file, 80);
}

static void test_backward_target (vfs_file_t *file)
{
    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    hal.stream.state.m98_macro_prescan = true;
    seek_to(file, 350);
    expect_status("index label before M97 call", "N90", Status_OK);
    hal.stream.state.m98_macro_prescan = false;
    expect_status("register backward M97 call", "M97 P90", Status_OK);

    state_set(STATE_IDLE);
    seek_to(file, 60);
    expect_status("seek to backward local target", "M97 P90", Status_OK);
    expect_position("backward M97 target", file, 350);
    expect_status("return from backward target", "M99", Status_OK);
    expect_position("backward M97 caller", file, 60);
}

static void test_target_only_enforcement (vfs_file_t *file)
{
    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    expect_status("register trailing-code target", "M97 P200", Status_OK);
    hal.stream.state.m98_macro_prescan = true;
    seek_to(file, 450);
    expect_status("reject code after N target", "N200 G0 X0", Status_GcodeUnsupportedCommand);

    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    expect_status("register leading-code target", "M97 P201", Status_OK);
    hal.stream.state.m98_macro_prescan = true;
    seek_to(file, 500);
    expect_status("reject code before N target", "G0 X0 N201", Status_GcodeUnsupportedCommand);

    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    hal.stream.state.m98_macro_prescan = true;
    expect_status("reject negative N target", "N-1", Status_NegativeValue);
    expect_status("reject overflowing N target", "N3000000000", Status_GcodeInvalidLineNumber);
}

static void test_duplicate_target (vfs_file_t *file)
{
    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    expect_status("register duplicate target", "M97 P300", Status_OK);
    hal.stream.state.m98_macro_prescan = true;
    seek_to(file, 600);
    expect_status("resolve first N target", "N300", Status_OK);
    seek_to(file, 700);
    expect_status("reject duplicate N target", "N300", Status_GcodeValueOutOfRange);
}

static void test_orphan_return (vfs_file_t *file)
{
    parser_reset(file);
    state_set(STATE_IDLE);
    expect_status("reject orphan M99", "M99", Status_GcodeUnsupportedCommand);
}

static void test_cross_nesting (vfs_file_t *file)
{
    parser_reset(file);
    grbl.on_macro_return = fake_macro_return;
    state_set(STATE_CHECK_MODE);
    expect_status("reject M97 inside M98", "M97 P400", Status_GcodeUnsupportedCommand);

    parser_reset(file);
    register_local_target(file, "M97 P401", 800, "N401");
    grbl.on_macro_execute = fake_macro_execute;
    state_set(STATE_IDLE);
    seek_to(file, 100);
    expect_status("enter M97 for cross-nesting", "M97 P401", Status_OK);
    expect_status("reject M98 inside M97", "M98 P1", Status_GcodeUnsupportedCommand);
}

static void test_seek_failures (void)
{
    vfs_file_t nonseekable = { .fs = &nonseekable_fs };
    vfs_file_t failing = { .fs = &failing_seek_fs };
    vfs_file_t failing_return = { .fs = &failing_return_fs };

    parser_reset(&nonseekable);
    state_set(STATE_CHECK_MODE);
    expect_status("reject non-seekable M97 file", "M97 P500", Status_GcodeUnsupportedCommand);

    parser_reset(&failing);
    state_set(STATE_CHECK_MODE);
    expect_status("register failing-seek M97", "M97 P500", Status_OK);
    hal.stream.state.m98_macro_prescan = true;
    expect_status("index failing-seek target", "N500", Status_OK);
    hal.stream.state.m98_macro_prescan = false;
    state_set(STATE_IDLE);
    expect_status("report failed M97 seek", "M97 P500", Status_FileReadError);
    expect_status("failed seek leaves no M97 frame", "M99", Status_GcodeUnsupportedCommand);

    parser_reset(&failing_return);
    state_set(STATE_CHECK_MODE);
    expect_status("register failing-return M97", "M97 P501", Status_OK);
    hal.stream.state.m98_macro_prescan = true;
    expect_status("index failing-return target", "N501", Status_OK);
    hal.stream.state.m98_macro_prescan = false;
    state_set(STATE_IDLE);
    staged_seek_calls = 0;
    expect_status("enter failing-return M97", "M97 P501", Status_OK);
    expect_status("report failed M97 return", "M99", Status_FileReadError);
    expect_status("failed return clears M97 frame", "M99", Status_GcodeUnsupportedCommand);
}

static void test_position_returning_vfs (void)
{
    test_vfs_file_t littlefs_style = {
        .file = { .fs = &position_returning_file_fs, .size = 4 },
        .contents = "N1\n\n"
    };
    vfs_file_t *file = &littlefs_style.file;

    parser_reset(file);
    register_local_target(file, "M97 P901", 3, "N901");
    state_set(STATE_IDLE);
    seek_to(file, 1);
    expect_status("LittleFS-style seek enters M97", "M97 P901", Status_OK);
    expect_position("LittleFS-style target position", file, 3);
    expect_status("LittleFS-style seek returns M99", "M99", Status_OK);
    expect_position("LittleFS-style caller position", file, 1);
}

static void test_prescan_transaction_and_lifecycle (vfs_file_t *file)
{
    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    expect_status("register M97 before late H write", "M97 P888", Status_OK);
    expect_status("reject main H write after M97", "G21 G90 G10 L10 P1 R1.", Status_GcodeUnsupportedCommand);

    parser_reset(file);
    grbl.on_program_completed = fake_start_prescan;
    state_set(STATE_CHECK_MODE);
    expect_status("simulate incremental check pass", "G91", Status_OK);
    expect_status("simulate inch check pass", "G20", Status_OK);
    expect_status("simulate check-pass position", "G0 X1.", Status_OK);
    expect_status("simulate check-pass tool", "T1", Status_OK);
    expect_status("start empty-tail prescan", "M30", Status_OK);
    hal.stream.state.m98_macro_prescan = false;
    state_set(STATE_IDLE);
    expect_status("start runtime after empty tail", "N1", Status_OK);
    expect_unsigned("file-open distance mode restored", gc_state.modal.distance_incremental, false);
    expect_unsigned("file-open units restored", gc_state.modal.units_imperial, false);
    expect_float("file-open position restored", gc_state.position[X_AXIS], 0.0f);
    expect_unsigned("file-open pending tool restored", gc_state.tool_pending, 0);
    expect_status("runtime modal change after restore", "G91", Status_OK);
    expect_status("second runtime block", "N2", Status_OK);
    expect_unsigned("snapshot restores only once", gc_state.modal.distance_incremental, true);

    parser_reset(file);
    grbl.on_program_completed = fake_start_prescan;
    state_set(STATE_CHECK_MODE);
    expect_status("simulate state before unterminated tail", "G20", Status_OK);
    expect_status("simulate position before unterminated tail", "G0 X1.", Status_OK);
    expect_status("start unterminated-tail prescan", "M30", Status_OK);
    hal.stream.state.m98_macro_prescan = false;
    state_set(STATE_IDLE);
    seek_to(file, 0);
    expect_status("reject synthetic-LF tail block", "G91 G0 X1.", Status_FileReadError);
    expect_unsigned("unterminated tail restores units", gc_state.modal.units_imperial, false);
    expect_float("unterminated tail restores position", gc_state.position[X_AXIS], 0.0f);

    test_vfs_file_t unterminated = {
        .file = { .fs = &test_file_fs, .size = 6 },
        .contents = "G0 X1."
    };
    parser_reset(&unterminated.file);
    state_set(STATE_IDLE);
    expect_status("reject one-line unterminated job", "G0 X1.", Status_FileReadError);

    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    expect_status("simulate no-terminator inch pass", "G20", Status_OK);
    expect_status("register no-terminator missing target", "M97 P779", Status_OK);
    state_set(STATE_IDLE);
    expect_status("reject no-terminator missing target", "", Status_GcodeValueOutOfRange);
    expect_unsigned("no-terminator restores units", gc_state.modal.units_imperial, false);

    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    expect_status("register callback-boundary target", "M97 P780", Status_OK);
    hal.stream.state.m98_macro_prescan = true;
    expect_unsigned("prescan EOF reports missing target",
                    grbl.on_file_end(file, Status_OK), Status_GcodeValueOutOfRange);
    hal.stream.state.m98_macro_prescan = false;
    state_set(STATE_IDLE);
    seek_to(file, 20);
    expect_status("prescan EOF keeps validation state", "N1", Status_GcodeValueOutOfRange);

    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    expect_status("set inch mode before scan error", "G20", Status_OK);
    expect_status("set position before scan error", "G0 X1.", Status_OK);
    expect_status("reject command during initial scan", "G10 L2 P1 X0.", Status_GcodeUnsupportedCommand);
    expect_unsigned("scan error restores units", gc_state.modal.units_imperial, false);
    expect_float("scan error restores position", gc_state.position[X_AXIS], 0.0f);

    prior_open_changes_units = true;
    parser_reset(file);
    prior_open_changes_units = false;
    state_set(STATE_CHECK_MODE);
    expect_status("override prior-handler baseline", "G21", Status_OK);
    state_set(STATE_IDLE);
    seek_to(file, 20);
    expect_status("restore prior-handler baseline", "N1", Status_OK);
    expect_unsigned("prior file-open setup retained", gc_state.modal.units_imperial, true);

    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    gc_state.modal.spindle[0].state.on = On;
    gc_state.modal.spindle[0].rpm = 100.0f;
    gc_state.modal.spindle[0].hal->param->rpm = 200.0f;
    expect_status("simulate S change in check pass", "S1000", Status_OK);
    expect_float("check S preserves live spindle RPM", gc_state.modal.spindle[0].hal->param->rpm, 200.0f);
    sys.override.feed_rate = 50;
    gc_state.modal.spindle[0].hal->param->override_pct = 50;
    state_set(STATE_IDLE);
    seek_to(file, 20);
    expect_status("transition preserves realtime overrides", "N1", Status_OK);
    expect_unsigned("feed override remains realtime", sys.override.feed_rate, 50);
    expect_unsigned("spindle override remains realtime", gc_state.modal.spindle[0].hal->param->override_pct, 50);

    parser_reset(file);
    grbl.on_program_completed = fake_start_prescan;
    state_set(STATE_CHECK_MODE);
    expect_status("register zero-tail missing target", "M97 P778", Status_OK);
    expect_status("start zero-tail missing prescan", "M30", Status_OK);
    hal.stream.state.m98_macro_prescan = false;
    state_set(STATE_IDLE);
    expect_status("reject zero-tail missing target", "N1", Status_GcodeValueOutOfRange);

    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    expect_status("set absolute before prescan", "G90", Status_OK);
    expect_float("scaling starts cancelled", gc_get_scaling()[X_AXIS], 1.0f);

    hal.stream.state.m98_macro_prescan = true;
    expect_status("validate incremental sub body", "G91", Status_OK);
    expect_status("validate scaled sub body", "G51 P2", Status_OK);
    expect_status("validate sub body motion", "G0 X1.", Status_OK);
    expect_unsigned("prescan does not leak distance mode", gc_state.modal.distance_incremental, false);
    expect_float("prescan does not leak scaling", gc_get_scaling()[X_AXIS], 1.0f);

    hal.stream.state.m98_macro_prescan = false;
    state_set(STATE_IDLE);
    expect_status("first runtime block after prescan", "G90", Status_OK);
    expect_unsigned("runtime remains absolute", gc_state.modal.distance_incremental, false);

    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    expect_status("register missing local target", "M97 P777", Status_OK);
    hal.stream.state.m98_macro_prescan = true;
    expect_status("finish scan without target", "G90", Status_OK);
    hal.stream.state.m98_macro_prescan = false;
    state_set(STATE_IDLE);
    expect_status("reject missing target before runtime", "G0 X1.", Status_GcodeValueOutOfRange);

    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    seek_to(file, 325);
    expect_status("index pre-call backward label", "N88", Status_OK);
    expect_status("register call after backward label", "M97 P88", Status_OK);
    state_set(STATE_IDLE);
    seek_to(file, 125);
    expect_status("enter local call before file close", "M97 P88", Status_OK);
    grbl.on_program_completed = fake_program_completed;
    hal.stream.file = NULL;
    expect_status("reject return after file close", "M99", Status_GcodeUnsupportedCommand);
    grbl.on_program_completed = NULL;
    hal.stream.file = file;
    expect_status("reject return after handle reuse", "M99", Status_GcodeUnsupportedCommand);

    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    seek_to(file, 330);
    expect_status("index label before new job", "N89", Status_OK);
    expect_status("register call before new job", "M97 P89", Status_OK);
    state_set(STATE_IDLE);
    seek_to(file, 130);
    expect_status("enter local call before new job", "M97 P89", Status_OK);
    expect_unsigned("new file-open hook delegates", grbl.on_file_open("next.nc", file, true), Status_Unhandled);
    expect_status("new job clears old return", "M99", Status_GcodeUnsupportedCommand);

    parser_reset(file);
    state_set(STATE_CHECK_MODE);
    expect_status("simulate units before file-end teardown", "G20", Status_OK);
    expect_status("simulate WCS before file-end teardown", "G55", Status_OK);
    expect_unsigned("file-end hook delegates", grbl.on_file_end(file, Status_OK), Status_OK);
    expect_unsigned("file end restores units baseline", gc_state.modal.units_imperial, false);
    expect_unsigned("file end restores WCS baseline", gc_state.modal.g5x_offset.id, CoordinateSystem_G54);

    parser_reset(file);
    hal.stream.type = StreamType_File;
    state_set(STATE_CHECK_MODE);
    expect_status("simulate units before stream teardown", "G20", Status_OK);
    expect_status("simulate WCS before stream teardown", "G55", Status_OK);
    hal.stream.type = StreamType_Serial;
    hal.stream.file = NULL;
    grbl.on_stream_changed(StreamType_Serial);
    expect_unsigned("stream teardown restores units baseline", gc_state.modal.units_imperial, false);
    expect_unsigned("stream teardown restores WCS baseline", gc_state.modal.g5x_offset.id, CoordinateSystem_G54);

    parser_reset(file);
    register_local_target(file, "M97 P402", 840, "N402");
    state_set(STATE_IDLE);
    seek_to(file, 140);
    expect_status("enter local call before stream callback", "M97 P402", Status_OK);
    prior_stream_file = file;
    prior_stream_rebinds_file = true;
    hal.stream.type = StreamType_Serial;
    grbl.on_stream_changed(StreamType_Serial);
    prior_stream_rebinds_file = false;
    expect_status("prior stream handler retains namespace", "M99", Status_OK);
    expect_position("stream callback returns to caller", file, 140);
}

static void test_transactional_modes (vfs_file_t *file)
{
    (void)file;
    parser_reset(NULL);
    state_set(STATE_CHECK_MODE);

    expect_status("reject overflowing O header", "O3000000000", Status_GcodeValueOutOfRange);
    expect_status("select canonical Haas extended WCS", "G110", Status_OK);
    expect_string("extended WCS report round trips",
                  gc_coord_system_to_str(gc_state.modal.g5x_offset.id), "G110");
    expect_status("reparse extended WCS report", gc_coord_system_to_str(gc_state.modal.g5x_offset.id), Status_OK);

    expect_status("enable G51 scaling", "G51 P2", Status_OK);
    expect_float("G51 factor committed", gc_get_scaling()[X_AXIS], 2.0f);
    expect_status("reject scaled canned cycle", "G81 X1. Y1. Z-1. R0.1 F10.", Status_GcodeUnsupportedCommand);
    expect_float("canned reject retains G51", gc_get_scaling()[X_AXIS], 2.0f);
    expect_status("reject G51 in jog", "$J=G51P3", Status_GcodeUndefinedFeedRate);
    expect_float("jog reject retains G51", gc_get_scaling()[X_AXIS], 2.0f);
    expect_status("reject invalid G51 block", "G51 P3 D1.", Status_GcodeUnusedWords);
    expect_float("invalid G51 retains factor", gc_get_scaling()[X_AXIS], 2.0f);
    expect_status("reject invalid G50 block", "G50 D1.", Status_GcodeUnusedWords);
    expect_float("invalid G50 retains factor", gc_get_scaling()[X_AXIS], 2.0f);
    expect_status("cancel G51 scaling", "G50", Status_OK);
    expect_float("G50 factor committed", gc_get_scaling()[X_AXIS], 1.0f);

    expect_status("select G187 rough", "G187 P1", Status_OK);
    expect_float("G187 rough committed", gc_state.modal.acceleration_factor, 1.0f);
    expect_status("reject G187 in jog", "$J=G187P3", Status_GcodeUndefinedFeedRate);
    expect_float("jog reject retains G187", gc_state.modal.acceleration_factor, 1.0f);
    expect_status("reject invalid G187 block", "G187 P3 D1.", Status_GcodeUnusedWords);
    expect_float("invalid G187 retains profile", gc_state.modal.acceleration_factor, 1.0f);
    expect_status("select bounded G187 finish", "G187 P3 E0.005", Status_OK);
    expect_float("G187 finish committed", gc_state.modal.acceleration_factor, 0.2f);
    expect_float("G187 E committed", gc_state.modal.junction_deviation, 0.005f);
    expect_status("reject unsafe G187 E", "G187 E0.02", Status_GcodeValueOutOfRange);
    expect_float("invalid G187 E retains tolerance", gc_state.modal.junction_deviation, 0.005f);

    expect_status("enable scaling before M30", "G51 P2", Status_OK);
    expect_status("M30 resets scaling", "M30", Status_OK);
    expect_float("M30 leaves scaling cancelled", gc_get_scaling()[X_AXIS], 1.0f);
    expect_status("enable scaling before M2", "G51 P2", Status_OK);
    expect_status("M2 resets scaling", "M2", Status_OK);
    expect_float("M2 leaves scaling cancelled", gc_get_scaling()[X_AXIS], 1.0f);
}

static tool_data_t *tool_register (tool_id_t tool_id)
{
    tool_table_entry_t *entry = grbl.tool_table.get_tool(tool_id);

    return entry ? entry->data : NULL;
}

static void test_tool_register_programming (void)
{
    parser_reset(NULL);
    state_set(STATE_IDLE);

    expect_unsigned("configured tool-register count", grbl.tool_table.n_tools, N_TOOLS);

    persistent_tool_set = grbl.tool_table.set_tool;
    grbl.tool_table.set_tool = test_set_tool;
    tool_set_calls = 0;
    tool_set_should_fail = false;
    grbl.tool_table.clear();

    expect_status("program absolute metric H1", "G21 G90 G10 L10 P1 R123.456", Status_OK);
    expect_unsigned("absolute H1 invokes setter", tool_set_calls, 1);
    expect_float("absolute H1 stored", tool_register(1)->offset.values[Z_AXIS], 123.456f);

    tool_data_t preserved = *tool_register(1);
    preserved.offset.values[X_AXIS] = 2.0f;
    preserved.radius = 3.0f;
    persistent_tool_set(&preserved);
    expect_status("H write preserves other fields", "G21 G90 G10 L10 P1 R120.", Status_OK);
    expect_float("H write preserves X field", tool_register(1)->offset.values[X_AXIS], 2.0f);
    expect_float("H write preserves radius", tool_register(1)->radius, 3.0f);
    preserved = *tool_register(1);
    preserved.offset.values[X_AXIS] = 0.0f;
    persistent_tool_set(&preserved);

    expect_status("increment metric H1", "G21 G91 G10 L10 P1 R-0.500", Status_OK);
    expect_float("incremented H1 stored", tool_register(1)->offset.values[Z_AXIS], 119.5f);
    expect_status("program inch H1", "G20 G90 G10 L10 P1 R1.", Status_OK);
    expect_float("inch H1 converted to mm", tool_register(1)->offset.values[Z_AXIS], 25.4f);
    expect_status("clear H1 with absolute zero", "G21 G90 G10 L10 P1 R0.", Status_OK);
    expect_float("absolute zero clears H1", tool_register(1)->offset.values[Z_AXIS], 0.0f);

    expect_status("program metric D1 diameter", "G21 G90 G10 L12 P1 R2.", Status_OK);
    expect_float("D1 stores internal radius", tool_register(1)->radius, 1.0f);
    expect_status("increment D1 diameter", "G21 G91 G10 L12 P1 R2.", Status_OK);
    expect_float("D1 diameter increment is halved", tool_register(1)->radius, 2.0f);
    expect_status("program inch D1 diameter", "G20 G90 G10 L12 P1 R1.", Status_OK);
    expect_float("inch D1 converted to radius mm", tool_register(1)->radius, 12.7f);
    expect_status("program signed D1 diameter", "G21 G90 G10 L12 P1 R-2.", Status_OK);
    expect_float("negative D geometry is preserved", tool_register(1)->radius, -1.0f);
    expect_status("clear D1 geometry", "G21 G90 G10 L12 P1 R0.", Status_OK);
    expect_float("absolute zero clears D1", tool_register(1)->radius, 0.0f);

    tool_id_t highest_register = (tool_id_t)grbl.tool_table.n_tools;
    char command[80];
    snprintf(command, sizeof(command), "G21 G90 G10 L10 P%ld R%ld.",
             (long)highest_register, (long)highest_register);
    expect_status("program highest built-in H", command, Status_OK);
    expect_float("highest built-in H stored", tool_register(highest_register)->offset.values[Z_AXIS], (float)highest_register);
    expect_unsigned("highest H marks NVS slot dirty",
                    (settings_dirty.tool_data & bit(highest_register - 1)) != 0, true);
    expected_tool_sync_address = NVS_ADDR_TOOL_TABLE +
                                 (highest_register - 1) * (sizeof(tool_data_t) + NVS_CRC_BYTES);
    expect_unsigned("highest H address exceeds one byte", expected_tool_sync_address > UINT8_MAX, true);
    expected_tool_sync_seen = false;
    nvs_buffer_sync_physical();
    expect_unsigned("highest H sync uses full NVS address", expected_tool_sync_seen, true);
    tool_data_t physical_tool;
    memcpy(&physical_tool, &physical_nvs_store[expected_tool_sync_address], sizeof(physical_tool));
    expect_float("highest H reaches physical NVS", physical_tool.offset.values[Z_AXIS], (float)highest_register);
    tool_data_t *cached = tool_register(highest_register);
    cached->offset.values[Z_AXIS] = -1.0f;
    expect_float("highest H reloads buffered data", tool_register(highest_register)->offset.values[Z_AXIS], (float)highest_register);

    expect_status("seed H2 before check", "G21 G90 G10 L10 P2 R5.", Status_OK);
    unsigned writes_before_check = tool_set_calls;
    state_set(STATE_CHECK_MODE);
    expect_status("shadow absolute H2 in check", "G21 G90 G10 L10 P2 R10.", Status_OK);
    expect_status("shadow incremental H2 in check", "G21 G91 G10 L10 P2 R2.", Status_OK);
    expect_status("G43 reads shadow H2", "G90 G43 H2 G0 Z1.", Status_OK);
    expect_float("check target uses shadow H2", gc_state.position[Z_AXIS], 13.0f);
    expect_float("check TLO uses shadow H2", gc_state.modal.tool_length_offset[Z_AXIS], 12.0f);
    expect_unsigned("check mode never calls setter", tool_set_calls, writes_before_check);
    expect_float("check mode leaves persisted H2", tool_register(2)->offset.values[Z_AXIS], 5.0f);

    expect_status("shadow survives interactive check error", "D1.", Status_GcodeUnusedWords);
    expect_status("cancel shadow H before reapply", "G49", Status_OK);
    expect_status("G43 still reads shadow after error", "G90 G43 H2 G0 Z1.", Status_OK);
    expect_float("post-error check target uses shadow", gc_state.position[Z_AXIS], 13.0f);

    parser_reset(NULL);
    state_set(STATE_CHECK_MODE);
    hal.stream.state.m98_macro_prescan = true;
    expect_status("reject absolute H write in M97 tail", "G21 G90 G10 L10 P3 R7.", Status_GcodeUnsupportedCommand);
    expect_status("reject incremental H write in M97 tail", "G21 G91 G10 L10 P3 R2.", Status_GcodeUnsupportedCommand);
    hal.stream.state.m98_macro_prescan = false;
    expect_float("prescan never persists H3", tool_register(3)->offset.values[Z_AXIS], 0.0f);

    parser_reset(NULL);
    state_set(STATE_IDLE);
    expect_status("seed H4 for transaction test", "G21 G90 G10 L10 P4 R4.", Status_OK);
    expect_status("reject trailing word transactionally", "G21 G90 G10 L10 P4 R8. D1.", Status_GcodeUnsupportedCommand);
    expect_float("rejected block preserves H4", tool_register(4)->offset.values[Z_AXIS], 4.0f);

    tool_set_should_fail = true;
    expect_status("surface tool-table write failure", "G21 G90 G10 L10 P4 R9.", Status_ToolTableWriteFailed);
    expect_float("failed setter preserves H4", tool_register(4)->offset.values[Z_AXIS], 4.0f);
    tool_set_should_fail = false;
    expect_status("seed D4 transaction value", "G21 G90 G10 L12 P4 R4.", Status_OK);
    tool_set_should_fail = true;
    expect_status("surface D-table write failure", "G21 G90 G10 L12 P4 R8.", Status_ToolTableWriteFailed);
    expect_float("failed setter preserves D4", tool_register(4)->radius, 2.0f);
    tool_set_should_fail = false;

    nvs_io_t *physical_nvs = nvs_buffer_get_physical();
    nvs_type saved_nvs_type = physical_nvs->type;
    physical_nvs->type = NVS_None;
    expect_status("reject non-persistent built-in table", "G21 G90 G10 L10 P4 R9.", Status_ToolTableWriteFailed);
    expect_float("no-NVS failure preserves H4", tool_register(4)->offset.values[Z_AXIS], 4.0f);
    physical_nvs->type = saved_nvs_type;

    state_set(STATE_CHECK_MODE);
    expect_status("activate H before write guard", "G43 H2", Status_OK);
    expect_status("require G49 before H write", "G21 G90 G10 L10 P2 R6.", Status_GCodeToolError);
    parser_reset(NULL);
    state_set(STATE_CHECK_MODE);

    expect_status("reject bare G10", "G10", Status_GcodeValueWordMissing);
    expect_status("reject missing G10 P", "G10 L10 R1.", Status_GcodeValueWordMissing);
    expect_status("reject missing G10 R", "G10 L10 P1", Status_GcodeValueWordMissing);
    expect_status("reject fractional G10 P", "G10 L10 P1.5 R1.", Status_GcodeCommandValueNotInteger);
    expect_status("reject near-integer G10 P", "G10 L10 P1.0005 R1.", Status_GcodeCommandValueNotInteger);
    expect_status("reject near-integer G10 command", "G21 G90 G10.004 L10 P1 R1.", Status_GcodeCommandValueNotInteger);
    expect_status("reject near-integer G10 L selector", "G21 G90 G10 L10.004 P1 R1.", Status_GcodeCommandValueNotInteger);
    expect_status("reject negative G10 P", "G10 L10 P-1 R1.", Status_NegativeValue);
    expect_status("reject G10 P0", "G10 L10 P0 R1.", Status_GcodeIllegalToolTableEntry);
    snprintf(command, sizeof(command), "G21 G90 G10 L10 P%ld R1.", (long)highest_register + 1L);
    expect_status("reject missing H register", command, Status_GcodeIllegalToolTableEntry);
    expect_status("reject ambiguous G10 R", "G10 L10 P1 R1", Status_BadNumberFormat);
    expect_status("reject G10 axis form", "G10 L10 P1 R1. Z0.", Status_GcodeUnsupportedCommand);
    expect_status("reject Haas length wear", "G10 L11 P1 R1.", Status_GcodeUnsupportedCommand);
    expect_status("reject Haas diameter wear", "G10 L13 P1 R1.", Status_GcodeUnsupportedCommand);
    expect_status("reject Haas max-RPM register", "G10 L14 P1 R1.", Status_GcodeUnsupportedCommand);
    expect_status("reject incompatible WCS G10", "G10 L2 P1 X0.", Status_GcodeUnsupportedCommand);
    expect_status("require explicit units on G10", "G90 G10 L10 P1 R1.", Status_GcodeValueWordMissing);
    expect_status("require explicit distance on G10", "G21 G10 L10 P1 R1.", Status_GcodeValueWordMissing);
    expect_status("seed feed before modal conflict", "G94 F100.", Status_OK);
    expect_status("reject extra modal group atomically", "G93 G21 G90 G10 L10 P1 R1.", Status_GcodeUnsupportedCommand);
    expect_float("modal conflict preserves feed", gc_state.feed_rate, 100.0f);
    expect_status("reject feed on register write", "G21 G90 G10 L10 P1 R1. F200.", Status_GcodeUnsupportedCommand);
    expect_status("reject speed on register write", "G21 G90 G10 L10 P1 R1. S1000", Status_GcodeUnsupportedCommand);
    expect_status("reject tool select on register write", "G21 G90 G10 L10 P1 R1. T2", Status_GcodeUnsupportedCommand);

    persistent_tool_clear = grbl.tool_table.clear;
    grbl.tool_table.clear = test_clear_tools;
    tool_clear_calls = 0;
    expect_status("seed D1 before parameter reset", "G21 G90 G10 L12 P1 R2.", Status_OK);
    settings_restore((settings_restore_t){ .parameters = On });
    expect_unsigned("parameter reset dispatches active table clear", tool_clear_calls, 1);
    expect_float("parameter reset clears H1", tool_register(1)->offset.values[Z_AXIS], 0.0f);
    expect_float("parameter reset clears D1", tool_register(1)->radius, 0.0f);
    grbl.tool_table.clear = persistent_tool_clear;
    persistent_tool_clear = NULL;
    tool_clear_calls = 0;

    grbl.tool_table.set_tool = persistent_tool_set;
    persistent_tool_set = NULL;
    tool_set_calls = 0;
    tool_set_should_fail = false;
}

static void test_cutter_comp_semantics (void)
{
    parser_reset(NULL);
    state_set(STATE_IDLE);
    grbl.tool_table.clear();

    expect_status("seed D1 geometry", "G21 G90 G10 L12 P1 R2.", Status_OK);
    expect_float("seeded D1 effective radius", tool_register(1)->radius, 1.0f);

    state_set(STATE_CHECK_MODE);
    sys.flags.single_block = On;
    expect_status("reject cutter comp in single block", "G1 G41 D1 X10. Y0. F100.", Status_CutterCompConflict);
    sys.flags.single_block = Off;
    expect_status("require explicit D on G41", "G1 G41 X10. Y0. F100.", Status_GcodeValueWordMissing);
    expect_status("reject fractional D address", "G1 G41 D1.5 X10. Y0. F100.", Status_GcodeCommandValueNotInteger);
    expect_status("reject tiny fractional D address", "G1 G41 D1.00000001 X10. Y0. F100.", Status_GcodeCommandValueNotInteger);
    expect_status("reject missing D register", "G1 G41 D33 X10. Y0. F100.", Status_GcodeIllegalToolTableEntry);

    expect_status("select non-Haas comp plane", "G18", Status_OK);
    expect_status("reject G18 cutter compensation", "G1 G41 D1 X10. Z0. F100.", Status_GcodeIllegalPlane);
    expect_status("restore G17 for cutter comp", "G17", Status_OK);
    expect_status("select inverse-time before comp", "G93", Status_OK);
    expect_status("reject inverse-time cutter comp", "G1 G41 D1 X10. Y0. F100.", Status_CutterCompConflict);
    expect_status("restore G94 for cutter comp", "G94", Status_OK);
    expect_status("reject arc lead-in", "G2 G41 D1 X1. Y1. I0. J1. F100.", Status_CutterCompConflict);
    expect_status("reject short cutter-comp lead", "G1 G41 D1 X0.5 Y0. F100.", Status_CutterCompInvalid);
    expect_status("accept exact-radius lead", "G1 G41 D1 X1. Y0. F100.", Status_OK);
    expect_unsigned("G41 becomes active", gc_state.modal.cutter_comp.side, CComp_Left);
    expect_float("G41 loads D radius", gc_state.modal.cutter_comp.radius, 1.0f);
    expect_unsigned("reject file open during contour",
                    grbl.on_file_open("active-contour.nc", NULL, true), Status_CutterCompConflict);

    expect_status("reject active dwell", "G4 P1.", Status_CutterCompConflict);
    expect_status("reject active spindle speed", "S1000.", Status_CutterCompConflict);
    expect_status("reject active spindle command", "M5", Status_CutterCompConflict);
    expect_status("reject active accuracy change", "G187 P2", Status_CutterCompConflict);
    expect_status("reject active program end", "M30", Status_CutterCompConflict);
    expect_status("reject active plane change", "G18", Status_GcodeIllegalPlane);
    expect_status("reject active Z motion", "G1 Z-1. F100.", Status_CutterCompConflict);
    expect_status("reject active D-register write", "G21 G90 G10 L12 P1 R4.", Status_CutterCompConflict);
    expect_status("continue compensated contour", "G1 X2. Y0. F200.", Status_OK);
    expect_status("reject short G40 departure", "G1 G40 X2.5 Y0. F100.", Status_CutterCompInvalid);
    expect_unsigned("invalid G40 keeps comp active", gc_state.modal.cutter_comp.side, CComp_Left);
    expect_status("accept exact G40 departure", "G1 G40 X3. Y0. F100.", Status_OK);
    expect_unsigned("G40 cancels compensation", gc_state.modal.cutter_comp.side, CComp_Off);

    expect_status("reactivate for D00 test", "G1 G42 D1 X4. Y0. F100.", Status_OK);
    expect_status("D00 cancels with linear departure", "G1 G41 D0 X5. Y0. F100.", Status_OK);
    expect_unsigned("D00 leaves G40 state", gc_state.modal.cutter_comp.side, CComp_Off);
    expect_status("standalone G40 remains header-safe", "G40", Status_OK);

    parser_reset(NULL);
    state_set(STATE_IDLE);
    expect_status("seed D1 before adapter arc", "G21 G90 G10 L12 P1 R2.", Status_OK);
    state_set(STATE_CHECK_MODE);
    expect_status("activate compensation before arc", "G1 G41 D1 X10. Y0. F100.", Status_OK);
    expect_status("reject compensated full circle", "G3 I0. J10. F100.", Status_CutterCompConflict);
    expect_status("reject compensated multi-turn arc", "G3 X20. Y10. I0. J10. P2 F100.", Status_CutterCompConflict);
    expect_status("reject compensated helical arc", "G3 X20. Y10. Z-1. I0. J10. F100.", Status_CutterCompConflict);
    expect_status("validate compensated native arc", "G3 X20. Y10. I0. J10. F100.", Status_OK);
    expect_status("flush compensated arc contour", "G1 G40 X20. Y20. F100.", Status_OK);
    expect_unsigned("arc contour leaves G40 state", gc_state.modal.cutter_comp.side, CComp_Off);
    expect_unsigned("check contour queues no motion", plan_get_current_block() != NULL, false);

    parser_reset(NULL);
    state_set(STATE_CHECK_MODE);
    expect_status("activate compensation before reset", "G1 G41 D1 X1. Y0. F100.", Status_OK);
    expect_unsigned("pre-reset cutter comp is active", gc_state.modal.cutter_comp.side, CComp_Left);
    parser_reset(NULL);
    expect_unsigned("reset cancels cutter comp", gc_state.modal.cutter_comp.side, CComp_Off);

    state_set(STATE_CHECK_MODE);
    expect_status("open percent-delimited program", "%", Status_OK);
    expect_status("activate compensation before percent", "G1 G41 D1 X1. Y0. F100.", Status_OK);
    expect_status("reject closing percent while active", "%", Status_CutterCompConflict);
    parser_reset(NULL);

    state_set(STATE_CHECK_MODE);
    expect_status("activate compensation before EOF", "G1 G41 D1 X1. Y0. F100.", Status_OK);
    expect_unsigned("EOF reports incomplete contour", grbl.on_file_end(NULL, Status_OK), Status_CutterCompConflict);
    expect_unsigned("EOF resets cutter comp", gc_state.modal.cutter_comp.side, CComp_Off);

    parser_reset(NULL);
    state_set(STATE_CHECK_MODE);
    expect_status("activate compensation before U-turn", "G1 G41 D1 X10. Y0. F100.", Status_OK);
    expect_status("approach compensated U-turn", "G1 X20. Y0. F100.", Status_OK);
    expect_status("reject unresolved compensated U-turn", "G1 X10. Y0. F100.", Status_CutterCompInvalid);
    expect_unsigned("geometry error resets cutter comp", gc_state.modal.cutter_comp.side, CComp_Off);

    parser_reset(NULL);
    state_set(STATE_IDLE);
    expect_status("program negative D geometry", "G21 G90 G10 L12 P1 R-2.", Status_OK);
    state_set(STATE_CHECK_MODE);
    expect_status("activate signed D geometry", "G1 G41 D1 X1. Y0. F100.", Status_OK);
    expect_float("signed D radius reaches comp", gc_state.modal.cutter_comp.radius, -1.0f);
    expect_status("cancel signed D geometry", "G1 G40 X2. Y0. F100.", Status_OK);

    parser_reset(NULL);
    state_set(STATE_IDLE);
    expect_status("program zero D geometry", "G21 G90 G10 L12 P1 R0.", Status_OK);
    state_set(STATE_CHECK_MODE);
    expect_status("reject zero-valued D register", "G1 G41 D1 X1. Y0. F100.", Status_CutterCompInvalid);

    parser_reset(NULL);
    state_set(STATE_IDLE);
    expect_status("seed persisted D2", "G21 G90 G10 L12 P2 R4.", Status_OK);
    state_set(STATE_CHECK_MODE);
    expect_status("shadow increment D2", "G21 G91 G10 L12 P2 R2.", Status_OK);
    expect_status("restore absolute mode before shadow contour", "G90", Status_OK);
    expect_status("G41 reads shadow D2", "G1 G41 D2 X3. Y0. F100.", Status_OK);
    expect_float("check comp uses shadow D2", gc_state.modal.cutter_comp.radius, 3.0f);
    expect_float("check leaves persisted D2", tool_register(2)->radius, 2.0f);
    expect_status("cancel shadow D2 contour", "G1 G40 X6. Y0. F100.", Status_OK);

    parser_reset(NULL);
    state_set(STATE_CHECK_MODE);
    hal.stream.state.m98_macro_prescan = true;
    expect_status("reject cutter comp in M97 tail", "G1 G41 D2 X3. Y0. F100.", Status_CutterCompConflict);
    hal.stream.state.m98_macro_prescan = false;
}

static void expect_planner_target (const char *name, float x, float y, line_number_t line, float feed)
{
    plan_block_t *block = plan_get_current_block();

    assertions++;
    if(block && fabsf(block->target_mm[X_AXIS] - x) < 0.0001f &&
       fabsf(block->target_mm[Y_AXIS] - y) < 0.0001f &&
       block->line_number == line && fabsf(block->programmed_rate - feed) < 0.0001f)
        printf("PASS %-38s target=(%.3f,%.3f) N%u F%.3f\n", name,
               (double)block->target_mm[X_AXIS], (double)block->target_mm[Y_AXIS],
               (unsigned)block->line_number, (double)block->programmed_rate);
    else {
        fprintf(stderr, "FAIL %-38s target=(%.3f,%.3f) N%u F%.3f expected=(%.3f,%.3f) N%u F%.3f\n",
                name,
                block ? (double)block->target_mm[X_AXIS] : NAN,
                block ? (double)block->target_mm[Y_AXIS] : NAN,
                block ? (unsigned)block->line_number : 0,
                block ? (double)block->programmed_rate : NAN,
                (double)x, (double)y, (unsigned)line, (double)feed);
        failures++;
    }
}

static void test_cutter_comp_planner_integration (void)
{
    parser_reset(NULL);
    state_set(STATE_IDLE);
    grbl.tool_table.clear();
    expect_status("seed planner D1 geometry", "G21 G90 G10 L12 P1 R2.", Status_OK);

    memset(sys.position, 0, sizeof(sys.position));
    memset(gc_state.position, 0, sizeof(gc_state.position));
    plan_reset();
    plan_sync_position();

    expect_status("buffer G41 source move", "N10 G1 G41 D1 X10. Y0. F100.", Status_OK);
    expect_unsigned("G41 waits for next junction", plan_get_current_block() != NULL, false);
    expect_status("emit compensated G41 move", "N20 G1 X20. Y0. F200.", Status_OK);
    expect_planner_target("entry keeps source metadata", 10.0f, 1.0f, 10, 100.0f);
    expect_status("flush compensated G40 move", "N30 G1 G40 X30. Y0. F300.", Status_OK);

    expect_planner_target("G41 planner endpoint", 10.0f, 1.0f, 10, 100.0f);
    plan_discard_current_block();
    expect_planner_target("steady planner endpoint", 20.0f, 1.0f, 20, 200.0f);
    plan_discard_current_block();
    expect_planner_target("G40 planner endpoint", 30.0f, 0.0f, 30, 300.0f);
    plan_discard_current_block();
    expect_unsigned("G40 drains planner contour", plan_get_current_block() != NULL, false);

    plan_reset();
    plan_sync_position();

    memset(sys.position, 0, sizeof(sys.position));
    memset(gc_state.position, 0, sizeof(gc_state.position));
    parser_reset(NULL);
    state_set(STATE_IDLE);
    plan_reset();
    plan_sync_position();

    expect_status("buffer live U-turn lead-in", "G1 G41 D1 X10. Y0. F100.", Status_OK);
    expect_status("emit before live U-turn", "G1 X20. Y0. F100.", Status_OK);
    expect_status("reject live compensated U-turn", "G1 X10. Y0. F100.", Status_CutterCompInvalid);
    expect_float("U-turn error reconciles parser X", gc_state.position[X_AXIS], plan_get_position()[X_AXIS]);
    expect_float("U-turn error reconciles parser Y", gc_state.position[Y_AXIS], plan_get_position()[Y_AXIS]);
    expect_unsigned("live geometry error leaves G40", gc_state.modal.cutter_comp.side, CComp_Off);

    plan_reset();
    plan_sync_position();
}

static void test_cutter_comp_check_validation (void)
{
    parser_reset(NULL);
    state_set(STATE_IDLE);
    grbl.tool_table.clear();
    expect_status("seed check-mode D1 geometry", "G21 G90 G10 L12 P1 R2.", Status_OK);

    memset(sys.position, 0, sizeof(sys.position));
    memset(gc_state.position, 0, sizeof(gc_state.position));
    plan_reset();
    plan_sync_position();

    travel_limits_ptr saved_check_travel_limits = grbl.check_travel_limits;
    travel_limit_checks = 0;
    travel_limit_max_abs_y = 0.0f;
    grbl.check_travel_limits = check_travel_limits_spy;

    state_set(STATE_CHECK_MODE);
    expect_status("check-mode compensated lead-in", "G1 G41 D1 X10. Y0. F100.", Status_OK);
    expect_status("check-mode compensated contour", "G1 X20. Y0. F100.", Status_OK);
    expect_status("check-mode compensated departure", "G1 G40 X30. Y0. F100.", Status_OK);

    grbl.check_travel_limits = saved_check_travel_limits;

    expect_unsigned("check mode reaches native limits", travel_limit_checks >= 3, true);
    expect_float("limits see compensated endpoint", travel_limit_max_abs_y, 1.0f);
    expect_unsigned("check validation queues no motion", plan_get_current_block() != NULL, false);

    plan_reset();
    plan_sync_position();
}

static void test_tool_length_semantics (void)
{
    parser_reset(NULL);
    state_set(STATE_CHECK_MODE);

    uint32_t saved_tool_count = grbl.tool_table.n_tools;
    get_tool_ptr saved_get_tool = grbl.tool_table.get_tool;

    memset(test_tools, 0, sizeof(test_tools));
    memset(test_tool_entries, 0, sizeof(test_tool_entries));
    for(tool_id_t tool = 1; tool <= 2; tool++) {
        test_tools[tool].tool_id = tool;
        test_tool_entries[tool].data = &test_tools[tool];
    }
    test_tools[1].offset.values[Z_AXIS] = 5.0f;
    test_tools[2].offset.values[Z_AXIS] = 8.0f;
    grbl.tool_table.n_tools = 2;
    grbl.tool_table.get_tool = test_get_tool;

    expect_status("reject overflowing H before lookup", "G43 H3000000000", Status_GcodeIllegalToolTableEntry);
    expect_status("reject overflowing T before lookup", "T3000000000", Status_GcodeIllegalToolTableEntry);

    expect_status("G43 H1 motion uses new offset", "G43 H1 G0 Z1.", Status_OK);
    expect_float("G43 H1 target includes new TLO", gc_state.position[Z_AXIS], 6.0f);
    expect_float("G43 H1 commits Z TLO", gc_state.modal.tool_length_offset[Z_AXIS], 5.0f);

    expect_status("G43 H2 motion replaces offset", "G43 H2 G0 Z2.", Status_OK);
    expect_float("G43 H2 target uses replacement TLO", gc_state.position[Z_AXIS], 10.0f);
    expect_float("G43 H2 commits replacement TLO", gc_state.modal.tool_length_offset[Z_AXIS], 8.0f);

    expect_status("H00 motion uses cancelled offset", "G43 H0 G0 Z1.", Status_OK);
    expect_unsigned("H00 motion leaves G49 mode", gc_state.modal.tool_offset_mode, ToolLengthOffset_Cancel);
    expect_float("H00 motion clears Z TLO", gc_state.modal.tool_length_offset[Z_AXIS], 0.0f);
    expect_float("H00 target excludes old TLO", gc_state.position[Z_AXIS], 1.0f);

    expect_status("reactivate TLO for G49 motion", "G43 H1", Status_OK);
    expect_status("G49 motion uses cancelled offset", "G49 G0 Z2.", Status_OK);
    expect_float("G49 target excludes old TLO", gc_state.position[Z_AXIS], 2.0f);
    expect_float("G49 clears Z TLO", gc_state.modal.tool_length_offset[Z_AXIS], 0.0f);

    test_tools[1].offset.values[X_AXIS] = 2.0f;
    expect_status("reject vector offset as Haas G43", "G43 H1", Status_GcodeUnsupportedCommand);
    test_tools[1].offset.values[X_AXIS] = 0.0f;

    expect_status("activate TLO before G28", "G43 H1", Status_OK);
    sys.homed.mask = AXES_BITMASK;
    expect_status("G28 cancels TLO", "G28", Status_OK);
    expect_unsigned("G28 leaves G49 mode", gc_state.modal.tool_offset_mode, ToolLengthOffset_Cancel);
    expect_float("G28 clears Z TLO", gc_state.modal.tool_length_offset[Z_AXIS], 0.0f);

    expect_status("activate TLO before M30", "G43 H1", Status_OK);
    expect_status("M30 cancels TLO", "M30", Status_OK);
    expect_unsigned("M30 leaves G49 mode", gc_state.modal.tool_offset_mode, ToolLengthOffset_Cancel);
    expect_float("M30 clears Z TLO", gc_state.modal.tool_length_offset[Z_AXIS], 0.0f);

    expect_status("activate TLO before M2", "G43 H1", Status_OK);
    expect_status("M2 cancels TLO", "M2", Status_OK);
    expect_unsigned("M2 leaves G49 mode", gc_state.modal.tool_offset_mode, ToolLengthOffset_Cancel);
    expect_float("M2 clears Z TLO", gc_state.modal.tool_length_offset[Z_AXIS], 0.0f);

    expect_status("activate TLO before reset", "G43 H1", Status_OK);
    sys.cold_start = false;
    gc_init(true);
    expect_unsigned("reset leaves G49 mode", gc_state.modal.tool_offset_mode, ToolLengthOffset_Cancel);
    expect_float("reset clears Z TLO", gc_state.modal.tool_length_offset[Z_AXIS], 0.0f);
    sys.cold_start = true;

    grbl.tool_table.n_tools = saved_tool_count;
    grbl.tool_table.get_tool = saved_get_tool;
}

static void test_persisted_g92_is_ignored (void)
{
    coord_system_data_t saved = {0}, persisted = {0};

    settings_read_coord_data(CoordinateSystem_G92, &saved);
    persisted.coord.values[X_AXIS] = 12.5f;
    settings_write_coord_data(CoordinateSystem_G92, &persisted);

    sys.cold_start = true;
    gc_init(false);
    expect_unsigned("Haas ignores persisted G92 flag", gc_state.g92_offset_applied, false);
    expect_float("Haas ignores persisted G92 value", gc_state.g92_offset.coord.values[X_AXIS], 0.0f);

    memset(&gc_state.modal.g5x_offset.data, 0, sizeof(gc_state.modal.g5x_offset.data));
    state_set(STATE_CHECK_MODE);
    expect_status("absolute target without hidden G92", "G0 X1.", Status_OK);
    expect_float("hidden G92 does not shift target", gc_state.position[X_AXIS], 1.0f);

    settings_write_coord_data(CoordinateSystem_G92, &saved);
}

static void test_canned_cycle_state (void)
{
    parser_reset(NULL);
    state_set(STATE_CHECK_MODE);

    expect_status("G83 Q-only cycle", "G83 X1. Y1. Z-1. R0.1 Q0.5 F10.", Status_OK);
    expect_float("G83 Q-only has no dwell", gc_state.canned.dwell, 0.0f);
    expect_float("G83 commits Q", gc_state.canned.delta, 0.5f);
    expect_status("reject invalid modal G83", "G83 Q0.1 D1.", Status_GcodeUnusedWords);
    expect_float("rejected G83 preserves Q", gc_state.canned.delta, 0.5f);

    expect_status("cancel G83", "G80", Status_OK);
    expect_status("G73 Q-only cycle", "G73 X1. Y1. Z-1. R0.1 Q0.25 F10.", Status_OK);
    expect_float("G73 Q-only has no dwell", gc_state.canned.dwell, 0.0f);

    expect_status("reject inverse-time canned cycle", "G93 G81 X1. Y1. Z-1. R0.1 F10.", Status_InvalidStatement);
    parser_reset(NULL);
    state_set(STATE_CHECK_MODE);
    expect_status("select inverse-time mode", "G93", Status_OK);
    expect_status("same-block G94 canned cycle", "G94 G81 X1. Y1. Z-1. R0.1 F10.", Status_OK);
    expect_status("reject plane change during cycle", "G18", Status_GcodeUnsupportedCommand);
    expect_status("cancel cycle before plane change", "G80 G18", Status_OK);
    expect_status("reject non-G17 Haas drilling cycle", "G81 X1. Z1. Y-1. R0.1 F10.", Status_GcodeIllegalPlane);
    expect_unsigned("rejected non-G17 cycle stays inactive", gc_state.modal.canned_cycle_active, false);
    expect_status("restore G17 after rejected cycle", "G17", Status_OK);
    expect_status("accept G17 Haas drilling cycle", "G81 X1. Y1. Z-1. R0.1 F10.", Status_OK);

    parser_reset(NULL);
    state_set(STATE_CHECK_MODE);
    expect_status("select G99 before M30", "G99", Status_OK);
    expect_status("activate cycle before M30", "G81 X1. Y1. Z-1. R0.1 F10.", Status_OK);
    expect_unsigned("cycle active before M30", gc_state.modal.canned_cycle_active, true);
    expect_status("M30 resets canned state", "M30", Status_OK);
    expect_unsigned("M30 clears canned active", gc_state.modal.canned_cycle_active, false);
    expect_unsigned("M30 restores G98", gc_state.modal.retract_mode, CCRetractMode_Previous);

    expect_status("select G99 before M2", "G99", Status_OK);
    expect_status("activate cycle before M2", "G81 X1. Y1. Z-1. R0.1 F10.", Status_OK);
    expect_status("M2 resets canned state", "M2", Status_OK);
    expect_unsigned("M2 clears canned active", gc_state.modal.canned_cycle_active, false);
    expect_unsigned("M2 restores G98", gc_state.modal.retract_mode, CCRetractMode_Previous);
}

static float planner_corner_limit (float first_junction_deviation, float second_junction_deviation)
{
    memset(sys.position, 0, sizeof(sys.position));
    if(!plan_reset()) {
        failures++;
        return 0.0f;
    }
    plan_sync_position();

    plan_line_data_t data;
    plan_data_init(&data);
    data.feed_rate = 1000.0f;
    data.acceleration_factor = 1.0f;
    data.junction_deviation = first_junction_deviation;

    float target[N_AXIS] = {0};
    target[X_AXIS] = 10.0f;
    if(!plan_buffer_line(target, &data)) {
        failures++;
        return 0.0f;
    }

    plan_data_init(&data);
    data.feed_rate = 1000.0f;
    data.acceleration_factor = 1.0f;
    data.junction_deviation = second_junction_deviation;
    target[Y_AXIS] = 10.0f;
    if(!plan_buffer_line(target, &data)) {
        failures++;
        return 0.0f;
    }

    plan_block_t *corner = plan_get_recent_block();

    return corner ? corner->max_junction_speed_sqr : 0.0f;
}

static void test_g187_adjacent_junctions (void)
{
    float tight_to_default = planner_corner_limit(0.001f, -1.0f);
    float default_to_tight = planner_corner_limit(-1.0f, 0.001f);
    float default_to_default = planner_corner_limit(-1.0f, -1.0f);

    expect_float("G187 E applies from prior segment", tight_to_default, default_to_tight);
    assertions++;
    if(tight_to_default < default_to_default)
        printf("PASS %-38s value=%.6f\n", "G187 E tightens either side", (double)tight_to_default);
    else {
        fprintf(stderr, "FAIL %-38s tight=%.6f default=%.6f\n",
                "G187 E tightens either side", (double)tight_to_default, (double)default_to_default);
        failures++;
    }
}

static void test_hardware_fail_closed (vfs_file_t *file)
{
    parser_reset(file);
    state_set(STATE_IDLE);

    expect_status("reject unmapped Haas M7", "M7", Status_GcodeUnsupportedCommand);

    hal.coolant_cap.flood = Off;
    expect_status("reject unavailable Haas M8", "M8", Status_GcodeUnsupportedCommand);
    hal.coolant_cap.flood = On;

    expect_status("reject spindle-on with null spindle", "M3", Status_GcodeUnsupportedCommand);

    sys.homed.mask = 0;
    expect_status("reject unhomed machine-coordinate move", "G53 G0 X1.", Status_HomingRequired);
    state_set(STATE_CHECK_MODE);
    expect_status("validate G53 in check mode", "G53 G0 X1.", Status_OK);
    expect_status("enable scaling before G53", "G51 P2", Status_OK);
    expect_status("reject scaled machine-coordinate move", "G53 G0 X1.", Status_GcodeUnsupportedCommand);
    expect_status("cancel scaling after G53 test", "G50", Status_OK);
    state_set(STATE_IDLE);

    expect_status("reject G43 without H", "G43", Status_GcodeValueWordMissing);
    expect_status("reject fractional H", "G43 H1.5", Status_GcodeCommandValueNotInteger);
    expect_status("reject negative H", "G43 H-1", Status_NegativeValue);

    gc_state.modal.spindle[0].state.on = On;
    gc_state.modal.spindle[0].hal->param->state.on = On;
    gc_state.modal.coolant.flood = On;
    expect_status("same-tool M6 still executes stop", "M6", Status_OK);
    expect_unsigned("same-tool M6 stops spindle", gc_state.modal.spindle[0].state.on, Off);
    expect_unsigned("same-tool M6 stops coolant", gc_state.modal.coolant.value, 0);

    expect_status("reject native M98 provider", "M98 P100", Status_GcodeUnsupportedCommand);
    expect_status("reject fractional native M98", "M98 P100.9", Status_GcodeUnsupportedCommand);
    expect_status("reject negative native M98", "M98 P-1", Status_GcodeUnsupportedCommand);

    settings.tool_change.mode = ToolChange_Ignore;
    expect_status("reject no-op Haas M6", "M6", Status_GcodeUnsupportedCommand);

    pallet_calls = 0;
    expect_status("complete M30 without pallet", "M30", Status_OK);
    expect_unsigned("M30 pallet callback suppressed", pallet_calls, 0);

    settings.mode = Mode_Lathe;
    expect_status("reject non-mill machine mode", "G0 X1.", Status_GcodeUnsupportedCommand);
    settings.mode = Mode_Standard;
}

static bool initialize_core (void)
{
    memset(&grbl, 0, sizeof(grbl_t));
    grbl.on_execute_realtime = protocol_execute_noop;
    grbl.enqueue_gcode = protocol_enqueue_gcode;
    grbl.on_get_errors = errors_get_details;
    grbl.on_file_open = prior_file_open;
    grbl.on_stream_changed = prior_stream_changed;
    grbl.report.status_message = discard_status;

    memset(&hal, 0, sizeof(grbl_hal_t));
    hal.version = HAL_VERSION;
    hal.driver_reset = dummy_handler;
    hal.irq_enable = dummy_handler;
    hal.irq_disable = dummy_handler;
    hal.nvs.size = GRBL_NVS_SIZE;

    if(!driver_init()) {
        fprintf(stderr, "Test HAL initialization failed\n");
        return false;
    }

    memset(physical_nvs_store, 0xFF, sizeof(physical_nvs_store));
    hal.nvs.type = NVS_FRAM;
    hal.nvs.size = GRBL_NVS_SIZE;
    hal.nvs.memcpy_to_nvs = physical_memcpy_to_nvs;
    hal.nvs.memcpy_from_nvs = physical_memcpy_from_nvs;

    memset(&sys, 0, sizeof(system_t));
    sys.cold_start = true;

    if(!nvs_buffer_alloc() || !nvs_buffer_init()) {
        fprintf(stderr, "NVS buffer initialization failed\n");
        return false;
    }

    settings_init();
    report_init_fns();
    grbl.report.feedback_message = discard_feedback;
    // The production startup path installs this in limits_init(). This
    // minimal host harness initializes parser/planner components directly.
    grbl.check_travel_limits = check_travel_limits_allow;
    hal.stream.write = discard_output;
    hal.stream.write_all = discard_output;
    hal.stream.is_connected = stream_disconnected;
    gc_init(false);

    return true;
}

static vfs_file_t *create_test_file (void)
{
    static test_vfs_file_t file;

    memset(&file, 0, sizeof(file));
    file.file.fs = &test_file_fs;

    return &file.file;
}

int main (void)
{
    if(!initialize_core())
        return EXIT_FAILURE;

    vfs_file_t *file = create_test_file();

    if(file == NULL) {
        fprintf(stderr, "Unable to create RAM-backed test program\n");
        return EXIT_FAILURE;
    }

    hal.stream.file = file;

    test_prescan_seek_and_repeat(file);
    test_backward_target(file);
    test_target_only_enforcement(file);
    test_duplicate_target(file);
    test_orphan_return(file);
    test_cross_nesting(file);
    test_seek_failures();
    test_position_returning_vfs();
    test_prescan_transaction_and_lifecycle(file);
    test_transactional_modes(file);
    test_canned_cycle_state();
    test_tool_register_programming();
    test_cutter_comp_semantics();
    test_cutter_comp_planner_integration();
    test_cutter_comp_check_validation();
    test_tool_length_semantics();
    test_persisted_g92_is_ignored();
    test_hardware_fail_closed(file);
    // This test intentionally leaves planner blocks queued; keep it last so
    // later parser state changes do not enter the minimal host stepper stub.
    test_g187_adjacent_junctions();

    hal.stream.file = NULL;
    nvs_buffer_free();

    if(failures) {
        fprintf(stderr, "Haas core integration tests failed (%u of %u assertions).\n", failures, assertions);
        return EXIT_FAILURE;
    }

    printf("Haas core integration tests passed (%u assertions).\n", assertions);

    return EXIT_SUCCESS;
}
