#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "cutter_comp.h"

#define ARRAY_SIZE(array) (sizeof(array) / sizeof((array)[0]))
#define XY_TOLERANCE 0.001f

typedef struct {
    cc_status_code_t code;
    msg_type_t severity;
    uint32_t line_number;
} captured_message_t;

static move2d emitted[32];
static captured_message_t messages[32];
static size_t emitted_count;
static size_t message_count;
static unsigned int failures;

static void capture_move (const move2d *move)
{
    if (emitted_count < ARRAY_SIZE(emitted))
        emitted[emitted_count++] = *move;
}

static void capture_message (cc_status_code_t code, msg_type_t severity, uint32_t line_number)
{
    if (message_count < ARRAY_SIZE(messages)) {
        messages[message_count].code = code;
        messages[message_count].severity = severity;
        messages[message_count].line_number = line_number;
        message_count++;
    }
}

static void check (bool condition, const char *test, const char *detail)
{
    if (!condition) {
        fprintf(stderr, "FAIL: %s: %s\n", test, detail);
        failures++;
    }
}

static bool nearly_equal (float actual, float expected)
{
    return fabsf(actual - expected) <= XY_TOLERANCE;
}

static void check_point (vec2 actual, float x, float y, const char *test, const char *detail)
{
    if (!nearly_equal(actual.x, x) || !nearly_equal(actual.y, y)) {
        fprintf(stderr, "FAIL: %s: %s (got %.6f, %.6f; expected %.6f, %.6f)\n",
                test, detail, actual.x, actual.y, x, y);
        failures++;
    }
}

static void reset_engine (float radius)
{
    memset(emitted, 0, sizeof(emitted));
    memset(messages, 0, sizeof(messages));
    emitted_count = 0;
    message_count = 0;
    cc_api_init(radius, CC_UNITS_MM, capture_move, capture_message);
    cc_api_set_lookahead_enabled(false);
    cc_api_set_corner_treatment_mode(CC_CTM_ROLL);
}

static move2d line_move (float x0, float y0, float x1, float y1, uint32_t line_number)
{
    move2d move = {0};

    move.p_0 = cc_v2(x0, y0);
    move.p_1 = cc_v2(x1, y1);
    move.feed = 100.0f;
    move.lineNum = line_number;
    move.type = CC_MOT_LINE;
    move.hasXY = true;
    move.valid = true;

    return move;
}

static move2d arc_move (float x0, float y0, float x1, float y1,
                        float cx, float cy, float radius, arc_dir direction,
                        uint32_t line_number)
{
    move2d move = {0};

    move.p_0 = cc_v2(x0, y0);
    move.p_1 = cc_v2(x1, y1);
    move.center = cc_v2(cx, cy);
    move.radius = radius;
    move.feed = 100.0f;
    move.lineNum = line_number;
    move.type = CC_MOT_ARC;
    move.arcDir = (uint8_t)direction;
    move.hasXY = true;
    move.valid = true;

    return move;
}

static cc_status_code_t process_line (float x0, float y0, float x1, float y1, uint32_t line_number)
{
    move2d move = line_move(x0, y0, x1, y1, line_number);
    return cc_api_process_move(&move);
}

static cc_status_code_t process_arc (float x0, float y0, float x1, float y1,
                                     float cx, float cy, float radius,
                                     arc_dir direction, uint32_t line_number)
{
    move2d move = arc_move(x0, y0, x1, y1, cx, cy, radius, direction, line_number);
    return cc_api_process_move(&move);
}

static void test_line_geometry (comp_side side, float radius, float expected_y, const char *test)
{
    reset_engine(radius);
    cc_api_set_comp(side);

    check(process_line(0.0f, 0.0f, 10.0f, 0.0f, 10) == cc_status_OK,
          test, "lead-in should be accepted");
    check(process_line(10.0f, 0.0f, 20.0f, 0.0f, 20) == cc_status_OK,
          test, "steady line should be accepted");
    cc_api_set_comp(CC_COMP_OFF);
    check(process_line(20.0f, 0.0f, 30.0f, 0.0f, 30) == cc_status_OK,
          test, "lead-out should be accepted");
    check(cc_api_process_move(NULL) == cc_status_OK, test, "flush should succeed");

    check(emitted_count == 3, test, "three moves should be emitted");
    if (emitted_count == 3) {
        check_point(emitted[0].p_0, 0.0f, 0.0f, test, "lead-in start");
        check_point(emitted[0].p_1, 10.0f, expected_y, test, "lead-in end");
        check_point(emitted[1].p_0, 10.0f, expected_y, test, "steady start");
        check_point(emitted[1].p_1, 20.0f, expected_y, test, "steady end");
        check_point(emitted[2].p_0, 20.0f, expected_y, test, "lead-out start");
        check_point(emitted[2].p_1, 30.0f, 0.0f, test, "lead-out end");
    }
    check(message_count == 0, test, "valid path should not report an error");
}

static void test_exact_radius_leads (void)
{
    const char *test = "exact-radius lead-in and lead-out";

    reset_engine(1.0f);
    cc_api_set_comp(CC_COMP_LEFT);
    check(process_line(0.0f, 0.0f, 1.0f, 0.0f, 10) == cc_status_OK,
          test, "exact-radius lead-in should be accepted");
    check(process_line(1.0f, 0.0f, 3.0f, 0.0f, 20) == cc_status_OK,
          test, "steady move should be accepted");
    cc_api_set_comp(CC_COMP_OFF);
    check(process_line(3.0f, 0.0f, 4.0f, 0.0f, 30) == cc_status_OK,
          test, "exact-radius lead-out should be accepted");
    check(cc_api_process_move(NULL) == cc_status_OK, test, "flush should succeed");
    check(emitted_count == 3, test, "accepted path should emit three moves");
    check(message_count == 0, test, "accepted path should not report an error");
}

static void test_short_lead_in (void)
{
    const char *test = "short lead-in";

    reset_engine(1.0f);
    cc_api_set_comp(CC_COMP_LEFT);
    check(process_line(0.0f, 0.0f, 0.99f, 0.0f, 10) == cc_status_OK,
          test, "first buffered move should be accepted provisionally");
    check(process_line(0.99f, 0.0f, 3.0f, 0.0f, 20) == cc_status_MoveTooShort,
          test, "lead-in shorter than the radius should be rejected");
    check(message_count > 0 && messages[message_count - 1].code == cc_status_MoveTooShort,
          test, "short lead-in should report MoveTooShort");
}

static void test_short_lead_out (void)
{
    const char *test = "short lead-out";

    reset_engine(1.0f);
    cc_api_set_comp(CC_COMP_LEFT);
    check(process_line(0.0f, 0.0f, 2.0f, 0.0f, 10) == cc_status_OK,
          test, "lead-in should be accepted");
    check(process_line(2.0f, 0.0f, 4.0f, 0.0f, 20) == cc_status_OK,
          test, "steady move should be accepted");
    cc_api_set_comp(CC_COMP_OFF);
    check(process_line(4.0f, 0.0f, 4.99f, 0.0f, 30) == cc_status_MoveTooShort,
          test, "lead-out shorter than the radius should be rejected");
    check(message_count > 0 && messages[message_count - 1].code == cc_status_MoveTooShort,
          test, "short lead-out should report MoveTooShort");
}

static void test_valid_arc (void)
{
    const char *test = "valid compensated arc";

    reset_engine(1.0f);
    cc_api_set_comp(CC_COMP_LEFT);
    check(process_line(0.0f, 0.0f, 10.0f, 0.0f, 10) == cc_status_OK,
          test, "lead-in should be accepted");
    check(process_arc(10.0f, 0.0f, 20.0f, 10.0f, 10.0f, 10.0f, 10.0f,
                      CC_ARC_CCW, 20) == cc_status_OK,
          test, "consistent arc should be accepted");
    cc_api_set_comp(CC_COMP_OFF);
    check(process_line(20.0f, 10.0f, 20.0f, 20.0f, 30) == cc_status_OK,
          test, "lead-out should be accepted");
    check(cc_api_process_move(NULL) == cc_status_OK, test, "flush should succeed");

    check(emitted_count == 3, test, "line, arc, and line should be emitted");
    if (emitted_count == 3) {
        check(emitted[1].type == CC_MOT_ARC, test, "middle move should remain an arc");
        check(nearly_equal(emitted[1].radius, 9.0f), test, "left/CCW offset radius should be 9 mm");
        check_point(emitted[1].p_0, 10.0f, 1.0f, test, "offset arc start");
        check_point(emitted[1].p_1, 19.0f, 10.0f, test, "offset arc end");
    }
    check(message_count == 0, test, "valid arc should not report an error");
}

static void test_inconsistent_arc (void)
{
    const char *test = "inconsistent arc";

    reset_engine(1.0f);
    cc_api_set_comp(CC_COMP_LEFT);
    check(process_line(0.0f, 0.0f, 10.0f, 0.0f, 10) == cc_status_OK,
          test, "lead-in should be accepted");
    check(process_arc(10.0f, 0.0f, 20.1f, 10.0f, 10.0f, 10.0f, 10.0f,
                      CC_ARC_CCW, 20) == cc_status_ArcRadiusInconsistent,
          test, "endpoint radii inconsistent with the center should be rejected");
    check(message_count > 0 && messages[message_count - 1].code == cc_status_ArcRadiusInconsistent,
          test, "bad arc should report ArcRadiusInconsistent");
}

static void test_inside_arc_not_larger_than_tool (void)
{
    const char *test = "inside arc not larger than tool";

    reset_engine(1.0f);
    cc_api_set_comp(CC_COMP_LEFT);
    check(process_line(0.0f, 0.0f, 10.0f, 0.0f, 10) == cc_status_OK,
          test, "lead-in should be accepted");
    check(process_arc(10.0f, 0.0f, 11.0f, 1.0f, 10.0f, 1.0f, 1.0f,
                      CC_ARC_CCW, 20) == cc_status_ArcLtToolRad,
          test, "inside arc radius equal to tool radius should be rejected");
    check(message_count > 0 && messages[message_count - 1].code == cc_status_ArcLtToolRad,
          test, "small inside arc should report ArcLtToolRad");
}

static void test_unresolved_uturn_fails_immediately (void)
{
    const char *test = "unresolved U-turn";

    reset_engine(1.0f);
    cc_api_set_comp(CC_COMP_LEFT);
    check(process_line(0.0f, 0.0f, 10.0f, 0.0f, 10) == cc_status_OK,
          test, "lead-in should be accepted");
    check(process_line(10.0f, 0.0f, 20.0f, 0.0f, 20) == cc_status_OK,
          test, "steady move should be accepted");

    size_t emitted_before_uturn = emitted_count;

    check(process_line(20.0f, 0.0f, 10.0f, 0.0f, 30) == cc_status_UnresolvedGap,
          test, "the offending U-turn should report its error immediately");
    check(message_count > 0 && messages[message_count - 1].code == cc_status_UnresolvedGap,
          test, "the U-turn should report UnresolvedGap");
    check(emitted_count == emitted_before_uturn,
          test, "the failing junction must not emit a cutter-diameter bridge");
}

static void test_reset_and_flush (void)
{
    const char *test = "reset and flush";

    reset_engine(1.0f);
    cc_api_set_comp(CC_COMP_LEFT);
    check(process_line(0.0f, 0.0f, 10.0f, 0.0f, 10) == cc_status_OK,
          test, "pending move should be accepted");
    check(emitted_count == 0, test, "first move should remain buffered");

    cc_api_init(1.0f, CC_UNITS_MM, capture_move, capture_message);
    check(cc_api_get_comp() == CC_COMP_OFF, test, "reset should turn compensation off");
    check(cc_api_get_mode() == CC_CM_NONE, test, "reset should clear compensation mode");
    check(cc_api_process_move(NULL) == cc_status_OK, test, "flush after reset should succeed");
    check(emitted_count == 0, test, "reset should discard the previously buffered move");

    cc_api_set_comp(CC_COMP_RIGHT);
    check(process_line(0.0f, 0.0f, 10.0f, 0.0f, 20) == cc_status_OK,
          test, "new move should be accepted after reset");
    check(cc_api_process_move(NULL) == cc_status_OK, test, "first flush should succeed");
    check(emitted_count == 1, test, "first flush should emit the pending move once");
    check(cc_api_process_move(NULL) == cc_status_OK, test, "second flush should succeed");
    check(emitted_count == 1, test, "second flush should not duplicate output");
}

int main (void)
{
    test_line_geometry(CC_COMP_LEFT, 1.0f, 1.0f, "G41 line geometry");
    test_line_geometry(CC_COMP_RIGHT, 1.0f, -1.0f, "G42 line geometry");
    test_line_geometry(CC_COMP_LEFT, -1.0f, -1.0f, "negative radius side inversion");
    test_exact_radius_leads();
    test_short_lead_in();
    test_short_lead_out();
    test_valid_arc();
    test_inconsistent_arc();
    test_inside_arc_not_larger_than_tool();
    test_unresolved_uturn_fails_immediately();
    test_reset_and_flush();

    if (failures != 0) {
        fprintf(stderr, "%u cutter-comp engine assertion(s) failed\n", failures);
        return 1;
    }

    puts("cutter-comp engine tests passed");
    return 0;
}
