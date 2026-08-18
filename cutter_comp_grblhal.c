/*
  cutter_comp_grblhal.c - hardened grblHAL adapter for the 2D cutter
  compensation engine.

  Part of grblHAL. The geometry engine is derived from Jason Titcomb's GPLv3
  cutter-compensation work. This adapter intentionally exposes only the
  conservative Haas mill subset validated in gcode.c.
*/

#include "hal.h"

#if HAAS_MILL_GCODE_ENABLE && HAAS_MILL_CUTTER_COMP_ENABLE && CUTTER_COMP_ENABLE

#include <math.h>
#include <string.h>

#include "cutter_comp.h"
#include "motion_control.h"
#include "report.h"
#include "state_machine.h"

static mc_line_ptr core_mc_line = NULL;
static mc_arc_ptr core_mc_arc = NULL;
static gc_ccomp_t requested_comp = {0};
static plane_t comp_plane = {0};
static coord_data_t programmed_position = {0};
static plan_line_data_t source_plan_data = {0};
static bool source_plan_data_valid = false;
static bool comp_engine_active = false;
static status_code_t emit_status = Status_Handled;

static void cc_adapter_reset (const float *position)
{
    requested_comp = (gc_ccomp_t){0};
    comp_plane = (plane_t){ .axis_0 = X_AXIS, .axis_1 = Y_AXIS, .axis_linear = Z_AXIS };
    programmed_position = (coord_data_t){0};

    if(position)
        memcpy(programmed_position.values, position, sizeof(programmed_position.values));

    source_plan_data_valid = false;
    comp_engine_active = false;
    emit_status = Status_Handled;
    cc_api_init(0.0f, CC_UNITS_MM, NULL, NULL);
}

static void cc_message (cc_status_code_t code, msg_type_t severity, uint32_t line_number)
{
    (void)line_number;

    if(severity != CC_MSG_ERROR || state_get() == STATE_CHECK_MODE)
        return;

    const char *message = "Cutter compensation geometry error";

    switch(code) {
        case cc_status_ArcRadiusInconsistent: message = "Cutter comp: inconsistent arc radius"; break;
        case cc_status_InvalidMove: message = "Cutter comp: invalid move"; break;
        case cc_status_MoveTooShort: message = "Cutter comp: lead move shorter than D radius"; break;
        case cc_status_ArcLtToolRad: message = "Cutter comp: inside arc is not larger than D radius"; break;
        case cc_status_CompInCrossing: message = "Cutter comp: invalid lead-in crossing"; break;
        case cc_status_CompOutCrossing: message = "Cutter comp: invalid lead-out crossing"; break;
        case cc_status_UnresolvedGap: message = "Cutter comp: unresolved compensated corner"; break;
        case cc_status_InputBufferOverflow: message = "Cutter comp: input buffer overflow"; break;
        case cc_status_OutputBufferOverflow: message = "Cutter comp: output buffer overflow"; break;
        case cc_status_GlobalSelfIntersection: message = "Cutter comp: self-intersection"; break;
        default: break;
    }

    report_message(message, Message_Warning);
}

static void cc_emit (const move2d *move)
{
    if(move == NULL || !move->valid || emit_status != Status_Handled)
        return;

    plan_line_data_t plan_data = source_plan_data_valid ? source_plan_data : (plan_line_data_t){0};
    coord_data_t target = {0}, position = {0};

    // Buffered geometry must never replay a later block's message or output
    // command. Haas mode rejects M/G co-block execution, but these pointers
    // are cleared defensively as well.
    plan_data.message = NULL;
    plan_data.output_commands = NULL;
    plan_data.feed_rate = move->feed;
    plan_data.line_number = (line_number_t)move->lineNum;
    plan_data.condition.rapid_motion = move->type == CC_MOT_RAPID;
    // Parser validation covered the programmed centerline target. The engine
    // has now produced a different compensated target, so force native motion
    // control to apply soft limits to the point that will actually be queued.
    plan_data.condition.target_validated = Off;
    plan_data.condition.target_valid = Off;

    memcpy(target.values, plan_get_position(), sizeof(target.values));
    target.values[comp_plane.axis_0] = move->p_1.x;
    target.values[comp_plane.axis_1] = move->p_1.y;
    target.values[comp_plane.axis_linear] = move->z_1;

    if(move->type == CC_MOT_LINE || move->type == CC_MOT_RAPID) {
        emit_status = core_mc_line(target.values, &plan_data);
        return;
    }

    if(move->type == CC_MOT_ARC) {
        coord_data_t offset = {0};

        memcpy(position.values, target.values, sizeof(position.values));
        position.values[comp_plane.axis_0] = move->p_0.x;
        position.values[comp_plane.axis_1] = move->p_0.y;
        position.values[comp_plane.axis_linear] = move->z_0;
        offset.values[comp_plane.axis_0] = move->center.x - move->p_0.x;
        offset.values[comp_plane.axis_1] = move->center.y - move->p_0.y;

        emit_status = core_mc_arc(target.values, &plan_data, position.values, offset.values,
                                  fabsf(move->radius), comp_plane,
                                  move->arcDir == CC_ARC_CCW ? 1 : -1);
    }
}

static status_code_t cc_result (cc_status_code_t status)
{
    if(status == cc_status_OK && emit_status == Status_Handled)
        return Status_Handled;

    // A live geometry failure may be discovered one source block after the
    // last compensated endpoint was emitted. Reconcile the parser to the
    // planner endpoint before discarding the delayed source state; otherwise
    // a later incremental command would start from a position never queued.
    if(state_get() != STATE_CHECK_MODE)
        memcpy(gc_state.position, plan_get_position(), sizeof(gc_state.position));

    gc_state.modal.cutter_comp.side = CComp_Off;
    cc_adapter_reset(gc_state.position);

    return emit_status == Status_Handled ? Status_CutterCompInvalid : emit_status;
}

static move2d cc_move (float *target, plan_line_data_t *plan_data, float *position,
                       float *offset, float radius, int32_t turns, bool arc)
{
    move2d move = {0};

    move.p_0 = cc_v2(position ? position[comp_plane.axis_0] : programmed_position.values[comp_plane.axis_0],
                     position ? position[comp_plane.axis_1] : programmed_position.values[comp_plane.axis_1]);
    move.p_1 = cc_v2(target[comp_plane.axis_0], target[comp_plane.axis_1]);
    move.z_0 = position ? position[comp_plane.axis_linear] : programmed_position.values[comp_plane.axis_linear];
    move.z_1 = target[comp_plane.axis_linear];
    move.feed = plan_data ? plan_data->feed_rate : 0.0f;
    move.lineNum = plan_data ? plan_data->line_number : 0;
    move.type = arc ? CC_MOT_ARC : (plan_data && plan_data->condition.rapid_motion ? CC_MOT_RAPID : CC_MOT_LINE);
    move.valid = true;

    if(arc) {
        move.center = cc_v2(move.p_0.x + offset[comp_plane.axis_0],
                            move.p_0.y + offset[comp_plane.axis_1]);
        move.radius = radius;
        move.arcDir = turns > 0 ? CC_ARC_CCW : CC_ARC_CW;
    }

    memcpy(programmed_position.values, target, sizeof(programmed_position.values));

    return move;
}

static status_code_t cc_line (float *target, plan_line_data_t *plan_data)
{
    if(!comp_engine_active && requested_comp.side == CComp_Off)
        return core_mc_line(target, plan_data);

    if((plan_data && plan_data->condition.rapid_motion) ||
       fabsf(target[comp_plane.axis_linear] - programmed_position.values[comp_plane.axis_linear]) > 0.000001f)
        return Status_CutterCompConflict;

    source_plan_data_valid = plan_data != NULL;
    if(source_plan_data_valid)
        source_plan_data = *plan_data;
    emit_status = Status_Handled;

    bool turning_off = comp_engine_active && requested_comp.side == CComp_Off;
    if(turning_off)
        cc_api_set_comp(CC_COMP_OFF);

    move2d move = cc_move(target, plan_data, NULL, NULL, 0.0f, 0, false);
    cc_status_code_t status = cc_api_process_move(&move);

    if(status == cc_status_OK && turning_off)
        status = cc_api_process_move(NULL);

    if(status == cc_status_OK && turning_off) {
        comp_engine_active = false;
        source_plan_data_valid = false;
    }

    return cc_result(status);
}

static status_code_t cc_arc (float *target, plan_line_data_t *plan_data, float *position,
                             float *offset, float radius, plane_t plane, int32_t turns)
{
    if(!comp_engine_active)
        return core_mc_arc(target, plan_data, position, offset, radius, plane, turns);

    if(plane.axis_0 != comp_plane.axis_0 || plane.axis_1 != comp_plane.axis_1 ||
       plane.axis_linear != comp_plane.axis_linear || (turns != 1 && turns != -1) ||
       fabsf(target[comp_plane.axis_linear] - position[comp_plane.axis_linear]) > 0.000001f)
        return Status_CutterCompConflict;

    source_plan_data_valid = plan_data != NULL;
    if(source_plan_data_valid)
        source_plan_data = *plan_data;
    emit_status = Status_Handled;

    move2d move = cc_move(target, plan_data, position, offset, radius, turns, true);

    return cc_result(cc_api_process_move(&move));
}

void cc_init (void)
{
    if(grbl.mc_line != cc_line) {
        core_mc_line = grbl.mc_line;
        grbl.mc_line = cc_line;
    }

    if(grbl.mc_arc != cc_arc) {
        core_mc_arc = grbl.mc_arc;
        grbl.mc_arc = cc_arc;
    }

    cc_adapter_reset(gc_state.position);
}

bool cc_enable (gc_ccomp_t *comp_data, plane_t plane, coord_data_t *position)
{
    if(comp_data == NULL || position == NULL)
        return false;

    if(comp_data->side != CComp_Off) {
        if(plane.axis_0 != X_AXIS || plane.axis_1 != Y_AXIS || plane.axis_linear != Z_AXIS || comp_engine_active)
            return false;

        comp_plane = plane;
        requested_comp = *comp_data;
        memcpy(programmed_position.values, position->values, sizeof(programmed_position.values));

        cc_units units = gc_state.modal.units_imperial ? CC_UNITS_INCH : CC_UNITS_MM;
        float engine_radius = units == CC_UNITS_INCH ? comp_data->radius / MM_PER_INCH : comp_data->radius;

        cc_api_init(engine_radius, units, cc_emit, cc_message);
        cc_api_set_corner_treatment_mode(CC_CTM_ROLL);
        cc_api_set_lookahead_enabled(false);
        cc_api_set_comp(comp_data->side == CComp_Left ? CC_COMP_LEFT : CC_COMP_RIGHT);
        comp_engine_active = true;
    } else if(comp_engine_active) {
        // G40 is completed by the following G01 departure move. Do not flush
        // here or the departure would execute without compensation.
        requested_comp = *comp_data;
    } else {
        cc_adapter_reset(position->values);
    }

    return true;
}

#endif
