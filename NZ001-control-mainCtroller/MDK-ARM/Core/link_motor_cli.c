#include "link_motor_cli.h"

#include "dbg_cli.h"
#include "debug_softuart.h"
#include "proto_motor_master.h"
#include "mcu_proto.h"
#include <stdlib.h>
#include <string.h>

static void to_lower(char *s)
{
    for (; s != NULL && *s != '\0'; s++) {
        if (*s >= 'A' && *s <= 'Z') {
            *s = (char)(*s - 'A' + 'a');
        }
    }
}

#if DBG_CLI_DANGER_LOG

static void link_print_danger_report(const Nz001DangerReportPayload *rep)
{
    const char *sub_name;

    if (rep == NULL || rep->valid == 0u) {
        DBG_UART_PutString(">WARN [DANGER] no snapshot\r\n");
        return;
    }
    sub_name = ProtoMotor_MasterDangerSubName(rep->sub_reason);

    if (rep->reason == NZ001_ESTOP_SOFT_LIMIT) {
        float over_deg = 0.0f;
        const char *side = "in_range";
        if (rep->rel_deg < rep->limit_min_deg) {
            over_deg = rep->limit_min_deg - rep->rel_deg;
            side = "below_min";
        } else if (rep->rel_deg > rep->limit_max_deg) {
            over_deg = rep->rel_deg - rep->limit_max_deg;
            side = "above_max";
        }
        DBG_UART_Printf(">WARN [DANGER] soft_limit joint%u sub=%s rel=%.2f range=[%.2f,%.2f] over=%.2f(%s) raw=%.2f ref=%.2f hold_snap=%.2f hold_target=%.2f action=%s ver=%u\r\n",
                        (unsigned)rep->joint,
                        sub_name,
                        (double)rep->rel_deg,
                        (double)rep->limit_min_deg,
                        (double)rep->limit_max_deg,
                        (double)over_deg,
                        side,
                        (double)rep->raw_deg,
                        (double)rep->ref_zero_deg,
                        (double)rep->hold_raw_deg,
                        (double)rep->hold_target_raw_deg,
                        ProtoMotor_MasterDangerActionStr(rep->action_flags),
                        (unsigned)rep->report_ver);
        return;
    }

    if (rep->sub_reason == NZ001_DANGER_SUB_MOTOR_FAULT) {
        DBG_UART_Printf(">WARN [DANGER] motor_fault joint%u reason=%u fault=0x%04X raw=%.2f hold_target=%.2f action=%s ver=%u\r\n",
                        (unsigned)rep->joint,
                        (unsigned)rep->reason,
                        (unsigned)rep->fault_code,
                        (double)rep->raw_deg,
                        (double)rep->hold_target_raw_deg,
                        ProtoMotor_MasterDangerActionStr(rep->action_flags),
                        (unsigned)rep->report_ver);
        return;
    }

    if (rep->sub_reason == NZ001_DANGER_SUB_MOTOR_OVERTEMP ||
        rep->sub_reason == NZ001_DANGER_SUB_DRIVER_OVERTEMP) {
        DBG_UART_Printf(">WARN [DANGER] overtemp joint%u sub=%s temp=%.1f limit=%.1f action=%s motion=%s raw=%.2f ver=%u\r\n",
                        (unsigned)rep->joint,
                        sub_name,
                        (double)rep->temp_c,
                        (double)rep->temp_limit_c,
                        ProtoMotor_MasterDangerActionStr(rep->action_flags),
                        ProtoMotor_MasterMotionDirName(rep->motion_dir),
                        (double)rep->raw_deg,
                        (unsigned)rep->report_ver);
        return;
    }

    DBG_UART_Printf(">WARN [DANGER] protect joint%u sub=%s value=%.3f prev=%.3f limit=%.3f action=%s motion=%s raw=%.2f hold_target=%.2f ver=%u\r\n",
                    (unsigned)rep->joint,
                    sub_name,
                    (double)rep->effort_value,
                    (double)rep->effort_prev,
                    (double)rep->effort_limit,
                    ProtoMotor_MasterDangerActionStr(rep->action_flags),
                    ProtoMotor_MasterMotionDirName(rep->motion_dir),
                    (double)rep->raw_deg,
                    (double)rep->hold_target_raw_deg,
                    (unsigned)rep->report_ver);
}

#endif /* DBG_CLI_DANGER_LOG */

static void link_print_last_error(const char *tag)
{
    Nz001ErrorPayload err;
    uint32_t age_ms = 0u;

    if (!ProtoMotor_MasterGetLastError(&err, &age_ms)) {
        DBG_UART_Printf(">ERR %s: no ack/timeout\r\n", tag);
        return;
    }

    DBG_UART_Printf(">ERR %s: %s(0x%04X) detail=0x%04X age=%lums\r\n",
                    tag,
                    ProtoMotor_MasterErrorName(err.err_code),
                    (unsigned)err.err_code,
                    (unsigned)err.detail,
                    (unsigned long)age_ms);

#if DBG_CLI_DANGER_LOG
    if (err.err_code == NZ001_ERR_SOFT_LIMIT ||
        err.err_code == NZ001_ERR_DANGER_ACTIVE) {
        Nz001DangerReportPayload rep;
        if (ProtoMotor_MasterFetchDangerReport(180u, &rep) != 0u) {
            link_print_danger_report(&rep);
        } else {
            DBG_UART_PutString(">WARN [DANGER] fetch report timeout\r\n");
        }
    }
#endif
}

static void link_print_profile_line(const char *tag,
                                    uint8_t mode_idx,
                                    const Nz001MotorProfilePayload *p)
{
    if (p == NULL) {
        return;
    }
    DBG_UART_Printf("%s mode%u go_t=%.3f go_w=%.3f go_kp=%.3f go_kw=%.3f lk_speed=%lu\r\n",
                    tag,
                    (unsigned)mode_idx,
                    (double)p->go_torque_nm,
                    (double)p->go_w_rad_s,
                    (double)p->go_kp,
                    (double)p->go_kw,
                    (unsigned long)p->lk_max_speed_dps_x100);
}

static uint8_t link_profile_set_field(Nz001MotorProfilePayload *p,
                                      const char *field,
                                      const char *value)
{
    if (p == NULL || field == NULL || value == NULL) {
        return 0u;
    }
    if (strcmp(field, "go_t") == 0 || strcmp(field, "t") == 0 || strcmp(field, "torque") == 0) {
        p->go_torque_nm = (float)strtod(value, NULL);
    } else if (strcmp(field, "go_w") == 0 || strcmp(field, "w") == 0) {
        p->go_w_rad_s = (float)strtod(value, NULL);
    } else if (strcmp(field, "go_kp") == 0 || strcmp(field, "kp") == 0) {
        p->go_kp = (float)strtod(value, NULL);
    } else if (strcmp(field, "go_kw") == 0 || strcmp(field, "kw") == 0 || strcmp(field, "kd") == 0) {
        p->go_kw = (float)strtod(value, NULL);
    } else if (strcmp(field, "lk_speed") == 0 || strcmp(field, "speed") == 0 || strcmp(field, "lk_spd") == 0) {
        p->lk_max_speed_dps_x100 = (uint32_t)strtoul(value, NULL, 0);
    } else {
        return 0u;
    }
    return 1u;
}

void LinkMotorCli_Handle(int argc, char *argv[])
{
    if (argc < 1 || argv[0] == NULL) {
        return;
    }

    to_lower(argv[0]);

    if (strcmp(argv[0], "set") == 0) {
        if (argc < 3) {
            DBG_UART_PutString(">ERR link motor set: need joint deg [mode] [hold]\r\n");
            return;
        }
        unsigned long joint = strtoul(argv[1], NULL, 0);
        float deg = (float)strtod(argv[2], NULL);
        unsigned long mode = (argc >= 4) ? strtoul(argv[3], NULL, 0) : 0u;
        unsigned long hold = (argc >= 5) ? strtoul(argv[4], NULL, 0) : 1u;
        if (joint >= NZ001_JOINT_COUNT || mode > 2u ||
            !ProtoMotor_MasterSetOne((uint8_t)joint, deg, (uint8_t)mode, (uint8_t)hold)) {
            link_print_last_error("link motor set");
            return;
        }
        DBG_UART_Printf(">OK link motor set j%lu %.2fdeg\r\n", joint, (double)deg);
        return;
    }

    if (strcmp(argv[0], "hold") == 0) {
        if (argc < 3) {
            DBG_UART_PutString(">ERR link motor hold: need joint 0|1\r\n");
            return;
        }
        unsigned long joint = strtoul(argv[1], NULL, 0);
        unsigned long en = strtoul(argv[2], NULL, 0);
        if (joint >= NZ001_JOINT_COUNT ||
            !ProtoMotor_MasterHoldSet((uint8_t)joint, (uint8_t)en)) {
            DBG_UART_PutString(">ERR link motor hold\r\n");
            return;
        }
        DBG_UART_Printf(">OK link motor hold j%lu=%lu\r\n", joint, en);
        return;
    }

    if (strcmp(argv[0], "stop") == 0) {
        if (argc < 2) {
            DBG_UART_PutString(">ERR link motor stop: need joint\r\n");
            return;
        }
        unsigned long joint = strtoul(argv[1], NULL, 0);
        if (joint >= NZ001_JOINT_COUNT || !ProtoMotor_MasterStop((uint8_t)joint)) {
            DBG_UART_PutString(">ERR link motor stop\r\n");
            return;
        }
        DBG_UART_Printf(">OK link motor stop j%lu\r\n", joint);
        return;
    }

    if (strcmp(argv[0], "mode") == 0) {
        if (argc < 2) {
            DBG_UART_PutString(">ERR link motor mode: need mode [joint]\r\n");
            return;
        }
        unsigned long mode = strtoul(argv[1], NULL, 0);
        if (mode > 2u) {
            DBG_UART_PutString(">ERR link motor mode\r\n");
            return;
        }
        if (argc >= 3) {
            unsigned long joint = strtoul(argv[2], NULL, 0);
            if (joint >= NZ001_JOINT_COUNT ||
                !ProtoMotor_MasterModeSetJoint((uint8_t)joint, (uint8_t)mode)) {
                DBG_UART_PutString(">ERR link motor mode\r\n");
                return;
            }
            DBG_UART_Printf(">OK link motor mode j%lu=%lu\r\n", joint, mode);
        } else if (!ProtoMotor_MasterModeSetGlobal((uint8_t)mode)) {
            DBG_UART_PutString(">ERR link motor mode\r\n");
        } else {
            DBG_UART_Printf(">OK link motor mode global=%lu\r\n", mode);
        }
        return;
    }

    if (strcmp(argv[0], "profile") == 0) {
        Nz001MotorProfilePayload profile;
        unsigned long mode = 0u;
        if (argc < 2) {
            DBG_UART_PutString(">ERR link motor profile: use show|set|save\r\n");
            return;
        }
        to_lower(argv[1]);
        if (strcmp(argv[1], "save") == 0) {
            if (argc >= 3) {
                mode = strtoul(argv[2], NULL, 0);
                if (mode >= NZ001_MOTOR_PROFILE_COUNT) {
                    DBG_UART_PutString(">ERR link motor profile save: mode 0..3\r\n");
                    return;
                }
                if (!ProtoMotor_MasterProfileSaveOne((uint8_t)mode)) {
                    link_print_last_error("link motor profile save");
                    return;
                }
                DBG_UART_Printf(">OK link motor profile mode%lu saved flash\r\n", mode);
                return;
            }
            if (!ProtoMotor_MasterProfileSave()) {
                link_print_last_error("link motor profile save");
                return;
            }
            DBG_UART_PutString(">OK link motor profile saved flash\r\n");
            return;
        }
        if (argc < 3) {
            DBG_UART_PutString(">ERR link motor profile: need mode 0..3\r\n");
            return;
        }
        mode = strtoul(argv[2], NULL, 0);
        if (mode >= NZ001_MOTOR_PROFILE_COUNT) {
            DBG_UART_PutString(">ERR link motor profile: mode 0..3\r\n");
            return;
        }
        if (strcmp(argv[1], "show") == 0) {
            if (!ProtoMotor_MasterFetchProfile((uint8_t)mode, 180u, &profile)) {
                link_print_last_error("link motor profile show");
                return;
            }
            link_print_profile_line(">OK link motor profile", (uint8_t)mode, &profile);
            return;
        }
        if (strcmp(argv[1], "set") == 0) {
            if (argc < 5) {
                DBG_UART_PutString(">ERR link motor profile set: need mode field value\r\n");
                return;
            }
            if (!ProtoMotor_MasterFetchProfile((uint8_t)mode, 180u, &profile)) {
                link_print_last_error("link motor profile set");
                return;
            }
            to_lower(argv[3]);
            if (!link_profile_set_field(&profile, argv[3], argv[4])) {
                DBG_UART_PutString(">ERR link motor profile set: bad field/value\r\n");
                return;
            }
            if (!ProtoMotor_MasterProfileSet((uint8_t)mode, &profile)) {
                link_print_last_error("link motor profile set");
                return;
            }
            link_print_profile_line(">OK link motor profile", (uint8_t)mode, &profile);
            return;
        }
        DBG_UART_PutString(">ERR link motor profile: use show|set|save\r\n");
        return;
    }

    if (strcmp(argv[0], "estop") == 0) {
        if (!ProtoMotor_MasterEstop(NZ001_ESTOP_MAIN_SWITCH, 0u)) {
            DBG_UART_PutString(">ERR link motor estop\r\n");
            return;
        }
        DBG_UART_PutString(">OK link motor estop\r\n");
        return;
    }

    if (strcmp(argv[0], "clear") == 0) {
        if (!ProtoMotor_MasterClearFault()) {
            link_print_last_error("link motor clear");
            return;
        }
        DBG_UART_PutString(">OK link motor clear (danger reset + related limit suspended)\r\n");
        return;
    }

    if (strcmp(argv[0], "danger") == 0) {
        if (argc < 2) {
            DBG_UART_PutString(">ERR link motor danger: use set|clear|status [joint]\r\n");
            return;
        }
        to_lower(argv[1]);
        if (strcmp(argv[1], "set") == 0) {
            unsigned long joint = (argc >= 3) ? strtoul(argv[2], NULL, 0) : 0xFFu;
            if (!ProtoMotor_MasterDangerSet(NZ001_ESTOP_DEBUG, (uint8_t)joint, 0u)) {
                DBG_UART_PutString(">ERR link motor danger set\r\n");
                return;
            }
            DBG_UART_Printf(">OK link motor danger set joint=%lu\r\n", joint);
            return;
        }
        if (strcmp(argv[1], "clear") == 0) {
            if (!ProtoMotor_MasterDangerClear()) {
                link_print_last_error("link motor danger clear");
                return;
            }
            DBG_UART_PutString(">OK link motor danger clear (related limit suspended)\r\n");
            return;
        }
        if (strcmp(argv[1], "status") == 0) {
#if DBG_CLI_DANGER_LOG
            Nz001DangerReportPayload rep;
            if (!ProtoMotor_MasterFetchDangerReport(180u, &rep)) {
                DBG_UART_PutString(">ERR link motor danger status\r\n");
                return;
            }
            link_print_danger_report(&rep);
#else
            DBG_UART_PutString(">ERR link motor danger: danger log off\r\n");
#endif
            return;
        }
        DBG_UART_PutString(">ERR link motor danger: use set|clear|status [joint]\r\n");
        return;
    }

    DBG_UART_PutString(">ERR link motor: use set|hold|stop|mode|profile|estop|clear|danger\r\n");
}
