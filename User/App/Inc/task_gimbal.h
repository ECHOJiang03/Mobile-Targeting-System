/**
 * @file    task_gimbal.h
 * @brief   双轴打靶云台控制任务接口（前馈补偿 + 分段位置 PID + 软限位保护）
 */
#ifndef MTS_TASK_GIMBAL_H
#define MTS_TASK_GIMBAL_H

#include "cmsis_os.h"
#include "mod_k230.h"
#include "mod_stepper.h"
#include <stdbool.h>
#include <stdint.h>

/* 调度与调试参数 */
#define TASK_STEPPER_PERIOD_MS               (10U)
#define TASK_STEPPER_NO_FRAME_STOP_CYCLES    (3U)
#define TASK_STEPPER_STARTUP_ENABLE          (1U)
#define TASK_STEPPER_VOFA_ENABLE             (1U)
#define TASK_STEPPER_VOFA_TAG                ("GimbalErr")

/* 逻辑轴定义（与 K230 协议一致：1=X 轴，2=Y 轴） */
#define TASK_STEPPER_AXIS_X_ID               (1U)
#define TASK_STEPPER_AXIS_Y_ID               (2U)
#define TASK_STEPPER_ENABLE_X_AXIS           (1U)
#define TASK_STEPPER_ENABLE_Y_AXIS           (1U)
#define TASK_STEPPER_X_DRIVER_ADDR           (1U)
#define TASK_STEPPER_Y_DRIVER_ADDR           (1U)

/* 机械与速度参数（200 步 * 16 细分 = 3200 pulse/rev） */
#define TASK_STEPPER_PULSE_PER_REV           (3200U)
#define TASK_STEPPER_VEL_MAX_RPM             (50U)
#define TASK_STEPPER_POS_MAX_RPM             (300U)

/* 位置 PID 参数（输出单位：pulse/cycle） */
#define TASK_STEPPER_POS_PID_KP              (0.20f)
#define TASK_STEPPER_POS_PID_KI              (0.0012f)
#define TASK_STEPPER_POS_PID_KD              (0.00f)
#define TASK_STEPPER_POS_PID_OUT_MAX_PULSE   (200.0f)
#define TASK_STEPPER_POS_PID_INTEGRAL_MAX    (6000.0f)

/* 分段误差控制阈值 */
#define TASK_STEPPER_ERR_DEADBAND            (1)
#define TASK_STEPPER_KP_ONLY_ERR_THRESH      (10)
#define TASK_STEPPER_KP_ONLY_KP              (0.12f)

/* 直线移动打靶前馈补偿参数（基于底盘编码器差分） */
#define TASK_STEPPER_FEEDFORWARD_ENABLE      (1U)
#define TASK_STEPPER_FF_X_GAIN               (0.20f)
#define TASK_STEPPER_FF_Y_GAIN               (0.00f)
#define TASK_STEPPER_FF_MAX_PULSE            (80.0f)
#define TASK_STEPPER_FF_LPF_ALPHA            (0.70f)

/* 双轴软件限位与方向配置 */
#define TASK_STEPPER_X_LIMIT_PULSE           (800)
#define TASK_STEPPER_Y_LIMIT_PULSE           (400)
#define TASK_STEPPER_X_DIR_INVERT            (0U)
#define TASK_STEPPER_Y_DIR_INVERT            (0U)

typedef struct
{
    bool configured;
    bool k230_bound;
    bool vofa_bound;
    bool x_axis_bound;
    bool y_axis_bound;

    uint8_t chassis_mode;
    uint8_t chassis_state;

    uint8_t motor1_id;
    int16_t err_x;
    uint8_t motor2_id;
    int16_t err_y;

    int32_t x_pos_pulse;
    int32_t y_pos_pulse;
    uint32_t x_last_pulse_cmd;
    uint32_t y_last_pulse_cmd;
    uint16_t x_last_speed_cmd;
    uint16_t y_last_speed_cmd;

    uint32_t frame_update_count;
    uint32_t x_cmd_ok_count;
    uint32_t y_cmd_ok_count;
    uint32_t x_cmd_drop_count;
    uint32_t y_cmd_drop_count;
    uint32_t vofa_tx_ok_count;
    uint32_t vofa_tx_drop_count;
} task_stepper_state_t;

bool task_stepper_prepare_channels(void);
bool task_stepper_is_ready(void);
void StartStepperTask(void *argument);
const task_stepper_state_t *task_stepper_get_state(uint8_t logic_id);
bool task_stepper_send_velocity(uint8_t logic_id,
                                mod_stepper_dir_e dir,
                                uint16_t vel_rpm,
                                uint8_t acc,
                                bool sync_flag);
bool task_stepper_send_position(uint8_t logic_id,
                                mod_stepper_dir_e dir,
                                uint16_t vel_rpm,
                                uint8_t acc,
                                uint32_t pulse,
                                bool absolute_mode,
                                bool sync_flag);

#endif /* MTS_TASK_GIMBAL_H */
