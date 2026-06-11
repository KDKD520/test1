#ifndef __SERVO_H
#define __SERVO_H

#include "stdint.h"
#include "stdbool.h"
#include "zf_driver_pwm.h"          // pwm_channel_enum, pwm_init, pwm_set_duty
#include "module/imu_posture.h"     // imu.pitch / roll / yaw

// ====================================================================
//  一、引脚宏定义（随便 P21_0 ~ P21_3，确认引脚后修改）
// ====================================================================
#define SERVO_FL_PWM_CH       TCPWM_CH42_P21_0    // 左前腿 (Front-Left)
#define SERVO_FR_PWM_CH       TCPWM_CH41_P21_1    // 右前腿 (Front-Right)
#define SERVO_RL_PWM_CH       TCPWM_CH40_P21_2    // 左后腿 (Rear-Left)
#define SERVO_RR_PWM_CH       TCPWM_CH39_P21_3    // 右后腿 (Rear-Right)

#define SERVO_PWM_FREQ_HZ     50                  // 舵机标准 PWM 频率 50Hz
#define SERVO_PWM_MAX         10000               // 逐飞库占空比分辨率

// ====================================================================
//  二、默认舵机参数（不知道是不是 180° 舵机，收到实物后校准）
// ====================================================================
#define SERVO_PULSE_MIN_US    500     // 0°   对应脉宽 (us)
#define SERVO_PULSE_MAX_US    2500    // 180° 对应脉宽 (us)
#define SERVO_ANGLE_MIN       0.0f    // 机械限位 - 最小角度 (°)
#define SERVO_ANGLE_MAX       180.0f  // 机械限位 - 最大角度 (°)
#define SERVO_SPEED_DEFAULT   120.0f  // 默认最大角速度 (°/s)

// ====================================================================
//  三、枚举与结构体定义
// ====================================================================

// 定义舵机 ID
typedef enum {
    SERVO_FL = 0,   // 左前关节 (Front-Left)
    SERVO_FR,       // 右前关节 (Front-Right)
    SERVO_RL,       // 左后关节 (Rear-Left)
    SERVO_RR,       // 右后关节 (Rear-Right)
    SERVO_NUM       // 舵机总数（用于数组大小）
} servo_id_e;

// 舵机硬件配置（每个舵机可单独设置）
typedef struct {
    float   angle_min;          // 机械限位 - 最小角度 (°)
    float   angle_max;          // 机械限位 - 最大角度 (°)
    float   pulse_min_us;       // 最小角度对应脉宽 (us)
    float   pulse_max_us;       // 最大角度对应脉宽 (us)
    float   speed_limit_dps;    // 角速度限制 (°/s)，≤0 时不限速
} servo_config_t;

// 舵机运行时状态
typedef struct {
    servo_id_e          id;
    pwm_channel_enum    pwm_ch;         // PWM 通道
    servo_config_t      config;         // 配置（限位、映射）
    float               target_angle;   // 目标角度 (°)
    float               current_angle;  // 当前输出角度 (°)
    float               angle_prev;     // 上一帧角度（用于斜坡）
    bool                enabled;        // true = 输出 PWM，false = 停止输出
} servo_t;

// 腿序号（给外部调用时用，与 servo_id_e 一致）
typedef servo_id_e leg_id_e;

// 四腿目标姿态（供关节管理层使用）
typedef struct {
    float height;       // 车身高度 (mm)，正数 = 升高
    float pitch;        // 俯仰角补偿 (°)，正 = 前倾
    float roll;         // 横滚角补偿 (°)，正 = 右倾
} leg_pose_target_t;

// ====================================================================
//  四、舵机运行模式（决策层状态机）
// ====================================================================
typedef enum {
    SERVO_MODE_STANDBY,         // 待机（锁定当前位置，低功耗）
    SERVO_MODE_DRIVE,           // 平地快速移动（关节锁定/固定姿态）
    SERVO_MODE_OBSTACLE,        // 越障模式（根据传感器调整关节）
    SERVO_MODE_CALIB,           // 校准模式（上电回中/找限位）
    SERVO_MODE_EMERGENCY,       // 紧急模式（切换到安全位置）
} servo_mode_e;

// ====================================================================
//  五、API 声明
// ====================================================================

/*-------------------------- 驱动层 --------------------------*/

// 初始化单个舵机：设置 PWM、加载默认配置、输出中位
void servo_init(servo_id_e id);

// 批量初始化所有 4 个舵机
void servo_init_all(void);

// 自定义配置后重新初始化
void servo_init_with_config(servo_id_e id, const servo_config_t *cfg);

// 设定目标角度（直接映射，不限速）
void servo_set_angle(servo_id_e id, float angle_deg);

// 设定目标角度（带斜坡限速，由 servo_update() 平滑执行）
void servo_set_angle_smooth(servo_id_e id, float angle_deg);

// 设定目标角度（自定义角速度限制）
void servo_set_angle_speed(servo_id_e id, float angle_deg, float speed_dps);

// 获取当前角度（实际输出角度）
float servo_get_angle(servo_id_e id);

// 使能 / 失能（失能时 PWM 输出 0）
void servo_enable(servo_id_e id);
void servo_disable(servo_id_e id);

// 角度 → 脉宽映射（线性插值）
float servo_angle_to_pulse(servo_id_e id, float angle_deg);

// 舵机周期更新函数：斜坡生成 + PWM 输出，建议在 10~20ms 周期内调用
void servo_update(void);

// 获取舵机状态指针（用于调试显示）
const servo_t* servo_get_state(servo_id_e id);

/*-------------------------- 关节管理层 --------------------------*/

// 设定车身高度（四腿同步调整），height_mm >0 升高，<0 降低
void joint_set_height(float height_mm);

// 设定车身姿态（俯仰/横滚补偿），从 IMU 或遥控器获取目标
void joint_set_tilt(float pitch_deg, float roll_deg);

// 抬单腿：leg 腿序号，lift_deg 抬起角度（相对当前位置）
void joint_lift_leg(leg_id_e leg, float lift_deg);

// 放平单腿
void joint_lower_leg(leg_id_e leg);

/*-------------------------- 运动基元 --------------------------*/

// 站立：保持固定高度
void motion_stand(float height_mm);

// 蹲下/降低
void motion_crouch(float height_mm);

// 前后倾斜（俯仰）：正 pitch = 前倾
void motion_tilt_pitch(float pitch_deg);

// 左右倾斜（横滚）：正 roll = 右倾
void motion_tilt_roll(float roll_deg);

// 单腿抬起/放下（用于越障）
void motion_leg_up(leg_id_e leg, float angle_deg);
void motion_leg_down(leg_id_e leg);

/*-------------------------- 模式管理 --------------------------*/

// 切换舵机运行模式
void servo_mode_set(servo_mode_e mode);

// 获取当前模式
servo_mode_e servo_mode_get(void);

// 上电校准：所有舵机回中位
void servo_calibrate(void);

// 急停：所有舵机失能
void servo_emergency_stop(void);

#endif
