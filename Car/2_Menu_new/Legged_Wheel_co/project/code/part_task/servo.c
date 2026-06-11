#include "part_task/servo.h"
#include "utils/data_process.h"         // constrain_float
#include "task/schedule.h"              // timer_get, TC_TIME2_CH0 (用于斜坡计时)
#include <string.h>                     // memset

// ====================================================================
//  一、全局变量
// ====================================================================

// 4 个舵机的运行时状态数组
static servo_t g_servos[SERVO_NUM];

// 当前运行模式
static servo_mode_e g_mode = SERVO_MODE_STANDBY;

// 四腿协同目标姿态
static leg_pose_target_t g_target_pose = {0};

// 舵机默认配置（所有舵机共用同一套默认值，收到实物后逐腿标定）
static const servo_config_t g_default_cfg = {
    .angle_min      = SERVO_ANGLE_MIN,
    .angle_max      = SERVO_ANGLE_MAX,
    .pulse_min_us   = SERVO_PULSE_MIN_US,
    .pulse_max_us   = SERVO_PULSE_MAX_US,
    .speed_limit_dps = SERVO_SPEED_DEFAULT,
};

// PWM 通道表（与 servo_id_e 一一对应）
static const pwm_channel_enum g_pwm_ch_map[SERVO_NUM] = {
    SERVO_FL_PWM_CH,    // SERVO_FL
    SERVO_FR_PWM_CH,    // SERVO_FR
    SERVO_RL_PWM_CH,    // SERVO_RL
    SERVO_RR_PWM_CH,    // SERVO_RR
};

// ====================================================================
//  二、内部工具函数
// ====================================================================

// 角度 → 脉宽 (us)，线性插值
static float _angle_to_pulse_us(const servo_config_t *cfg, float angle_deg)
{
    float clamped = constrain_float(angle_deg, cfg->angle_min, cfg->angle_max);
    float ratio = (clamped - cfg->angle_min) / (cfg->angle_max - cfg->angle_min);
    return cfg->pulse_min_us + ratio * (cfg->pulse_max_us - cfg->pulse_min_us);
}

// 脉宽 (us) → PWM duty 值（逐飞库：0~10000）
static uint32_t _pulse_us_to_duty(float pulse_us)
{
    // 50Hz → 周期 20000us
    float duty_f = (pulse_us / 20000.0f) * SERVO_PWM_MAX;
    if (duty_f < 0.0f) duty_f = 0.0f;
    if (duty_f > SERVO_PWM_MAX) duty_f = SERVO_PWM_MAX;
    return (uint32_t)(duty_f + 0.5f);
}

// 将舵机角度真正写入 PWM 硬件
static void _servo_apply_angle(servo_t *srv)
{
    if (!srv->enabled) {
        pwm_set_duty(srv->pwm_ch, 0);
        return;
    }
    float pulse_us = _angle_to_pulse_us(&srv->config, srv->current_angle);
    uint32_t duty = _pulse_us_to_duty(pulse_us);
    pwm_set_duty(srv->pwm_ch, duty);
}

// 斜坡更新：向目标角度步进一格
static float _ramp_step(float current, float target, float step_max)
{
    float diff = target - current;
    if (diff > step_max)   return current + step_max;
    if (diff < -step_max)  return current - step_max;
    return target;
}

// ====================================================================
//  三、驱动层实现
// ====================================================================

void servo_init(servo_id_e id)
{
    if (id >= SERVO_NUM) return;

    servo_t *srv = &g_servos[id];
    memset(srv, 0, sizeof(servo_t));

    srv->id      = id;
    srv->pwm_ch  = g_pwm_ch_map[id];
    srv->config  = g_default_cfg;
    srv->enabled = true;

    // 初始化 PWM：50Hz，先输出中位脉宽对应的 duty
    uint32_t mid_duty = _pulse_us_to_duty(
        (g_default_cfg.pulse_min_us + g_default_cfg.pulse_max_us) / 2.0f
    );
    pwm_init(srv->pwm_ch, SERVO_PWM_FREQ_HZ, mid_duty);

    // 初始角度设为中位
    float mid_angle = (g_default_cfg.angle_min + g_default_cfg.angle_max) / 2.0f;
    srv->target_angle  = mid_angle;
    srv->current_angle = mid_angle;
    srv->angle_prev    = mid_angle;
}

void servo_init_all(void)
{
    for (int i = 0; i < SERVO_NUM; i++) {
        servo_init((servo_id_e)i);
    }
}

void servo_init_with_config(servo_id_e id, const servo_config_t *cfg)
{
    if (id >= SERVO_NUM || !cfg) return;
    // 先用默认值初始化，再覆盖配置
    servo_init(id);
    g_servos[id].config = *cfg;

    // 按新配置重设中位
    float mid_angle = (cfg->angle_min + cfg->angle_max) / 2.0f;
    g_servos[id].target_angle  = mid_angle;
    g_servos[id].current_angle = mid_angle;
    g_servos[id].angle_prev    = mid_angle;

    uint32_t mid_duty = _pulse_us_to_duty(
        (cfg->pulse_min_us + cfg->pulse_max_us) / 2.0f
    );
    pwm_set_duty(g_servos[id].pwm_ch, mid_duty);
}

void servo_set_angle(servo_id_e id, float angle_deg)
{
    if (id >= SERVO_NUM) return;
    servo_t *srv = &g_servos[id];
    angle_deg = constrain_float(angle_deg, srv->config.angle_min, srv->config.angle_max);
    srv->target_angle  = angle_deg;
    srv->current_angle = angle_deg;     // 直接跳变
    _servo_apply_angle(srv);
}

void servo_set_angle_smooth(servo_id_e id, float angle_deg)
{
    if (id >= SERVO_NUM) return;
    servo_t *srv = &g_servos[id];
    srv->target_angle = constrain_float(angle_deg, srv->config.angle_min, srv->config.angle_max);
    // 实际角度由 servo_update() 通过斜坡逐步逼近
}

void servo_set_angle_speed(servo_id_e id, float angle_deg, float speed_dps)
{
    if (id >= SERVO_NUM) return;
    servo_t *srv = &g_servos[id];
    srv->target_angle = constrain_float(angle_deg, srv->config.angle_min, srv->config.angle_max);
    // 临时覆盖速度限制（只在本次移动中生效）
    srv->config.speed_limit_dps = (speed_dps > 0.0f) ? speed_dps : srv->config.speed_limit_dps;
}

float servo_get_angle(servo_id_e id)
{
    if (id >= SERVO_NUM) return 0.0f;
    return g_servos[id].current_angle;
}

void servo_enable(servo_id_e id)
{
    if (id >= SERVO_NUM) return;
    g_servos[id].enabled = true;
    _servo_apply_angle(&g_servos[id]);
}

void servo_disable(servo_id_e id)
{
    if (id >= SERVO_NUM) return;
    g_servos[id].enabled = false;
    pwm_set_duty(g_servos[id].pwm_ch, 0);
}

float servo_angle_to_pulse(servo_id_e id, float angle_deg)
{
    if (id >= SERVO_NUM) return 0.0f;
    return _angle_to_pulse_us(&g_servos[id].config, angle_deg);
}

void servo_update(void)
{
    static uint32_t last_tim = 0;
    uint32_t now = timer_get(TC_TIME2_CH0);
    float dt_us = (float)(now - last_tim);     // 微秒
    last_tim = now;

    // 限幅 dt，防止首次调用或长时间暂停导致跳变
    if (dt_us < 1.0f)   dt_us = 10000.0f;      // 默认 10ms
    if (dt_us > 50000)  dt_us = 10000.0f;      // 超过 50ms 也按 10ms

    float dt_s = dt_us * 1e-6f;

    for (int i = 0; i < SERVO_NUM; i++)
    {
        servo_t *srv = &g_servos[i];

        // ---- 斜坡计算 ----
        float speed = srv->config.speed_limit_dps;
        if (speed > 0.0f)
        {
            float step_max = speed * dt_s;      // 一帧内最大变化角度
            srv->current_angle = _ramp_step(srv->current_angle, srv->target_angle, step_max);
        }
        else
        {
            // 不限速 → 直接跳转
            srv->current_angle = srv->target_angle;
        }

        srv->current_angle = constrain_float(srv->current_angle,
                                              srv->config.angle_min,
                                              srv->config.angle_max);
        // ---- 输出 PWM ----
        _servo_apply_angle(srv);

        srv->angle_prev = srv->current_angle;
    }
}

const servo_t* servo_get_state(servo_id_e id)
{
    if (id >= SERVO_NUM) return NULL;
    return &g_servos[id];
}

// ====================================================================
//  四、关节管理层实现
// ====================================================================

/*
 * 关节运动学说明（待收结构改好后填入具体几何参数）：
 *
 *  俯视图：
 *          FL ──── FR           FL / FR = 前腿
 *           |     |             RL / RR = 后腿
 *          RL ──── RR
 *
 *  单腿结构（侧视图）：
 *       车身 ── 舵机轴
 *        |
 *       [舵机]  ← 关节角度 θ
 *        |
 *      (连杆 L)
 *        |
 *       ○ 轮毂电机
 *
 *  高度与角度换算（简化模型）：
 *    height_offset = L × sin(θ)     （近似，实际取决于连杆机构）
 *    反向解算： θ_target = asin(height_offset / L)
 *
 *  目前以下函数输出固定占位值，需根据实际机械尺寸修改。
 */


//结构改好后，替换joint_set_height() 的 // TODO 部分就行，其他代码都不用改。  
void joint_set_height(float height_mm)
{
    g_target_pose.height = height_mm;

    // TODO: 根据实际四连杆/平行四边形机构，解算四个舵机的目标角度
    // 示例（需替换）：
    //   float angle_per_leg = _height_to_angle(height_mm, LEG_LENGTH_MM);
    //   servo_set_angle_smooth(SERVO_FL, angle_per_leg);
    //   servo_set_angle_smooth(SERVO_FR, angle_per_leg);
    //   servo_set_angle_smooth(SERVO_RL, angle_per_leg);
    //   servo_set_angle_smooth(SERVO_RR, angle_per_leg);

    // 占位：所有腿统一增加角度
    float delta = height_mm * 0.5f;     // 临时系数，需标定
    for (int i = 0; i < SERVO_NUM; i++) {
        servo_t *srv = &g_servos[i];
        float base = (srv->config.angle_min + srv->config.angle_max) / 2.0f;
        servo_set_angle_smooth((servo_id_e)i, base + delta);
    }
}

void joint_set_tilt(float pitch_deg, float roll_deg)
{
    g_target_pose.pitch = pitch_deg;
    g_target_pose.roll  = roll_deg;
    // TODO: 根据实际机械结构，解算四个舵机的差动角度
    // 示例：前腿 + pitch 补偿，后腿 - pitch 补偿；左腿 + roll，右腿 - roll
    //   float fl = +(pitch_deg * K_pitch) + (roll_deg * K_roll);
    //   float fr = +(pitch_deg * K_pitch) - (roll_deg * K_roll);
    //   float rl = -(pitch_deg * K_pitch) + (roll_deg * K_roll);
    //   float rr = -(pitch_deg * K_pitch) - (roll_deg * K_roll);
    //   servo_set_angle_smooth(SERVO_FL, CENTER + fl);
    //   ... 以此类推

    // 占位：简单差动示意
    float k_p = 1.0f, k_r = 1.0f;
    float base = 90.0f;     // 中位
    servo_set_angle_smooth(SERVO_FL, base + pitch_deg * k_p + roll_deg * k_r);
    servo_set_angle_smooth(SERVO_FR, base + pitch_deg * k_p - roll_deg * k_r);
    servo_set_angle_smooth(SERVO_RL, base - pitch_deg * k_p + roll_deg * k_r);
    servo_set_angle_smooth(SERVO_RR, base - pitch_deg * k_p - roll_deg * k_r);
}

void joint_lift_leg(leg_id_e leg, float lift_deg)
{
    if (leg >= SERVO_NUM) return;
    // 在当前位置基础上增加 lift_deg
    float cur = g_servos[leg].current_angle;
    servo_set_angle_smooth(leg, cur + lift_deg);
}

void joint_lower_leg(leg_id_e leg)
{
    if (leg >= SERVO_NUM) return;
    // 回到中位
    float mid = (g_servos[leg].config.angle_min + g_servos[leg].config.angle_max) / 2.0f;
    servo_set_angle_smooth(leg, mid);
}

// ====================================================================
//  五、运动基元实现（后续想让车怎么运动都可以在这里加）
// ====================================================================

//示例：motion_stand(30)车身升高 30mm
void motion_stand(float height_mm)
{
    joint_set_height(height_mm);
}

//motion_crouch(30)车身蹲下 30mm
void motion_crouch(float height_mm)
{
    // 负高度 = 降低
    joint_set_height(-height_mm);
}

//motion_tilt_pitch(30)前倾 30度
void motion_tilt_pitch(float pitch_deg)
{
    // 保持当前 roll，只改 pitch
    joint_set_tilt(pitch_deg, g_target_pose.roll);
}

//motion_tilt_roll(-30)左倾 30度
void motion_tilt_roll(float roll_deg)
{
    joint_set_tilt(g_target_pose.pitch, roll_deg);
}
//motion_leg_up(SERVO_FL, 45)抬放左前腿
void motion_leg_up(leg_id_e leg, float angle_deg)
{
    joint_lift_leg(leg, angle_deg);
}
//motion_leg_down(SERVO_FL)放下左前腿
void motion_leg_down(leg_id_e leg)
{
    joint_lower_leg(leg);
}

// ====================================================================
//  六、模式管理实现（）
//示例：
//开机 → CALIB 回中
//切到遥控 → DRIVE 平路模式
//摄像头检测到台阶 → OBSTACLE 抬高
//跌倒或电流异常 → EMERGENCY 失能保护
// ====================================================================

void servo_mode_set(servo_mode_e mode)
{
    if (mode == g_mode) return;

    switch (mode)
    {
    case SERVO_MODE_STANDBY:
        // 锁定当前位置，停止斜坡（锁定所有舵机当前位置）
        for (int i = 0; i < SERVO_NUM; i++) {
            g_servos[i].target_angle = g_servos[i].current_angle;
        }
        break;

    case SERVO_MODE_DRIVE:
        // 切换到行驶姿态（关节锁定到固定角度）
        motion_stand(0.0f);         // 默认高度，根据实际改
        break;

    case SERVO_MODE_OBSTACLE:
        // 切换到越障姿态（抬高车身）
        motion_stand(20.0f);        // 临时值，根据实际调整
        break;

    case SERVO_MODE_CALIB:
        servo_calibrate();          //全部回中
        break;

    case SERVO_MODE_EMERGENCY:
        // 所有舵机失能
        for (int i = 0; i < SERVO_NUM; i++) {
            servo_disable((servo_id_e)i);
        }
        break;

    default:
        break;
    }

    g_mode = mode;
}

servo_mode_e servo_mode_get(void)
{
    return g_mode;
}

void servo_calibrate(void)
{
    // 所有舵机回到中位
    for (int i = 0; i < SERVO_NUM; i++)
    {
        servo_t *srv = &g_servos[i];
        float mid = (srv->config.angle_min + srv->config.angle_max) / 2.0f;
        srv->target_angle  = mid;
        srv->current_angle = mid;
        if (srv->enabled) {
            _servo_apply_angle(srv);
        }
    }
    g_mode = SERVO_MODE_CALIB;
}

void servo_emergency_stop(void)
{
    servo_mode_set(SERVO_MODE_EMERGENCY);
}

//遥控器控制舵机的方式，后续添加