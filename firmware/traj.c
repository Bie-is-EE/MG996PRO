#include "traj.h"
#include <math.h>

/* ===================================================================
 * 轨迹规划 —— 速度曲线式(带初速度)
 *
 * 每个控制周期做三件事:
 *   1. 算"从当前速度还能刹住的最大速度": v_stop = sqrt(2*A*|剩余距离|)
 *   2. 目标速度 v_des = 方向 * min(ProfileVelocity, v_stop)
 *   3. 速度按加速度上限逼近 v_des, 位置对速度积分
 *
 * 这样得到的就是梯形(或三角形)曲线, 并且:
 *   - 天然支持初速度 v0 != 0 (运动中换目标速度连续)
 *   - 天然支持中途反向
 *   - 直接给出解析的参考速度和加速度, 前馈不需要再做数值微分
 * =================================================================== */

/* 【重要】默认必须是 0 —— 代表"不做轨迹规划, 目标直接生效"。
 * 与 Dynamixel 一致: Profile Velocity(112)=0 时不限速/不插值。
 * 原来默认 20rpm 会带来两个后果:
 *   1) 上位机从没写过 Profile Velocity, 轨迹却一直在跑, 所有动作都被
 *      压到 20rpm(=120deg/s) —— 表现为"明显变慢"(26 度要 390ms);
 *   2) 写目标时走的是 ctrl_pos_goto() 而不是 ctrl_pos_set_ref(),
 *      两条路径的状态清理逻辑不同, 造成"有时快有时慢"。
 * 改成 0 后: 未设 Profile Velocity -> 直接跳变(速度只受 Velocity Limit 限制);
 *            设了 Profile Velocity -> 按设定值做梯形规划。 */
/* 默认值 = "全速 + 快加减速"。
 * 历史上这里默认 20rpm/100rpm/s, 导致所有动作被压到 20rpm(26度要 390ms),
 * 表现为"明显变慢"; 而直接把轨迹关掉(s_pv=0)又会让位置环看到阶跃参考,
 * 因为 kp/kd 是在"参考平滑"的前提下调的, 于是到位后过冲、来回抖。
 * 所以正确做法是保留轨迹(参考平滑)但把默认值放到上限附近:
 *   速度 54rpm(= Velocity Limit 上限), 加速度 1000rpm/s(约 0.05s 加到全速)。 */
/* 【默认 0 = 关闭轨迹规划】与 XL330 控制表一致:
 *   Profile Velocity(112)     默认 0
 *   Profile Acceleration(108) 默认 0
 * 语义: 0 表示不做插值, Goal Position 直接生效(速度只受 Velocity Limit 限制)。
 * 历史上这里默认 20rpm/100rpm/s, 导致上位机从未设过 Profile 时轨迹也一直在跑,
 * 所有动作被压到 20rpm(26度要 390ms), 表现为"动作明显变慢"。
 * 注意: 把 s_pv 改 0 曾一度引起到位后抖动, 但真因是 PWM Slope(62) 默认 140
 * 给位置环引入过大相位滞后(已在 1354837 修复), 与轨迹开关无关。 */
static volatile float s_pv = 0.0f;      /* Profile Velocity     [rpm]   */
static volatile float s_pa = 0.0f;      /* Profile Acceleration [rpm/s] */

/* 本次运行的锁存参数(度制) */
static float s_capV = 0.0f;             /* 峰值速度 [deg/s]   */
static float s_capA = 0.0f;             /* 加速度   [deg/s^2] */

/* 运行状态 */
static float   s_pos = 0.0f;            /* 当前参考位置 [deg] */
static float   s_gl  = 0.0f;            /* 目标位置     [deg] */
static float   s_v   = 0.0f;            /* 当前参考速度 [deg/s] */
static float   s_a   = 0.0f;            /* 当前参考加速度 [deg/s^2] */
static uint8_t s_run = 0u;

void traj_init(void)
{
    s_run = 0u;
    s_v   = 0.0f;
    s_a   = 0.0f;
    s_pos = 0.0f;
    s_gl  = 0.0f;
}

void traj_set_profile(float vel_rpm, float acc_rpm_s)
{
    /* 对应 Dynamixel X 系列的 Profile Velocity(112) / Profile Acceleration(108):
     *   Profile Velocity     = 0 -> 不使用 Profile(Step Instruction)  -> 直接跳变
     *   Profile Acceleration = 0 -> 无限加速度                        -> 矩形轮廓
     * 两者都可以是 0, 语义不同。 */
    if(vel_rpm    >= 0.0f) { s_pv = vel_rpm; }
    if(acc_rpm_s >= 0.0f) { s_pa = acc_rpm_s; }
}

float traj_vel(void) { return s_pv; }
float traj_acc(void) { return s_pa; }

/* 从 cur_pos 出发, 带上当前速度 cur_vel_deg_s, 规划到 goal_deg */
void traj_start_v(float cur_pos, float cur_vel_deg_s, float goal_deg)
{
    s_pos = cur_pos;
    s_gl  = goal_deg;
    s_v   = cur_vel_deg_s;
    s_a   = 0.0f;

    s_capV = s_pv * 6.0f;               /* rpm -> deg/s   */
    s_capA = s_pa * 6.0f;               /* rpm/s -> deg/s^2 */

    if(fabsf(goal_deg - cur_pos) < 1.0e-4f)
    {
        s_v   = 0.0f;
        s_a   = 0.0f;
        s_run = 0u;
        return;
    }

    /* ---- 轨迹开关: Profile Velocity = 0 表示不使用 Profile ---- */
    if(s_pv <= 0.0f)
    {
        s_v   = 0.0f;
        s_a   = 0.0f;
        s_run = 0u;
        return;
    }

    /* ---- Profile Acceleration = 0: 无限加速度 -> 矩形轮廓 ----
     * 用一个很大的加速度代替无穷大, 效果是"瞬间加速到峰值速度,
     * 一直匀速, 到点瞬间停" —— 正是官方文档描述的 Rectangular Profile。 */
    if(s_pa <= 0.0f) { s_capA = 1.0e6f; }

    s_run = 1u;
}

/* 兼容旧接口: 从静止启动 */
void traj_start(float start_deg, float goal_deg)
{
    traj_start_v(start_deg, 0.0f, goal_deg);
}

uint8_t traj_moving(void) { return s_run; }
void    traj_cancel(void) { s_run = 0u; s_v = 0.0f; s_a = 0.0f; }
void    traj_shift(float delta_deg)
{
    s_pos += delta_deg;
    s_gl  += delta_deg;
}

float traj_time_total(void) { return 0.0f; }   /* 保留接口 */
float traj_time_acc(void)   { return 0.0f; }
float traj_time_now(void)   { return 0.0f; }
float traj_goal(void)       { return s_gl; }

/* 解析的参考速度/加速度(前馈用, 单位 deg/s 和 deg/s^2) */
float traj_ref_vel(void) { return s_v; }
float traj_ref_acc(void) { return s_a; }

float traj_step(float dt)
{
    float d, ad, dir, v_stop, v_des, dv, dv_max;

    if(s_run == 0u) { return s_gl; }
    if(dt <= 0.0f)  { return s_pos; }

    d  = s_gl - s_pos;
    ad = fabsf(d);
    dir = (d >= 0.0f) ? 1.0f : -1.0f;

    /* 从当前速度出发, 还能在剩余距离内刹住的最大速度 */
    v_stop = sqrtf(2.0f * s_capA * ad);
    if(v_stop > s_capV) { v_stop = s_capV; }
    v_des = dir * v_stop;

    /* 速度按加速度上限逼近 v_des(这一步就是恒加速段) */
    dv    = v_des - s_v;
    dv_max = s_capA * dt;
    if(dv >  dv_max) { dv =  dv_max; }
    if(dv < -dv_max) { dv = -dv_max; }
    s_a   = dv / dt;
    s_v  += dv;

    /* 位置积分 */
    s_pos += s_v * dt;

    /* ---- 到位判定 ----
     * 两种都算到位:
     *   a) 距离和速度都足够小 (梯形/三角形的正常收尾)
     *   b) 本拍越过了目标点 (矩形轮廓: 全程保持峰值速度, 不会自己减速,
     *      必须在穿过的瞬间钉住, 否则会在目标附近来回振荡)
     * d 是本拍开始时的剩余距离, 用它的符号和积分后的新距离比较即可判穿越。 */
    {
        float d_new = s_gl - s_pos;
        if(((d > 0.0f) && (d_new < 0.0f)) || ((d < 0.0f) && (d_new > 0.0f)))
        {
            s_pos = s_gl;
            s_v   = 0.0f;
            s_a   = 0.0f;
            s_run = 0u;
            return s_pos;
        }
    }
    if((fabsf(s_gl - s_pos) < 0.05f) && (fabsf(s_v) < 8.0f))
    {
        s_pos = s_gl;
        s_v   = 0.0f;
        s_a   = 0.0f;
        s_run = 0u;
    }
    return s_pos;
}
