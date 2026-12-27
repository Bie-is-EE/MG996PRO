#ifndef __TRAJ_H
#define __TRAJ_H

#include "ch32v20x.h"

/* ===================================================================
 * 轨迹规划(梯形速度曲线), 参照 Dynamixel X 系列(XL330)的实现方式
 *
 * XL330 控制表对应关系:
 *   寄存器 108  Profile Acceleration  单位 214.577 rev/min^2
 *   寄存器 112  Profile Velocity      单位 0.229 rev/min
 *   寄存器 116  Goal Position         单位 0.088 deg
 *   寄存器 122  Moving                0=到位 1=运动中
 *
 * 本模块内部用工程单位(rpm / rpm每秒 / 度), 与寄存器换算放在
 * Dynamixel 协议层做:
 *   raw_vel = rpm / 0.229
 *   raw_acc = (rpm_per_s * 60) / 214.577
 *   raw_pos = deg * 4096 / 360
 *
 * 曲线形状:
 *   |<-- ta -->|<---- tc ---->|<-- ta -->|
 *   加速        匀速            减速
 *   若距离太短(三角形), 没有匀速段, 加速到峰值后立刻减速
 * =================================================================== */

void     traj_init(void);

/* 参数(工程单位): vel = rpm, acc = rpm/s */
void     traj_set_profile(float vel_rpm, float acc_rpm_s);
float    traj_vel(void);
float    traj_acc(void);

/* 从 start_deg 规划到 goal_deg, 立刻生效(速度从 0 开始) */
void     traj_start(float start_deg, float goal_deg);

/* 带初速度启动: 运动中换目标时传入当前参考速度, 保证速度连续。
 * cur_vel_deg_s 是当前参考速度(deg/s), 可为负(反向)。 */
void     traj_start_v(float cur_pos, float cur_vel_deg_s, float goal_deg);

/* 解析的参考速度和加速度(前馈用), 单位 deg/s 和 deg/s^2 */
float    traj_ref_vel(void);
float    traj_ref_acc(void);

/* 每个控制周期调用一次, dt 单位秒; 返回本拍的参考位置(度) */
float    traj_step(float dt);

/* 1 = 轨迹还没走完; 0 = 已到位 */
uint8_t  traj_moving(void);

/* 取消轨迹, 下次 traj_step 直接返回目标位置 */
void     traj_cancel(void);

/* 位置坐标重基准时, 把轨迹规划器自己的当前位置与目标一起平移。
 * 只平移位置环参考会留下规划器目标在旧坐标/旧圈数里。 */
void     traj_shift(float delta_deg);

/* 规划信息(调试用) */
float    traj_time_total(void);
float    traj_time_acc(void);
float    traj_time_now(void);
float    traj_goal(void);

#endif
