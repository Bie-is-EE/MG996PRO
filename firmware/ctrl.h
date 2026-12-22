#ifndef __CTRL_H
#define __CTRL_H

#include "ch32v20x.h"

/* 控制模式(逐步增加) */
#define CTRL_MODE_DUTY      0     /* 直接占空比控制(默认) */
#define CTRL_MODE_CURRENT   1     /* 电流闭环 */
#define CTRL_MODE_VELOCITY  2     /* 速度闭环(串级: 速度->电流) */
#define CTRL_MODE_POSITION  3     /* 位置闭环(串级: 位置->速度->电流) */

/* 电流环采样周期: 10 kHz (TIM3 40 kHz ISR / 4, 相位错开编码器拍) */
#define CTRL_DT_S           1.0e-4f

void     ctrl_init(void);

/* 模式 */
void     ctrl_set_mode(uint8_t m);
uint8_t  ctrl_mode(void);

/* 使能 */
void     ctrl_set_enable(uint8_t en);
void     ctrl_set_duty(int16_t duty_pm);
int16_t  ctrl_duty(void);   /* DUTY 模式开环占空比 -1000~1000 */
uint8_t  ctrl_enabled(void);

/* 电流环设定与参数(仅电流模式使用) */
void     ctrl_set_ref_ma(int16_t ma);
int16_t  ctrl_ref_ma(void);
void     ctrl_set_limit(uint16_t duty);      /* 输出限幅: 0..1000 */
uint16_t ctrl_limit(void);
void     ctrl_set_gains(float kp, float ki); /* kp: 占空比/mA, ki: 占空比/(mA·s) */
float    ctrl_kp(void);
float    ctrl_ki(void);
void     ctrl_set_lpf(float alpha);   /* 一阶低通系数 0.01~1.0 (1.0=不滤) */
float    ctrl_lpf(void);

/* 状态快照(供遥测/调试) */
int16_t  ctrl_out(void);       /* 最近输出(占空比) */
int16_t  ctrl_fb_ma(void);     /* 最近反馈(mA) */
int8_t   ctrl_dir(void);       /* 电流方向: +1=IN1正转, -1=IN2反转 */
int16_t  ctrl_err_ma(void);    /* 最近误差(mA) */
uint8_t  ctrl_fault(void);     /* 1=过载保护已触发 */
void     ctrl_clear_fault(void);
extern volatile int16_t g_temp_x10;  /* 主循环写入的最近温度 */
void     ctrl_set_vbus(int32_t mv);  /* 主循环写入母线电压(前馈) */
int32_t  ctrl_vbus_mv(void);
float    ctrl_kff(void);

/* ---- 扫频(闭环频率响应) ---- */
#define SWEEP_NF      10
void     ctrl_sweep_start(void);
void     ctrl_sweep_poll(void);     /* 主循环里轮询推进 */
uint8_t  ctrl_sweep_done(void);      /* 1=完成 */
uint16_t ctrl_sweep_f(uint8_t i);    /* 频率 Hz */
float    ctrl_sweep_gain(uint8_t i); /* 电流/参考 幅值比 */
float    ctrl_sweep_phase(uint8_t i);/* 相位(度, 负=滞后) */

/* ---- 速度环(2 kHz, 输出电流给定) ---- */
void     ctrl_vel_set_ref(float rpm);
float    ctrl_vel_ref(void);
void     ctrl_vel_set_gains(float kp, float ki);   /* kp: mA/rpm, ki: mA/(rpm·s) */
float    ctrl_vel_kp(void);
float    ctrl_vel_ki(void);
void     ctrl_vel_set_imax(uint16_t ma);           /* 输出电流限幅(调参上限) */
void     ctrl_set_cur_limit(uint16_t ma);          /* DXL Current Limit(38): 保护阈值 */
uint16_t ctrl_cur_limit(void);
void     ctrl_set_temp_limit(uint16_t t10);        /* DXL Temperature Limit(31) x10 */
uint16_t ctrl_temp_limit(void);
void     ctrl_set_pwm_slope(uint8_t raw);   /* PWM Slope(62) */
uint8_t  ctrl_pwm_slope(void);
void     ctrl_set_shutdown(uint8_t mask);   /* Shutdown(63): 哪些错误才停机 */
uint8_t  ctrl_shutdown(void);
void     ctrl_set_volt_limits(uint16_t vmin10, uint16_t vmax10);
uint8_t  ctrl_err_bits(void);               /* Hardware Error Status(70) 的内容 */
uint8_t  ctrl_trip_latched(void);           /* 1 = 已停机, 需 REBOOT */
void     ctrl_clear_fault(void);            /* REBOOT 用: 清锁存 */
uint16_t ctrl_vel_imax(void);
int16_t  ctrl_vel_out(void);                       /* 最近输出的电流给定(mA) */
int16_t  ctrl_pos_holdflag(void);                  /* 1 = 位置死区内 */
int16_t  ctrl_vel_integ(void);                     /* 速度环积分状态 */
int16_t  ctrl_vel_fb(void);                        /* 最近反馈(rpm x10) */
void     ctrl_vel_step(int16_t omega_rpm_x10);     /* 2 kHz 调用 */

/* 速度环扫频 */
#define VSW_NF 8
void     ctrl_vsweep_start(void);
void     ctrl_vsweep_set_bias(float rpm);   /* 扫频偏置转速, 避开齿隙 */
float    ctrl_vsweep_bias(void);
void     ctrl_vsweep_poll(void);
uint8_t  ctrl_vsweep_done(void);
uint16_t ctrl_vsw_f(uint8_t i);
float    ctrl_vsw_gain(uint8_t i);
float    ctrl_vsw_phase(uint8_t i);

/* ---- 位置环(1 kHz, 输出速度给定) ---- */
void     ctrl_pos_set_ref(float deg);        /* 目标角度(度) */
void     ctrl_pos_set_multiturn(uint8_t on);
void     ctrl_pos_shift_ref(float d_deg);
extern volatile uint8_t g_dxl_ext_pos;   /* 0=单圈反馈 1=多圈反馈 */
extern volatile uint8_t g_drive_dir;     /* 1 = Drive Mode 方向反转 */ /* 1=多圈(误差不折 ±180°) */
float    ctrl_pos_ref(void);

/* ---- 轨迹规划(对应 XL330 Goal Position + Profile Velocity/Acceleration) ---- */
void     ctrl_pos_goto(float deg);                   /* 轨迹规划到目标角度 */
void     ctrl_pos_prof(float v_rpm, float a_rpm_s);  /* 轨迹参数: 峰值转速 / 加速度 */
float    ctrl_pos_prof_vel(void);
float    ctrl_pos_prof_acc(void);
uint8_t  ctrl_pos_moving(void);
float    ctrl_pos_traj_vel(void);
float    ctrl_pos_traj_pos(void);                      /* 1 = 运动中 */
void     ctrl_pos_set_gains(float kp, float ki, float kd);  /* rpm/deg, rpm/(deg·s), rpm/(deg/s) */
void     ctrl_pos_set_ff(float kv, float ka);               /* 速度前馈, 加速度前馈 */
void     ctrl_pos_set_vmax(uint16_t rpm);    /* 输出速度限幅 */
float    ctrl_pos_kp(void); float ctrl_pos_ki(void); float ctrl_pos_kd(void);
float    ctrl_pos_kv(void); float ctrl_pos_ka(void);
uint16_t ctrl_pos_vmax(void);
uint16_t ctrl_pos_db(void);    /* 死区半宽 0.01度 */
uint8_t  ctrl_pos_db_enabled(void);         /* 1=启用死区/预紧 */
int16_t  ctrl_pos_hold(void);  /* 预紧电流 mA */
uint8_t  ctrl_pos_hdir(void);  /* 预紧方向 */
float    ctrl_pos_dbg(void);   /* 死区内P增益 */
float    ctrl_pos_ddg(void);   /* 死区内D增益 */
float    ctrl_pos_hyst(void);  /* 死区迟滞 */
float    ctrl_pos_ilim(void);  /* 积分限幅比例 */
/* 电流环/速度环 getter 已存在 */
float    ctrl_vel_kp(void); float ctrl_vel_ki(void); uint16_t ctrl_vel_imax(void);
float    ctrl_kp(void); float ctrl_ki(void);
int16_t  ctrl_pos_out(void);                 /* 最近输出的速度给定(rpm) */
float    ctrl_pos_fb(void);                  /* 最近角度反馈(度) */
void     ctrl_pos_step(float theta_deg);     /* 1 kHz 调用 */
/* 死区与附加参数 */
void     ctrl_pos_set_db(uint16_t x100);      /* 死区半宽, 单位 0.01 度 */
void     ctrl_pos_set_db_enabled(uint8_t en);  /* 死区/预紧总开关 */
void     ctrl_pos_set_ilim(float frac);       /* 位置环积分限幅占 PVMAX 比例 */
void     ctrl_vel_set_ilim(float frac);       /* 速度环积分限幅占 VIMAX 比例 */
void     ctrl_cur_set_ilim(float frac);       /* 电流环积分限幅占输出限幅比例 */
float    ctrl_vel_ilim(void);
float    ctrl_cur_ilim(void);
void     ctrl_pos_set_hold(int16_t ma);       /* 死区内预紧电流 mA */
void     ctrl_pos_set_hdir(uint8_t d);        /* 预紧方向: 0跟随误差 1固定正 2固定负 */
void     ctrl_pos_set_dbg(float g);           /* 死区内 P 增益倍数 */
void     ctrl_pos_set_ddg(float g);           /* 死区内 D 增益倍数 */
void     ctrl_pos_set_hyst(float h);
void     ctrl_pos_set_dbilim(int16_t ma);   /* 过渡带电流限值 mA, 0=不限 */
void     ctrl_pos_set_dbband(float d);
void     ctrl_pos_set_vgate(int16_t rpm);
void     ctrl_pos_set_igate(int16_t ma);    /* 进死区要求电流小于此值 mA, 0=不限 */
void     ctrl_pos_set_ighyst(int16_t ma);   /* 电流门限迟滞 mA */
int16_t  ctrl_pos_igate(void);
int16_t  ctrl_pos_ighyst(void);
void     ctrl_pos_set_ramp(float d);       /* 边界限流斜坡宽度(度), 0=不限 */
int16_t  ctrl_pos_vgate(void);      /* 过渡带宽度(超出死区部分, 度) */
int16_t  ctrl_pos_dbilim(void);
float    ctrl_pos_dbband(void);          /* 死区退出迟滞(度) */
int16_t  ctrl_pos_hold_out(void);
uint8_t  ctrl_pos_in_db(void);

/* 位置环扫频 */
#define PSW_NF 8
void     ctrl_psweep_start(void);
void     ctrl_psweep_poll(void);
uint8_t  ctrl_psweep_done(void);
uint16_t ctrl_psw_f10(uint8_t i);
float    ctrl_psw_gain(uint8_t i);
float    ctrl_psw_phase(uint8_t i);

/* 在 10 kHz 电流环中断里调用 */
void     ctrl_step(void);

#endif
