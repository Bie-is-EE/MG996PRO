#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

/* ===================================================================
 * 心跳指示灯
 *
 * PA8 —— 空闲脚, 只在这里用。
 * 注意: PA0 是电流采样(ADC1_IN0), PA1 是母线电压(ADC2_IN1), 都不能当 LED。
 *       早先 LED_PIN 定义在 PA0 是历史遗留, 已改正。
 * =================================================================== */
#define LED_PORT          GPIOA
#define LED_PIN           GPIO_Pin_8
#define ENABLE_LED        1

/* ===================================================================
 * 编译期功能裁剪
 *
 * 两种构建:
 *   make               -> 调试版 (APP_MODE_DEBUG=1)
 *   make MODE=release  -> 正式版 (APP_MODE_DEBUG=0)
 *
 * 调试版 = 现在的开发/整定固件:
 *   - USART1: 遥测帧(主帧 19.6kHz + 目标值帧 + 参数回传帧) + `#` ASCII 命令
 *   - USART2: printf 启动日志/调试输出
 *
 * 正式版 = 最终产品固件:
 *   - USART1: Dynamixel 2.0 从站总线(独占)
 *   - USART2: 可选的精简日志
 *   - 遥测帧和 ASCII 命令全部编译掉, 释放 Flash 和 CPU
 * =================================================================== */

#ifndef APP_MODE_DEBUG
  #define APP_MODE_DEBUG   1          /* 默认调试版, 可用 -DAPP_MODE_DEBUG=0 覆盖 */
#endif

#if APP_MODE_DEBUG
  /* ---- 调试版 ---- */
  #define USE_TELEMETRY    1          /* USART1 遥测帧 */
  #define USE_ASCII_CMD    1          /* `#` 开头的文本命令 */
  #define USE_BOOT_LOG     0          /* 启动横幅(关: 为 debug 版省 FLASH) */
  #define USE_BUS_TEST     1          /* TTL 总线压测/回环 */
#else
  /* ---- 正式版 ---- */
  #define USE_TELEMETRY    0
  #define USE_ASCII_CMD    0
  #define USE_BOOT_LOG     0
  #define USE_BUS_TEST     0
#endif

#endif /* __APP_CONFIG_H */
