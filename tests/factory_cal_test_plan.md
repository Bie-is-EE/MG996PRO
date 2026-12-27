# 出厂校准扩展指令（0x60）测试计划

目标：验证 MG996Pro 出厂校准指令的方向反转、电流零点、存储隔离和重启
后的生效行为。协议与存储布局见
[`docs/FACTORY_CALIBRATION.md`](../docs/FACTORY_CALIBRATION.md)。

产线操作入口是烧录上位机的第 3 个页签“出厂校准”；本页的回归脚本直接调用
同一套 `flash_ui/flash_core.py` 后端逻辑。

测试脚本：[`factory_cal_test.py`](factory_cal_test.py)

## 环境与命令

- 板卡：MG996Pro 新装 V1.0，ID=1，4 Mbps
- 固件：Release，`Firmware Version(6)=2`
- 磁铁：翻面（测试时使用 `--invert 1`）
- 供电：7.4 V；电机可自由转动
- 串口：CH343，本次为 `/dev/ttyACM0`；测试时 Dynamixel Wizard 已关闭

```bash
MG996PRO_PORT=/dev/ttyACM0 python3 tests/factory_cal_test.py \
    --invert 1 --factory-reset
```

本脚本会主动 CLEAR 再重新校准，因此必须保证校准期间电机静止。若测试前已有
有效校准，默认沿用原方向标志；磁铁翻面但尚无有效记录时必须显式传
`--invert 1`。`--factory-reset` 会额外验证 Factory Reset 后校准仍有效，并会
复位除 ID/Baud 外的 EEPROM；脚本会恢复测试前的 Operating Mode。

## 自动检查

2026-12-27 本机实测：**19 PASS / 0 FAIL / 0 SKIP**。

脚本覆盖：

- `GET_STATUS` 成功返回 6 字节并解析；
- `Backup Ready(147)` 可读；
- 未知校准子命令返回 `DATA_RANGE(4)`；
- GET 多余参数返回 `DATA_LENGTH(5)`；
- CAL 非法 flags 返回 `DATA_RANGE(4)`；
- 测试前关闭 Torque；
- Torque=1 时 CAL 返回 `ACCESS(7)`，且不改变已有记录；
- CLEAR 重启后记录无效、方向正常、电流零点恢复默认；
- CLEAR 不改变 Backup Ready；
- CAL 自动重启后记录有效，方向标志与请求一致；
- CAL 后的零点/底噪通过固件接受范围；
- CAL 不改变 Backup Ready；
- 原始编码器角度与 Present Position 的方向映射吻合；
- Torque=0 时 Present Current 接近 0（本次为 0 mA）；
- `FACTORY_RESET(0x02)` 指令成功；
- Factory Reset 后校准记录保持、Backup Ready 不变；
- Factory Reset 后恢复测试前 Operating Mode。

## 烧录上位机页面检查（本轮）

1. 页面页签顺序为：**固件升级 → 自定义寄存器 → 出厂校准 → 原始地址**；
   “出厂校准”是第 3 页。
2. `flash_ui` API 版本已升到 7；页面与后台版本握手一致。
3. 本机通过 HTTP 实测：
   - `POST /api/calibration/read` 返回 valid/invert/零点/底噪/Torque/Backup；
   - `POST /api/calibration/calibrate` 完成采集、保存、自动重启并返回新状态；
   - `POST /api/calibration/clear` 清除并自动重启；随后再次校准可恢复。
4. 页面 HTML 没有重复 ID，`tab-cal` 面板在第三个页签；内嵌 JavaScript 通过
   `node --check` 语法检查。
5. 前端交互已用 jsdom（mock 后端响应）验证：第三个页签、扫描后选择设备、
   读取状态卡片与方向复选框、静止确认门控、校准/清除请求体和按钮状态均通过；
   CSS 视觉样式仍建议在浏览器中人工确认。

本次运行的关键结果：

```text
BACKUP_READY 初始=0；CLEAR 后=0；CAL 后=0；Factory Reset 后=0
校准记录 valid=1, invert=1, zero_q4=0x8045, mag_q4=0x000A
原始角度 raw=15430, DriveMode=0, Homing=0 -> PresentPosition=238
```

方向映射核对公式：

```text
raw_cal = 16384 - raw（invert=1 时）
raw_cal = 16384 - raw_cal（DriveMode bit0=1 时）
expected = (raw_cal / 4 - HomingOffset) mod 4096
```

## 额外手工验证（本轮）

1. **电流零点读数**
   - 校准前（旧固件）`Present Current(126)=8 mA`。
   - 校准并重启后 `Present Current(126)=0 mA`；同时修正了控制环路换算中的
     固定 2 mA 零点偏置。
2. **方向修正后的实际位置环**
   - 在 Position 模式、临时 Current Limit=500 mA 下，从当前位置向正方向
     给 40 pulse（约 3.5°）目标。
   - 约 0.10 s 到达目标（277 pulse，目标 281），原始角度由 15418 变为
     15275（目标增大时原始角度减小，符合校准后的方向约定）；随后回到原位。
   - 结束恢复 Current 模式、Torque=0、原 Current Limit。
3. **OTA 持久性**
   - 首次校准后通过 TTL OTA 刷入新 Release App，OTA 后
     `GET_STATUS` 仍为 valid=1、invert=1，电流零点与底噪保持不变，
     `Backup Ready=0`。
4. **Factory Reset**
   - 单独验证 `FACTORY_RESET(0x02)` 后校准有效，`Backup Ready=0`；
     随后恢复原 Operating Mode。脚本也自动覆盖此检查。

## 未在本轮重跑的内容

`tests/ct_test.py` 的全量控制表回归（历史基线 400 PASS / 7 SKIP）本轮未在
本板重跑：其 B2 组会写入用户 Control Table Backup 并把 `Backup Ready(147)`
置 1，而本板在完成“无用户备份时校准成功”的验证后保持 `Backup Ready=0`。
新增校准功能已由本页独立回归和目标动作测试覆盖；需要全量回归时，可在允许
写入用户备份的板上运行。
