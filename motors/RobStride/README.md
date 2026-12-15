# RobStride 驱动说明

本目录是 `MotorDrivers::RobStride` 包，身份与依赖见 [cpkg.toml](cpkg.toml)，依赖 `MotorDrivers::Core`、`bsp::CANDriver2`、`services::Watchdog`。全仓接入见 [根 README](../../README.md#can-接入方式)，统一能力与控制权见 [Core](../../core/README.md)。具体接口以 [robstride.hpp 的 Doxygen](robstride.hpp) 为准。

## 当前覆盖

| 型号 | 力矩量程 | 速度量程 | Kp / Kd 量程 | 电流量程 | CSP 的 run_mode |
| --- | --- | --- | --- | --- | --- |
| `RS03` | ±60 Nm | ±20 rad/s | 5000 / 100 | 43 A | 1 |
| `RS05` | ±5.5 Nm | ±50 rad/s | 500 / 5 | 11 A | 5 |
| `RS06` | ±36 Nm | ±50 rad/s | 5000 / 100 | 57 A | 5 |

以上是协议编码满量程，不是持续工作额定值或机构安全限位。角度编码窗口各型号相同，为 ±4π rad（±720°）。

## 模式与能力的对应关系

`Config::mode` 必须与驱动器参数 run_mode 一致，能力接口随模式变化；模式不符的指令不发送。

- `Mode::MIT`（运控模式）
  - `defaultControlMode() == InternalMIT`
  - `supportsCurrent() == true`，`setCurrent()` 按力矩（Nm）发送 Kp = Kd = 0 的运控帧
  - `supportsInternalMIT() == true`
- `Mode::Pos`（位置模式 CSP）
  - `defaultControlMode() == InternalPos`
  - `internalPositionSupportLevel() == RefAndMaxv`：`maxv` 写入 limit_spd，参考写入 loc_ref
- `Mode::Vel`（速度模式）
  - `defaultControlMode() == InternalVel`
  - `internalVelocitySupportLevel() == RefAndMaxi`：`maxi` 写入 limit_cur（A），参考写入 spd_ref
- `Mode::Cur`（电流模式）
  - `defaultControlMode() == ExternalPID`
  - `supportsCurrent() == true`，`setCurrent()` 按 q 轴电流（A）写入 iq_ref

速度、位置指令带限幅参数时，先发限幅帧，受理后才发参考帧；传 `kNoLimit` 则跳过限幅帧，沿用驱动器当前限幅。

`writeMode()` 把 `Config::mode` 写入 run_mode（RAM 生效、掉电丢失，不保存）。手册要求运行中不可切换控制方式，只能在停机时由宿主调用；选择控制器模式不会自动修改驱动器模式。两个通用控制器即使使用 `InternalMIT`，也只走外部 PID 后调用 `setCurrent()`，不发送 MIT 五元组。

## 使能与在线检测

与 DM 不同，灵足协议没有心跳要求：`CAN_TIMEOUT`（0x7028）默认为 0，即不启用通信超时；设为非零时，超时后电机进入 reset 模式。因此本驱动：

- 不提供 `ping()`，取得或释放控制权时都不发送任何帧；
- 使能（类型 3）、失能（类型 4）、清故障（类型 4，Byte0 = 1）、写运行模式均由宿主显式调用，返回 `bsp::can::SendResult`；受理不等于电机已经切换状态，实际状态以 `state()` 的反馈为准；
- 每条请求帧电机都会回一帧类型 2 反馈，`isConnected()` 由此喂狗。若需要在不发指令时也保持在线，应由宿主开启电机主动上报（类型 24，周期由 EPScan_time 决定，默认 10 ms），驱动不自动开启。

使能后，速度、位置、电流模式会沿用驱动器 RAM 中上一次的参考值；宿主应在使能前确认参考值安全。

## CAN 帧格式

使用私有 CAN 2.0 协议：Classic 扩展帧（29 位 ID）、8 字节数据区。本驱动只收发 Classic 帧；RS06 另有 CAN FD 协议固件，未覆盖。扩展 ID 为 `bit28~24 通信类型 | bit23~8 数据区 2 | bit7~0 目标地址`：

- 请求帧：bit15~8 为 `master_id`，bit7~0 为 `motor_id`；运控帧的 bit23~8 为力矩编码。
- 反馈帧（类型 2）：bit23~22 为模式状态，bit21~16 为故障位，bit15~8 为 `motor_id`，bit7~0 为 `master_id`。

类型 1/2 数据区为大端，类型 18 参数写入为小端。接收回调只消费 Classic 扩展数据帧、8 字节负载、类型 2，且 `motor_id` 与 `master_id` 都与配置一致的反馈。

`CAN_FilterInit(can, index, master_id)` 实际配置扩展 ID 掩码过滤器 `id1 = (0x02 << 24) | master_id`、`id2 = (0x1F << 24) | 0xFF`，把该主机 ID 下所有电机的反馈送入 FIFO0。反馈 ID 的故障、状态位逐帧变化，电机 ID 由回调区分，所以都不参与掩码。每条总线、每个主机 ID 配置一次即可。必须在总线启动前调用并检查返回的 `bsp::can::Status`；这会实际配置硬件过滤器，不是只校验。索引是 bxCAN bank 或 FDCAN 扩展过滤器 element，不可互换。

同一总线上若还有 MI（同为扩展帧协议）或 VESC，宿主须统筹过滤器资源，并保证各协议的 ID 不冲突。

## 单位与零点

对外仍按库统一约定：角度 `deg`、速度 `rpm`、力矩 `Nm`。

- 协议角度、速度、力矩已经是电机输出轴口径，电机内置减速已含在内；`Config::reduction_rate` 只用于电机外再接的减速机构，非正值按 1 处理。
- `getAngle()`、`getVelocity()` 已折算方向与外接减速比；`getTorque()` 已按方向取符号，但仍是电机输出轴力矩，未乘外接减速比。
- `setInternalMIT()` 中 `p_ref` 用 `deg`，`v_ref` 用 `deg/s`（MIT 速度项，通常为 `p_ref` 的导数，不是 rpm），`t_ff` 用电机输出轴 `Nm`，`kp`、`kd` 为电机侧协议值。

类型 2 的角度在 ±720° 窗口内周期回绕（手册 4.2.3），驱动按跨边界累计圈数展开成连续角度，要求相邻两帧之间的实际转角小于 720°。

零点是软件零位，不下发硬件设零（类型 6），也不改写电机内部零位：

- `default_angle_zero` 是零点对应的电机展开角度（deg）；`auto_zero` 为 true 时，收到第 50 帧反馈后把当前角度设为零点。
- `resetAngle()` 把当前输出角度设为 0。位置模式的 loc_ref 与 MIT 的 `p_ref` 使用同一零点、方向和减速比换算回电机角度。
- MIT 的 `p_ref` 换算后须落在电机 ±4π rad 编码窗口内，软件归零不扩展该窗口；loc_ref 是浮点值，不受此窗口限制，机械工作范围由宿主约束。

## 输入限幅

与 DM 一致，各指令在 MCU 侧先限幅到型号的协议量程再发送：MIT 五元组、iq_ref、spd_ref、limit_cur、limit_spd。任一输入为 NaN 或 Inf 时整帧不发。限幅只保证编码不溢出，不代表机械或热安全边界。

## 连接检测

和整个库的统一约定一致，连接检测只通过 `Watchdog`：成功解析本电机的反馈后喂狗，`isConnected()` 只读取 `Watchdog` 状态。在线不代表电机已使能或没有故障，需结合 `state()` 与 `faultBits()` 判断。
