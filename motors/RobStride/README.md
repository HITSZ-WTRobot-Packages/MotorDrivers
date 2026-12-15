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

与 DM 不同，灵足协议没有心跳要求：CAN 超时（本地 RS03 手册为上位机参数 `CAN_TIMEOUT` 0x200b，新版手册另有参数 `canTimeout` 0x7028）默认为 0，即不启用；设为非零时，超时后电机进入 reset 模式。因此本驱动：

- 不提供 `ping()`，取得或释放控制权时都不发送任何帧；
- 使能（类型 3）、失能（类型 4）、清故障（类型 4，Byte0 = 1）、写运行模式均由宿主显式调用，返回 `bsp::can::SendResult`；受理不等于电机已经切换状态，实际状态以 `state()` 的反馈为准；
- 类型 1、3、4、18 请求都应答一帧类型 2 反馈，类型 17 应答参数值；`isConnected()` 由这些应答以及类型 21 故障帧喂狗。不发控制指令时若也要保持在线，宿主可周期调用 `readParam()` 换取应答，或在支持的固件上开启主动上报（类型 24，周期由 EPScan_time 决定，默认 10 ms）。本地 RS03 手册没有类型 24，新版 RS03 手册注明需固件 0.3.1.41 以上；驱动不发送类型 24。

使能后，速度、位置、电流模式会沿用驱动器 RAM 中上一次的参考值；宿主应在使能前确认参考值安全。

## CAN 帧格式

使用私有 CAN 2.0 协议：Classic 扩展帧（29 位 ID）、8 字节数据区。本驱动只收发 Classic 帧；RS06 另有 CAN FD 协议固件，未覆盖。扩展 ID 为 `bit28~24 通信类型 | bit23~8 数据区 2 | bit7~0 目标地址`：

- 请求帧：bit15~8 为 `master_id`，bit7~0 为 `motor_id`；运控帧的 bit23~8 为力矩编码。
- 电机发给主机的帧：bit15~8 为 `motor_id`，bit7~0 为 `master_id`。类型 2 的 bit23~22 为模式状态、bit21~16 为故障摘要位；类型 17 应答的 bit23~16 为读取结果（00 成功，01 失败）。

| 通信类型 | 方向 | 驱动接口 |
| --- | --- | --- |
| 1 运控指令 | 主机 → 电机 | `setInternalMIT()`、MIT 模式的 `setCurrent()` |
| 2 反馈 | 电机 → 主机 | `getAngle()`、`getVelocity()`、`getTorque()`、`temperature()`、`state()`、`faultBits()` |
| 3 使能 | 主机 → 电机 | `enable()` |
| 4 停止 / 清故障 | 主机 → 电机 | `disable()`、`clearFault()` |
| 17 参数读取 | 双向 | `readParam()` 发请求，`paramReply()` 取应答 |
| 18 参数写入 | 主机 → 电机 | `writeMode()` 及速度、位置、电流模式的参考与限幅 |
| 21 故障反馈 | 电机 → 主机 | `faultCode()`、`warningCode()` |

手册另有 0 获取设备 ID、6 设机械零位、7 改 CAN_ID、22 数据保存，新版还有 23 改波特率、24 主动上报、25 改协议，驱动均不发送。其中 6、7、22、23、25 会改变电机配置或持久化参数，需要时由宿主用上位机或另行实现。

类型 1/2 数据区为大端，类型 17/18 为小端；类型 21 手册未写字节序，驱动按小端解析，**未经实板确认**。接收回调只消费 Classic 扩展数据帧、8 字节负载、`motor_id` 与 `master_id` 都与配置一致，且通信类型为 2、17、21 的帧。

`CAN_FilterInit(can, index, master_id)` 实际配置扩展 ID 掩码过滤器 `id1 = master_id`、`id2 = 0xFF`，把目标地址为该主机 ID 的扩展帧（即类型 2、17、21 等电机应答）送入 FIFO0。这三种类型的编号无法用一个掩码单独选出，所以通信类型、电机 ID 和逐帧变化的状态位都不参与掩码，由回调过滤。每条总线、每个主机 ID 配置一次即可。必须在总线启动前调用并检查返回的 `bsp::can::Status`；这会实际配置硬件过滤器，不是只校验。索引是 bxCAN bank 或 FDCAN 扩展过滤器 element，不可互换。

同一总线上若还有 MI（同为扩展帧协议）或 VESC，宿主须统筹过滤器资源，并保证各协议的 ID 不冲突。

## 故障信息

驱动保存两类故障信息：

- **类型 2 故障摘要**（`faultBits()`，见 `Fault`）：每帧反馈都会更新，6 位，依次为欠压、过流、过温、磁编码、HALL 编码（RS05/RS06 为堵转过载）、未标定。
- **类型 21 完整故障码**（`faultCode()` / `warningCode()`，见 `FaultCode` / `WarningCode`）：只在收到类型 21 帧时更新，保存原始 32 位值。

类型 21 的故障位随手册版本不同：

| 位 | 本地 RS03 手册 | RS05/RS06、新版 RS03 手册 |
| --- | --- | --- |
| bit0 | 电机过温，默认 80℃ | 电机过温，默认 145℃（英文版写 135℃） |
| bit1 / bit2 / bit3 | 驱动芯片故障 / 欠压 / 过压 | 同左 |
| bit4 / bit5 | B 相 / C 相电流采样过流 | 同左 |
| bit7 | 编码器未标定 | 同左 |
| bit8~15 | 整段为过载故障（`LegacyOverload`） | bit8 硬件识别，bit9 位置初始化，bit14 堵转过载 |
| bit16 | A 相电流采样过流 | 同左 |
| 告警 bit0 | 过温预警，默认 75℃ | 过温预警，默认 135℃ |

驱动不判断固件版本，宿主按电机实际版本解读 bit8~15。手册没有说明类型 21 何时发送，也没有说明故障清除后是否会再发全 0 帧，所以 `faultCode()` 只代表最近一次收到的类型 21 帧；判断当前是否仍有故障，应结合 `faultBits()`。`faultCode()` 与 `warningCode()` 分开读取时不保证来自同一帧。

## 参数读取

`readParam(index)` 只发送类型 17 请求，不等待应答，可在任务中周期调用。应答在 CAN ISR 中保存，宿主随后调用 `paramReply()`：

- 尚未收到任何应答时返回空；
- `index`、`ok`、`raw`、`seq` 来自同一帧，`asFloat()` / `asU8()` 按参数类型解释 `raw`；
- `seq` 每收到一帧应答加 1。宿主应先记下请求前的 `seq`，再等待 `seq` 变化且 `index` 匹配，以免把旧应答当成本次结果；超时策略由宿主决定。

手册 4.1.12 列出的 0x70xx 参数可读，例如 mechPos 0x7019、iqf 0x701A、mechVel 0x701C、VBUS 0x701F。faultSta 0x3022 等 0x30xx 观测参数能否用类型 17 读取，手册未明确，需实测；若能读到，可与类型 21 的故障码对照，确认后者的字节序。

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

和整个库的统一约定一致，连接检测只通过 `Watchdog`：收到本电机的类型 2、17 或 21 合法帧后喂狗，`isConnected()` 只读取 `Watchdog` 状态。在线不代表电机已使能或没有故障，需结合 `state()`、`faultBits()` 与 `faultCode()` 判断。
