# RobStride 驱动说明

本目录是 `MotorDrivers::RobStride` 包，身份与依赖见 [cpkg.toml](cpkg.toml)，依赖 `MotorDrivers::Core`、`bsp::CANDriver2`、`services::Watchdog`。全仓接入见 [根 README](../../README.md#can-接入方式)，统一能力与控制权见 [Core](../../core/README.md)。具体接口以 [robstride.hpp 的 Doxygen](robstride.hpp) 为准。

RS00 依据灵足[经典 CAN 2.0 手册（261023）](https://raw.githubusercontent.com/RobStride/Product_Information/main/产品资料/CAN2.0/RS00/RS00使用说明书261023.pdf)与[CAN FD 手册（260826）](https://raw.githubusercontent.com/RobStride/Product_Information/main/产品资料/CANFD/RS00-CANFD/RS00CANFD使用说明书260826.pdf)第 4 章，使用私有协议扩展帧。经典 CAN 选 `can_fd_brs=false`。RS03 / RS05 / RS06 仍仅覆盖 CAN FD 固件（260826）。

## 当前覆盖

| 型号 | 力矩量程 | 速度编码量程（类型 1/2） | spd_ref / limit_spd 上限 | Kp / Kd 量程 | 电流量程 |
| --- | --- | --- | --- | --- | --- |
| `RS00` | ±14 Nm | ±33 rad/s | 33 rad/s | 500 / 5 | 16 A |
| `RS03` | ±60 Nm | ±20 rad/s | 20 rad/s | 5000 / 100 | 43 A |
| `RS05` | ±5.5 Nm | ±50 rad/s | 33 rad/s | 500 / 5 | 16 A |
| `RS06` | ±36 Nm | ±50 rad/s | 50 rad/s | 5000 / 100 | 57 A |

以上是协议编码满量程和参数表上限，不是持续工作额定值或机构安全限位。角度编码窗口各型号相同，为 ±12.57 rad。RS05 的速度编码量程大于速度参数上限，速度、位置指令按后者限幅。

### 24 V 供电

按上述 RS00 手册及 [RS03](https://raw.githubusercontent.com/RobStride/Product_Information/main/产品资料/CANFD/RS03-CANFD/RS03CANFD使用说明书260826.pdf)、[RS05](https://raw.githubusercontent.com/RobStride/Product_Information/main/产品资料/CANFD/RS05-CANFD/RS05CANFD使用说明书260826.pdf)、[RS06](https://raw.githubusercontent.com/RobStride/Product_Information/main/产品资料/CANFD/RS06-CANFD/RS06CANFD使用说明书260826.pdf) 手册第 1 章，四款额定电压均为 48 V。RS00、RS03 使用范围为 24–60 V，RS05、RS06 为 15–60 V。以电机端实际母线电压为准，尤其要检查加速或多电机同时加载时的压降。

同型号、同固件改用 24 V 时保持上表量程。缩小速度编码量程会让同一 MIT 速度指令对应更大的编码偏移，也会低估反馈速度。供电降低会限制最高转速和高速可用力矩，低速力矩仍取决于能否建立所需相电流及散热条件。宿主应按实测负载限制目标速度、加速度和电流，避免长时间饱和，并检查电源与线束的电流余量。

## 模式与能力的对应关系

驱动按 `Config::mode` 判断可用能力并选择指令。电机上电默认 MIT，写入的 `run_mode` 掉电丢失。普通反馈的 `state()` 只区分复位、标定和运行，无法确认 `run_mode`。

切换模式时，宿主应在失能态调用 `writeMode()`，确认电机处理写帧后再[回读运行模式](#非阻塞读取单个参数)。只有 `modeReadResult(mode)` 返回 `ReadStatus::Success` 且 `mode == cfg.mode`，宿主才可继续使能流程。回读不会修改配置或自动拦截后续指令。

- `Mode::MIT`（运控模式，run_mode 0）
  - `defaultControlMode() == InternalMIT`
  - `supportsCurrent() == true`，`setCurrent()` 按力矩（Nm）发送 Kp = Kd = 0 的运控帧
  - `supportsInternalMIT() == true`
- `Mode::Pos`（位置模式 CSP，run_mode 5）
  - `defaultControlMode() == InternalPos`
  - `internalPositionSupportLevel() == RefAndMaxv`：`maxv` 写入 limit_spd，参考写入 loc_ref
- `Mode::Vel`（速度模式，run_mode 2）
  - `defaultControlMode() == InternalVel`
  - `internalVelocitySupportLevel() == RefAndMaxi`：`maxi` 写入 limit_cur（A），参考写入 spd_ref
- `Mode::Cur`（电流模式，run_mode 3）
  - `defaultControlMode() == ExternalPID`
  - `supportsCurrent() == true`，`setCurrent()` 按 q 轴电流（A）写入 iq_ref

速度、位置指令带限幅参数时，先发限幅帧，受理后才发参考帧；传 `kNoLimit` 则跳过限幅帧，沿用电机当前限幅。

CAN 速率、CAN_ID、主动上报等配置仍由灵足上位机完成；RAM 单个参数（通信类型 18，掉电丢失）可通过 `writeParam(index, value)`（提供 `float` / `uint8_t` / `uint16_t` / `uint32_t` 重载，避免隐式类型转换写错线格式）或 `writeMode()` 由宿主显式写入。选择控制器模式不会自动修改电机模式。两个通用控制器即使使用 `InternalMIT`，也只走外部 PID 后调用 `setCurrent()`，不发送 MIT 五元组。

## 非阻塞读取单个参数

**每次读取只发起一次，后续周期查询结果。** 运行模式 `run_mode`（`0x7005`）和其他参数共用同一个读取请求槽。

| 调用时机 | 通用参数 | 运行模式 |
| --- | --- | --- |
| 发起一次 | `readParam(index, timeout_ms)` | `readMode(timeout_ms)` |
| 请求受理后，每周期查询 | `readParamResult(index, value)` | `modeReadResult(mode)` |
| 提前中止 | `cancelParamRead(index)` | `cancelModeRead()` |

发起读取立即返回 `bsp::can::SendResult`。`Submitted`、`Queued`、`ReplacedOldest` 均表示请求已受理。`ReplacedOldest` 还表示队列挤掉了旧帧，若因此中止须取消本次读取。请求未完成或结果未取走时，再次发起读取会返回 `Busy`，原请求保留。

查询返回 `RobStrideMotor::ReadStatus`。只有 `Success` 会写入输出变量。

| 状态 | 含义及处理 |
| --- | --- |
| `Pending` | 等待匹配应答，下一周期继续查询。 |
| `Success` | 读取成功，使用返回的参数值。 |
| `Failed` | 电机返回读取错误，或驱动无法识别回读的运行模式。 |
| `Timeout` | 未在时限内收到匹配应答。 |
| `Idle` | 指定地址没有请求或结果。查错地址不会取消原请求。 |

`Success`、`Failed`、`Timeout` 只交付一次，取走后回到 `Idle`。取消读取会丢弃指定地址的请求或结果，无法撤回已提交的帧。协议没有请求序号，同一电机的参数读写须串行，避免迟到应答与重试重叠。

`timeout_ms` 传 `0` 不设超时，无应答时会一直等待，直到主动取消。非零时要求 HAL tick 正常推进，从提交发送前计时，包含排队时间。CAN 接收回调处理应答时若已达到时限，则判为超时，迟到帧不喂狗。按时收到的结果可以稍后取走。若始终没有应答，由查询调用判定超时。

按具体型号和固件手册选择可读地址及输出类型。`uint8_t`、`uint16_t` 取低 1、2 字节，`uint32_t` 取完整 4 字节原始值，`float` 按 IEEE-754 单精度解码。驱动不推断参数类型，也不转换物理单位。

## 使能与在线检测

与 DM 不同，灵足协议没有心跳要求：CAN 超时（参数 `canTimeout` 0x7028）默认为 0，即不启用；设为非零时，超时后电机进入 reset 模式。因此本驱动：

- 不提供 `ping()`，取得或释放控制权时都不发送任何帧；
- 使能（类型 3）、失能（类型 4）、清故障（类型 4，Byte0 = 1）、机械设零（类型 6）、数据保存（类型 22）均由宿主显式调用，返回 `bsp::can::SendResult`；受理不等于电机已执行；
- 类型 1、3、4、6、18、22 请求都应答一帧类型 2 反馈。需要空闲时持续更新运动反馈，可用上位机开启主动上报（类型 24，周期由 EPScan_time 决定，默认 10 ms），驱动不发送类型 24。

使能后，速度、位置、电流模式会沿用电机 RAM 中上一次的参考值；宿主应在使能前确认参考值安全。

## CAN 帧格式

扩展帧（29 位 ID）、8 字节数据区。扩展 ID 为 `bit28~24 通信类型 | bit23~8 数据区 2 | bit7~0 目标地址`：

- 请求帧：bit15~8 为 `master_id`，bit7~0 为 `motor_id`；运控帧的 bit23~8 为力矩编码。
- 电机发给主机的帧：bit15~8 为 `motor_id`，bit7~0 为 `master_id`。类型 2 的 bit23~22 为模式状态、bit21~16 为故障摘要位。

| 通信类型 | 方向 | 驱动接口 |
| --- | --- | --- |
| 1 运控指令 | 主机 → 电机 | `setInternalMIT()`、MIT 模式的 `setCurrent()` |
| 2 反馈 | 电机 → 主机 | `getAngle()`、`getVelocity()`、`getTorque()`、`temperature()`、`state()`、`faultBits()` |
| 0x18 主动上报应答 | 电机 → 主机 | 与类型 2 相同处理 |
| 3 使能 | 主机 → 电机 | `enable()` |
| 4 停止 / 清故障 | 主机 → 电机 | `disable()`、`clearFault()` |
| 6 设置机械零位 | 主机 → 电机 | `setMechanicalZero()`，Byte0 = 1，其余 7 字节为 0 |
| 17 单个参数读取 | 主机 ↔ 电机 | `readParam()` / `readParamResult()`，运行模式可用 `readMode()` / `modeReadResult()` |
| 18 单个参数写入 | 主机 → 电机 | `writeParam()`、`writeMode()`，以及速度/位置/电流模式的参考与限幅（iq_ref、spd_ref、loc_ref、limit_cur、limit_spd） |
| 21 故障反馈 | 电机 → 主机 | `faultCode()`、`warningCode()` |
| 22 数据保存 | 主机 → 电机 | `saveData()`，固定载荷 `01 02 03 04 05 06 07 08` |

手册另有 0 获取设备 ID、7 改 CAN_ID、23 改波特率、24 开关主动上报、25 改协议，驱动均不发送。这些属于电机配置，由灵足上位机完成。

类型 1/2 数据区为大端，类型 17/18 为小端；类型 21 手册未写字节序，驱动按小端解析，**未经实板确认**。接收回调只消费扩展数据帧、8 字节负载、`motor_id` 与 `master_id` 都与配置一致，且通信类型为 2、0x18、17、21 的帧；帧格式（FD / Classic）不作要求。

### 帧格式与速率（`can_fd_brs`）

与 `DMMotor` 一致，`Config::can_fd_brs` 按电机实际通信配置选择发送帧格式：

- `false`（默认）：Classic CAN 扩展数据帧，BRS 关闭，可用于 bxCAN 与 FDCAN 后端。
- `true`：CAN FD 扩展数据帧，BRS 开启（数据段切换到更高速率）。

手册说明了“CANFD 通信，类型 23 可改为 1 / 2 / 3 / 4 / 5 M”。开启 `can_fd_brs` 后要求 FDCAN 后端，以及宿主在 CubeMX 中配置 HAL1 的 FD+BRS 模式和与电机一致的仲裁段、数据段位时序；在 bxCAN 后端（`Can::SupportsFD == false`）开启 `can_fd_brs` 会在构造时触发 `Error_Handler()`，不会尝试发送 FD 帧。接收回调不限制帧格式（Classic 与 FD 均可解析）。

### 过滤器

`CAN_FilterInit(can, index, master_id)` 实际配置扩展 ID 掩码过滤器 `id1 = master_id`、`id2 = 0xFF`，把目标地址为该主机 ID 的扩展帧（即类型 2、0x18、17、21 等电机应答）送入 FIFO0。这些类型的编号无法用一个掩码单独选出，所以通信类型、电机 ID 和逐帧变化的状态位都不参与掩码，由回调过滤。每条总线、每个主机 ID 配置一次即可。必须在总线启动前调用并检查返回的 `bsp::can::Status`；这会实际配置硬件过滤器，不是只校验。`index` 是 bxCAN filter bank 或 FDCAN 扩展过滤器 element 下标，不可互换。

同一总线上若还有 MI（同为扩展帧协议）或 VESC，宿主须统筹过滤器资源，并保证各协议的 ID 不冲突。

## 故障信息

驱动保存两类故障信息：

- **类型 2 故障摘要**（`faultBits()`，见 `Fault`）：每帧反馈都会更新，6 位，依次为欠压、三相电流故障、过温、磁编码故障、堵转过载、未标定。
- **类型 21 完整故障码**（`faultCode()` / `warningCode()`，见 `FaultCode` / `WarningCode`）：只在收到类型 21 帧时更新，保存原始 32 位值。

| 位 | 类型 21 故障码含义 |
| --- | --- |
| bit0 | 电机过温，默认 145℃ |
| bit1 / bit2 / bit3 | 驱动芯片故障 / 欠压 / 过压 |
| bit4 / bit5 / bit16 | B 相 / C 相 / A 相电流采样过流 |
| bit7 | 编码器未标定 |
| bit8 / bit9 | 硬件识别故障 / 位置初始化故障 |
| bit14 | 堵转过载算法保护 |
| 告警 bit0 | 过温预警（RS03、RS05 手册写 135℃，RS06 手册写 145℃） |

手册没有说明类型 21 何时发送，也没有说明故障清除后是否会再发全 0 帧，所以 `faultCode()` 只代表最近一次收到的类型 21 帧；判断当前是否仍有故障，应结合 `faultBits()`。`faultCode()` 与 `warningCode()` 分开读取时不保证来自同一帧。

## 单位与零点

对外仍按库统一约定：角度 `deg`、速度 `rpm`、力矩 `Nm`。

- 协议角度、速度、力矩已经是电机输出轴口径，电机内置减速已含在内；`Config::reduction_rate` 只用于电机外再接的减速机构，非正值按 1 处理。
- `getAngle()`、`getVelocity()` 已折算方向与外接减速比；`getTorque()` 已按方向取符号，但仍是电机输出轴力矩，未乘外接减速比。
- `setInternalMIT()` 中 `p_ref` 用 `deg`，`v_ref` 用 `deg/s`（MIT 速度项，通常为 `p_ref` 的导数，不是 rpm），`t_ff` 用电机输出轴 `Nm`，`kp`、`kd` 为电机侧协议值。

类型 2 的角度在 ±12.57 rad 窗口内周期回绕（手册 4.2.3“类型 2 变更说明”），驱动按跨边界累计圈数展开成连续角度，要求相邻两帧之间的实际转角小于窗口半跨度（约 720°）。

### 软件设零（仅 MCU，不发 CAN 帧）

- `default_angle_zero` 是零点对应的电机展开角度（deg）；`auto_zero` 为 true 时，收到第 50 帧反馈后把当前角度设为零点。
- `resetAngle()` 把当前输出角度设为 0。位置模式的 loc_ref 与 MIT 的 `p_ref` 使用同一零点、方向和减速比换算回电机角度。
- MIT 的 `p_ref` 换算后须落在电机 ±12.57 rad 编码窗口内，软件归零不扩展该窗口；loc_ref 是浮点值，不受此窗口限制，机械工作范围由宿主约束。

### 硬件设零（改变电机机械零位）

1. 固定机构、停止控制器和周期指令，确认电机静止且**新鲜的运动反馈**为 `State::Reset`。旧固件设零后可能追向旧目标；手册说明 CSP 和运控模式支持标零，PP 模式屏蔽标零。驱动不自动切换模式、失能或使能。
2. 显式调用 `setMechanicalZero()`。从未收到运动反馈、看门狗离线或最近状态非 `Reset` 时返回 `Busy` 且不发帧；否则返回底层发送结果。参数回读也能喂狗，在线不能代替运动反馈时效检查。
3. 类型 2 应答没有专用设零确认标识。不能因发送受理或收到任意一帧反馈就认为已经设零。保持机构静止，核对电机侧位置（支持时可用 `readParam(0x7019, timeout_ms)` 回读 `mechPos`，`float`、rad），并确认已收到新坐标系的运动反馈。结果不明时不要恢复运动或盲目重发。
4. 确认后调用 `syncAfterMechanicalZero()`，仅在 MCU 清除旧多圈计数和软件零偏，按最近反馈重算 `getAngle()`。重新建立位置目标和软限位后再允许控制。若以电机零位为基准，配置 `default_angle_zero = 0`、`auto_zero = false`，避免软件再次转移零点。

### 电机数据保存（类型 22 / 0x16）

`saveData()` 请求电机保存当前所有可存储变量，不是只保存零位，也不保存 MCU 软件零偏。`setMechanicalZero()`、`writeParam()`、`writeMode()` 都不会自动触发保存。先按型号和固件核对可保存范围（RS00 手册注明此协议适用于 0.0.3.0 之后的版本），再确认待保存的值已经在电机侧生效。

与机械设零使用相同的失能检查。宿主确认新鲜的 `Reset` 反馈后显式调用一次，不要周期发送。发送受理或收到类型 2 反馈都不能证明掉电保持；需要持久化保证时，应在安全条件下重新上电并回读核验。

## 输入限幅

与 DM 一致，各指令在 MCU 侧先限幅到型号的协议量程再发送：MIT 五元组按类型 1 编码量程，iq_ref、limit_cur 按电流量程，spd_ref、limit_spd 按速度参数上限。任一输入为 NaN 或 Inf 时整帧不发。限幅只保证编码不溢出，不代表机械或热安全边界。

## 连接检测

收到本电机的类型 2、0x18、21 合法帧或成功匹配的类型 17 参数回读后喂狗。`isConnected()` 只读取 `Watchdog` 状态。参数回读不会更新运动反馈，判断使能和故障还需结合新鲜的 `state()`、`faultBits()` 与 `faultCode()`。
