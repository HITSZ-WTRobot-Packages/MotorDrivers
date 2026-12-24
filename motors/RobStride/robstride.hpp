/**
 * @file    robstride.hpp
 * @date    2026-12-16
 * @author  Wleaf 水水水
 * @brief   灵足 RobStride CAN FD 关节电机驱动
 */
#pragma once
#include "can_driver.hpp"
#include "motor_if.hpp"
#include "watchdog.hpp"

#include <atomic>
#include <cstdint>

namespace motors
{

/**
 * @brief 灵足（RobStride）CAN FD 关节电机驱动对象
 *
 * RS00 支持 CAN 2.0（261023）及 CAN FD（260826），RS03/05/06 按 CAN FD 手册（260826）。
 * 帧为扩展帧（29 位 ID），8 字节数据区；扩展 ID 布局为
 * bit28~24 通信类型 | bit23~8 数据区 2 | bit7~0 目标地址。发送帧格式由 `Config::can_fd_brs`
 * 选择（Classic CAN 或 CAN FD + BRS）；仅当开启 `can_fd_brs` 而后端不支持 FD 时构造触发
 * `Error_Handler()`。
 *
 * 驱动支持四种电机运行模式：
 * - MIT（运控模式，通信类型 1 五元组）
 * - 内部位置（CSP，参数 loc_ref + limit_spd）
 * - 内部速度（参数 spd_ref + limit_cur）
 * - 电流（参数 iq_ref）
 *
 * 协议角度 / 速度 / 力矩均为电机输出轴口径，电机内部减速已含在反馈中；`reduction_rate`
 * 只用于电机之外再接的减速机构。
 *
 * `resetAngle()` 只改 MCU 软件零点，`setMechanicalZero()` 才向电机请求设置机械零位。
 * 其他电机配置（CAN 速率、CAN_ID、主动上报等）由灵足上位机完成；RAM 运行参数
 * （如 `run_mode`、`limit_cur`、`limit_spd` 等，通信类型 18，掉电丢失）可通过 `writeParam()` /
 * `writeMode()` 由宿主显式写入。
 * 使能、失能、清故障及电机数据保存（`saveData()`）由宿主显式调用。
 *
 * 接收类型 2 反馈、类型 24 主动上报（0x18，格式同类型 2）、类型 21 故障反馈，
 * 以及 `readParam()` / `readMode()` 请求的类型 17 参数应答。
 *
 * 反馈通过 `bsp::can::Can` 的成员回调接收：构造时即向 `cfg.can` 注册 `on_can`，因此本对象
 * 必须在 `Can::start()` 之前构造，并存活到该总线不再使用（can_driver2 没有注销接口）。
 * 对象禁止复制与移动，避免回调借用旧地址。
 */
class RobStrideMotor : public IMotor
{
public:
    /**
     * @brief 已封装的灵足电机型号
     */
    enum class Type
    {
        RS03, ///< 力矩 ±60 Nm，速度 ±20 rad/s，电流 ±43 A
        RS05, ///< 力矩 ±5.5 Nm，速度编码 ±50 rad/s（指令 ±33 rad/s），电流 ±16 A
        RS06, ///< 力矩 ±36 Nm，速度 ±50 rad/s，电流 ±57 A
        RS00, ///< 力矩 ±14 Nm，速度 ±33 rad/s，电流参数 ±16 A

        MotorTypeCount, ///< 类型计数，占位用
    };
    /**
     * @brief 电机运行模式
     *
     * 这里不是 MCU 侧控制器模式，而是电机 run_mode 的取值；非 MIT 模式上电后须与电机
     * 实际 run_mode 一致，可在使能前由宿主调用 `writeMode()` 写入（RAM 生效，掉电丢失）。
     */
    enum class Mode : uint8_t
    {
        MIT = 0, ///< 运控模式（run_mode 0）
        Vel = 2, ///< 速度模式（run_mode 2）
        Cur = 3, ///< 电流模式（run_mode 3）
        Pos = 5, ///< 位置模式 CSP（run_mode 5）
    };
    /// 非阻塞参数回读状态
    enum class ReadStatus : uint16_t
    {
        Idle,    ///< 当前未处于读参数状态
        Pending, ///< 发送请求被受理后等待电机应答
        Success, ///< 读取参数成功
        Failed,  ///< 电机返回读取错误
        Timeout, ///< 截止时尚无匹配的应答
    };
    /**
     * @brief 驱动器模式状态（反馈帧 ID bit22~23）
     */
    enum class State : uint8_t
    {
        Reset = 0, ///< 复位（含失能）
        Cali  = 1, ///< 标定
        Motor = 2, ///< 运行
    };
    /**
     * @brief 类型 2 反馈帧携带的故障摘要位（ID bit16~21，置 1 表示存在该故障）
     *
     * 完整故障码见类型 21 故障反馈帧，即 `faultCode()` 与 FaultCode。
     */
    enum Fault : uint8_t
    {
        UnderVoltage  = 1U << 0, ///< 欠压
        PhaseCurrent  = 1U << 1, ///< 三相电流故障
        OverTemp      = 1U << 2, ///< 过温
        MagEncoder    = 1U << 3, ///< 磁编码故障
        StallOverload = 1U << 4, ///< 堵转过载
        Uncalibrated  = 1U << 5, ///< 未标定
    };
    /**
     * @brief 类型 21 故障反馈帧的故障码位（Byte0~3，非 0 表示有故障）
     */
    struct FaultCode
    {
        enum : uint32_t
        {
            MotorOverTemp       = 1U << 0,  ///< 电机过温，默认 145 ℃
            DriverChip          = 1U << 1,  ///< 驱动芯片故障
            UnderVoltage        = 1U << 2,  ///< 欠压
            OverVoltage         = 1U << 3,  ///< 过压
            PhaseBOverCurrent   = 1U << 4,  ///< B 相电流采样过流
            PhaseCOverCurrent   = 1U << 5,  ///< C 相电流采样过流
            EncoderUncalibrated = 1U << 7,  ///< 编码器未标定
            HardwareId          = 1U << 8,  ///< 硬件识别故障
            PositionInit        = 1U << 9,  ///< 位置初始化故障
            StallOverload       = 1U << 14, ///< 堵转过载算法保护
            PhaseAOverCurrent   = 1U << 16, ///< A 相电流采样过流
        };
    };
    /**
     * @brief 类型 21 故障反馈帧的告警码位（Byte4~7）
     */
    struct WarningCode
    {
        enum : uint32_t
        {
            MotorOverTemp = 1U << 0, ///< 电机过温预警（手册各型号写 135 ℃ 或 145 ℃）
        };
    };

    /**
     * @brief 灵足电机配置
     */
    struct Config
    {
        bsp::can::Can& can;       ///< 所在 CAN 总线（借用，须比本对象长寿；开启 can_fd_brs 时须为 FDCAN 后端）
        uint8_t        master_id; ///< 主机 CAN_ID（请求帧 bit15~8、反馈帧 bit7~0）
        uint8_t        motor_id;  ///< 电机 CAN_ID（请求帧 bit7~0、反馈帧 bit15~8）
        Type           type;      ///< 电机型号
        Mode           mode;      ///< 运行模式，须与电机 run_mode 一致（可调用 writeMode() 写入）

        float default_angle_zero = 0; ///< MCU 软件零点对应的电机展开角度（deg），不写入电机

        bool  auto_zero      = false; ///< 收到第 50 帧运动反馈时调用 resetAngle()，仅软件设零
        bool  reverse        = false; ///< 是否反转输出方向
        float reduction_rate = 1.0f;  ///< 外接减速比（不含电机内置减速）；非有限、非正或
                                      ///< 倒数溢出时按 1.0 处理
        bool  can_fd_brs     = false; ///< true：CAN FD + BRS；false：Classic CAN，须匹配电机通信配置
    };

    explicit RobStrideMotor(const Config& cfg);
    /// 析构不注销 CAN 回调（can_driver2 无 unregister），对象须存活至总线不再使用。
    ~RobStrideMotor() override = default;

    RobStrideMotor(const RobStrideMotor&)            = delete;
    RobStrideMotor& operator=(const RobStrideMotor&) = delete;
    RobStrideMotor(RobStrideMotor&&)                 = delete;
    RobStrideMotor& operator=(RobStrideMotor&&)      = delete;

    /**
     * @brief 获取输出轴角度
     * @return 角度，单位 deg（含软件零点、方向与外接减速比）
     */
    [[nodiscard]] float getAngle() const override { return abs_angle_; }
    /**
     * @brief 获取输出轴角速度
     * @return 速度，单位 rpm
     */
    [[nodiscard]] float getVelocity() const override { return velocity_; }
    /**
     * @brief 获取反馈力矩
     * @return 电机输出轴力矩，单位 Nm（已按方向取符号，未乘外接减速比）
     */
    [[nodiscard]] float getTorque() const { return sign_ * feedback_.torque; }
    /**
     * @brief 获取电机温度
     * @return 温度，单位 ℃
     */
    [[nodiscard]] float temperature() const { return feedback_.temperature; }
    /**
     * @brief 软件设零：把当前展开角度记为 MCU 零点，getAngle() 立即返回 0。
     * 保留多圈计数；不发 CAN 帧，不改变电机机械零位。需要硬件设零时用 setMechanicalZero()。
     */
    void resetAngle() override;
    /**
     * @brief 硬件设零后的软件同步：丢弃旧回绕圈数和软件偏置，按最新电机反馈重算输出角度。
     * @pre 宿主已确认机械设零生效，且收到了新坐标系下的运动反馈，电机仍处于静止失能状态。
     * 不发 CAN 帧，不负责确认设零，也不把非零反馈强制改成 0。
     */
    void syncAfterMechanicalZero();

    [[nodiscard]] controllers::ControlMode defaultControlMode() const override
    {
        switch (cfg_.mode)
        {
        case Mode::MIT:
            return controllers::ControlMode::InternalMIT;
        case Mode::Pos:
            return controllers::ControlMode::InternalPos;
        case Mode::Vel:
            return controllers::ControlMode::InternalVel;
        default:
            return controllers::ControlMode::ExternalPID;
        }
    }

    /**
     * @brief 解码一帧灵足反馈（类型 2 或类型 24 主动上报）
     * @param data 8 字节数据区
     * @param fault_bits 反馈 ID bit16~21，见 Fault
     * @param state 反馈 ID bit22~23
     */
    void decode(const uint8_t data[8], uint8_t fault_bits, State state);

    [[nodiscard]] bool isConnected() const override { return watchdog_.isFed(); }

    [[nodiscard]] bool supportsCurrent() const override
    {
        return cfg_.mode == Mode::MIT || cfg_.mode == Mode::Cur;
    }
    /**
     * @brief 低层输出接口
     *
     * 入参语义随模式不同：
     * - MIT 模式：力矩，单位 Nm，按 Kp = Kd = 0 的运控帧发送
     * - 电流模式：q 轴电流，单位 A，写入参数 iq_ref
     *
     * 超出型号量程时限幅后发送；非有限值或模式不符时不发送。
     */
    void setCurrent(float current) override;

    [[nodiscard]] InternalVelocitySupportLevel internalVelocitySupportLevel() const override
    {
        return cfg_.mode == Mode::Vel ? InternalVelocitySupportLevel::RefAndMaxi
                                      : InternalVelocitySupportLevel::NotSupported;
    }
    /**
     * @brief 发送内部速度参考（仅速度模式）
     *
     * `rpm` 为输出轴转速，驱动内部换算成协议要求的电机 rad/s 写入 spd_ref。
     * `maxi` 单位 A，写入 limit_cur；传 kNoLimit 时跳过限幅帧，保留电机当前限幅。
     * 带限幅时先发 limit_cur 帧，受理后才发 spd_ref。超出量程时限幅后发送。
     */
    void setInternalVelocity(float rpm, float maxi) override;

    [[nodiscard]] InternalPositionSupportLevel internalPositionSupportLevel() const override
    {
        return cfg_.mode == Mode::Pos ? InternalPositionSupportLevel::RefAndMaxv
                                      : InternalPositionSupportLevel::NotSupported;
    }
    /**
     * @brief 发送内部位置参考（仅位置模式 CSP）
     *
     * `pos` 为输出轴角度，单位 deg，经软件零点、方向与外接减速比换算成电机 rad 写入 loc_ref；
     * loc_ref 是浮点值，不受 MIT 编码窗口限制，机械工作范围由宿主约束。
     * `maxv` 单位 rpm，写入 limit_spd；传 kNoLimit 时跳过限幅帧。带限幅时先发 limit_spd 帧，
     * 受理后才发 loc_ref。
     */
    void setInternalPosition(float pos, float maxv) override;

    [[nodiscard]] bool supportsInternalMIT() const override { return cfg_.mode == Mode::MIT; }
    /**
     * @brief 发送 MIT 控制指令（仅 MIT 模式）
     *
     * 当前实现约定：
     * - `p_ref` 使用输出轴 deg，经软件零点与方向换算后须落在电机 ±12.57 rad 编码窗口内
     * - `v_ref` 使用输出轴 deg/s，是 MIT 五元组的速度项（通常为 `p_ref` 的导数），不是 rpm
     * - `t_ff` 使用电机输出轴 Nm
     * - `kp`、`kd` 为电机侧协议值，量程随型号而定
     *
     * 各量超出协议量程时限幅后发送；任一量非有限时不发送。deg→rad 换算用 double 中间
     * 类型，有限超量程输入不会因 float 中间溢出被整帧丢弃。
     */
    void setInternalMIT(float t_ff, float p_ref, float v_ref, float kp, float kd) override;

    /**
     * @brief 初始化灵足反馈的 CAN 滤波器
     *
     * 配置扩展 ID 掩码 `id1 = master_id`、`id2 = 0xFF`，把目标地址（bit7~0）为该主机 ID 的
     * 扩展帧送入 FIFO0，涵盖类型 2 反馈、0x18 主动上报、17 参数应答与 21 故障反馈。这些
     * 类型的编号无法用一个掩码单独选出，因此通信类型、电机 ID 与逐帧变化的状态位都不参与
     * 掩码，由回调再严格匹配。
     *
     * @param can 目标总线（须在 `Can::start()` 之前调用）
     * @param filter_index 过滤器索引（bxCAN 为 filter bank，FDCAN 为扩展过滤器 element 下标）
     * @param master_id 该总线上灵足电机使用的主机 CAN_ID
     * @return can_driver2 状态码；调用方需自行检查
     */
    [[nodiscard]] static bsp::can::Status CAN_FilterInit(bsp::can::Can& can,
                                                         uint32_t       filter_index,
                                                         uint8_t        master_id);

    /**
     * @brief 发送使能运行帧（通信类型 3）
     * @return 帧受理结果；受理不等于总线发送成功，电机实际状态以 state() 为准
     */
    [[nodiscard]] bsp::can::SendResult enable() const;
    /**
     * @brief 发送停止运行帧（通信类型 4，数据区清 0）
     * @return 帧受理结果；受理不等于总线发送成功
     */
    [[nodiscard]] bsp::can::SendResult disable() const;
    /**
     * @brief 发送清故障帧（通信类型 4，Byte0 = 1）
     * @return 帧受理结果；受理不等于总线发送成功
     */
    [[nodiscard]] bsp::can::SendResult clearFault() const;
    /**
     * @brief 硬件设零：发送类型 6 请求，将电机当前位置设为机械零位。
     * @pre 宿主须先停止控制输出、固定机构，并由新鲜运动反馈确认电机已失能且静止。
     * 只发一次设零帧，不改变 MCU 软件零点或回绕计数，不发送类型 22 保存帧。
     * 应答是普通类型 2 反馈。宿主确认生效后调用 syncAfterMechanicalZero()，再重建位置参考。
     * @return 未收到过运动反馈、离线或最近反馈不是 Reset 时不发帧并返回 Busy；
     *         否则返回 CAN 受理结果。受理不保证设零生效或掉电保存。
     */
    [[nodiscard]] bsp::can::SendResult setMechanicalZero() const;
    /**
     * @brief 发送电机数据保存帧（通信类型 22 / 0x16），请求保存当前所有可存储变量。
     * @pre 宿主须核对固件支持、待保存参数及新鲜的失能反馈。不要在周期控制中调用。
     * 不设置机械零位，也不保存 MCU 的软件零偏。设零和写参数均不会自动调用此接口。
     * @return 未收到过运动反馈、离线或最近反馈不是 Reset 时不发帧并返回 Busy；
     *         否则返回 CAN 受理结果。类型 2 普通反馈不能证明已掉电保存。
     */
    [[nodiscard]] bsp::can::SendResult saveData() const;

    /**
     * @brief 将配置中的 `Config::mode` 写入电机 `run_mode`（index 0x7005，通信类型 18）
     *
     * RAM 生效、掉电丢失；按手册要求应在失能态（Reset）且使能之前调用。
     * @return 帧受理结果；受理不等于总线发送成功
     */
    [[nodiscard]] bsp::can::SendResult writeMode() const;

    /**
     * @brief Idle状态下，发起类型 17 参数读取，返回参数读取指令的发送结果。发送指令被受理时由 Idle 进入 Pending 状态，
     * Pending状态下不再接受读参数指令。
     * 根据CAN接收回调进入 Success / Failed
     * 可通过调用 readParamResult() 取走Success / Failed / Timeout 等结果，取走后回到 Idle。
     * 提前中止时可以调用 cancelParamRead()，放弃当前请求或结果，回到 Idle。
     * @param index 待读取的参数地址。
     * @param timeout_ms 从发送读参数指令到进入CAN接收回调的时限（毫秒）
     *                   传 0 不设超时，无应答时保持 Pending，直至主动取消。
     *                   非零时要求 HAL tick 正常推进，达到时限即超时
     * @return 有未完成或未取走的请求时返回 Busy 且不发送，否则返回 CAN 发送结果。
     */
    [[nodiscard]] bsp::can::SendResult readParam(uint16_t index, uint32_t timeout_ms);
    /**
     * @brief 非阻塞取回指定参数。index和前面readParam()的index不匹配时返回 Idle
     * @param index 在 readParam() 中指定的读取的参数的地址。
     * @param[out] value 仅在 Success 时写入。按手册选择类型，uint32_t 可取完整原始位。
     * @return Success、Failed 或 Timeout 只交付一次，随后回到 Idle。按时到达的结果保留到取走或取消。
     */
    [[nodiscard]] ReadStatus readParamResult(uint16_t index, uint32_t& value);
    /// @overload
    [[nodiscard]] ReadStatus readParamResult(uint16_t index, uint16_t& value);
    /// @overload
    [[nodiscard]] ReadStatus readParamResult(uint16_t index, uint8_t& value);
    /// @overload
    [[nodiscard]] ReadStatus readParamResult(uint16_t index, float& value);
    /// 放弃指定参数的读取请求或结果。无法撤回已提交的帧
    void cancelParamRead(uint16_t index);

    /// 非阻塞读取电机运行模式，返回发送结果。发送请求被受理时由 Idle 进入 Pending 状态。
    [[nodiscard]] bsp::can::SendResult readMode(uint32_t timeout_ms);
    /// 取走电机运行模式结果，仅在 Success 时写入已识别的模式。
    [[nodiscard]] ReadStatus modeReadResult(Mode& mode);
    /// 仅取消电机运行模式的读取。
    void cancelModeRead();

    /**
     * @brief 写入单个 float 参数（通信类型 18，RAM 生效，掉电丢失）
     *
     * Byte0~1 为参数 index 小端，Byte2~3 为 0，Byte4~7 为 IEEE-754 单精度浮点小端。
     * value 非有限（NaN / Inf）时不发送，返回 `SendResult::InvalidFrame`。
     * @param index 参数 index（见手册“可读写单个参数列表”）
     * @param value 参数值
     * @return 帧受理结果；受理不等于总线发送成功，也不代表电机已接受该参数
     */
    [[nodiscard]] bsp::can::SendResult writeParam(uint16_t index, float value) const;
    /**
     * @brief 写入单个 uint8_t 参数（通信类型 18，RAM 生效，掉电丢失）
     *
     * Byte4 放 1 字节参数值，Byte5~7 置 0（如 `run_mode` 0x7005）。
     * @param index 参数 index
     * @param value 参数值
     * @return 帧受理结果；受理不等于总线发送成功
     */
    [[nodiscard]] bsp::can::SendResult writeParam(uint16_t index, uint8_t value) const;
    /**
     * @brief 写入单个 uint16_t 参数（通信类型 18，RAM 生效，掉电丢失）
     *
     * Byte4~5 为小端参数值，Byte6~7 置 0。
     * @param index 参数 index
     * @param value 参数值
     * @return 帧受理结果；受理不等于总线发送成功
     */
    [[nodiscard]] bsp::can::SendResult writeParam(uint16_t index, uint16_t value) const;
    /**
     * @brief 写入单个 uint32_t 参数（通信类型 18，RAM 生效，掉电丢失）
     *
     * Byte4~7 为小端参数值。
     * @param index 参数 index
     * @param value 参数值
     * @return 帧受理结果；受理不等于总线发送成功
     */
    [[nodiscard]] bsp::can::SendResult writeParam(uint16_t index, uint32_t value) const;

    /**
     * @brief 最近一次反馈的驱动器模式状态
     */
    [[nodiscard]] State state() const { return feedback_.state; }
    /**
     * @brief 最近一次反馈的故障摘要位，见 Fault
     */
    [[nodiscard]] uint8_t faultBits() const { return feedback_.fault_bits; }
    /**
     * @brief 最近一次类型 21 故障反馈帧的故障码，见 FaultCode；未收到时为 0
     *
     * 只在收到类型 21 帧时更新。手册未说明故障清除后是否会再发全 0 帧，当前故障状态应结合
     * `faultBits()` 判断。字节序按小端解析，未经实板确认。
     */
    [[nodiscard]] uint32_t faultCode() const { return fault_code_; }
    /**
     * @brief 最近一次类型 21 故障反馈帧的告警码，见 WarningCode；未收到时为 0
     *
     * 与 `faultCode()` 分别读取时，二者不保证来自同一帧。
     */
    [[nodiscard]] uint32_t warningCode() const { return warning_code_; }

private:
    /// 协议满量程，非持续工作额定值或机构安全限位。
    struct Range
    {
        float velocity_rad_s; ///< 类型 1/2 速度编码
        float spd_ref_rad_s;  ///< spd_ref、limit_spd 参数上限（RS05 小于速度编码量程）
        float torque_nm;      ///< 类型 1/2 力矩编码
        float kp_max;         ///< 类型 1 Kp
        float kd_max;         ///< 类型 1 Kd
        float current_a;      ///< iq_ref、limit_cur
    };

    Config       cfg_;   ///< 构造时保存的配置
    const Range& range_; ///< 型号对应的协议量程

    uint32_t          feedback_count_ = 0; ///< 反馈计数，用于上电自动清零
    service::Watchdog watchdog_;
    struct
    {
        float angle{ 0 };       ///< 当前窗口内角度（电机口径），单位 deg
        float velocity{ 0 };    ///< 电机输出轴速度，单位 rpm
        float torque{ 0 };      ///< 电机输出轴力矩，单位 Nm
        float temperature{ 0 }; ///< 电机温度，单位 ℃

        uint8_t fault_bits{ 0 };       ///< 故障摘要位
        State   state{ State::Reset }; ///< 驱动器模式状态

        int32_t count{ 0 }; ///< 窗口回绕计数，用于展开成连续角度
    } feedback_{};
    float angle_zero_{ 0 };    ///< 零点对应的电机展开角度，单位 deg
    float inv_reduction_rate_; ///< 外接减速比倒数

    float abs_angle_ = 0; ///< 输出轴绝对角度，单位 deg
    float velocity_  = 0; ///< 输出轴速度，单位 rpm

    float sign_; ///< 方向符号，正转为 1，反转为 -1

    uint32_t fault_code_   = 0; ///< 类型 21 故障码，仅 CAN ISR 写
    uint32_t warning_code_ = 0; ///< 类型 21 告警码，仅 CAN ISR 写

    // 记录当前正在读取什么参数，以及读取进行到了什么状态，做了原子化处理。
    struct ReadState
    {
        uint16_t   index;
        ReadStatus status;
    };
    static_assert(std::atomic<ReadState>::is_always_lock_free);
    std::atomic<ReadState> read_state_{ ReadState{} };
    uint32_t read_start_tick_ = 0;
    uint32_t read_timeout_ms_ = 0;
    uint32_t read_value_ = 0;

    [[nodiscard]] bool readTimedOut() const
    {
        return read_timeout_ms_ != 0 && HAL_GetTick() - read_start_tick_ >= read_timeout_ms_;
    }

    /**
     * @brief CAN 接收回调，由 `Can` 在 ISR 上下文广播调用
     *
     * 只消费本对象自己的合法应答：扩展数据帧、8 字节负载，电机 ID（bit15~8）与主机 ID
     * （bit7~0）都与配置一致。类型 2、0x18、21 和成功匹配的参数回读喂狗。
     */
    void on_can(const bsp::can::FrameView& frame) noexcept;
    /**
     * @brief 保存类型 21 故障反馈（仅在 ISR 上下文调用）
     */
    void on_fault_feedback(const uint8_t data[8]) noexcept;

    /**
     * @brief 型号 → 协议量程；型号非法时触发 `Error_Handler()`
     */
    [[nodiscard]] static const Range& range_of(Type type);

    /**
     * @brief 当前电机展开角度（deg），即反馈窗口内角度加回绕圈数
     */
    [[nodiscard]] float unwrapped_angle() const;
    /**
     * @brief 输出轴角度（deg）→ 电机展开角度（rad），叠加零点、方向与外接减速比
     *
     * 中间计算用 double，避免 deg→rad 乘法在 float 域溢出。
     */
    [[nodiscard]] double to_motor_rad(float deg) const;

    /**
     * @brief 发送一帧扩展数据帧（帧格式与 BRS 由 `Config::can_fd_brs` 决定）
     */
    [[nodiscard]] bsp::can::SendResult send(uint32_t id, const uint8_t (&data)[8]) const;
    /// 仅在已有运动反馈、在线且最近状态为 Reset 时提交配置帧。
    [[nodiscard]] bsp::can::SendResult send_when_reset(uint8_t type, const uint8_t (&data)[8]) const;
    /**
     * @brief 打包并发送单个参数写入帧（通信类型 18，Byte4~7 为小端原始 32 位数据）
     */
    [[nodiscard]] bsp::can::SendResult write_raw_param(uint16_t index, uint32_t raw) const;
};

} // namespace motors
