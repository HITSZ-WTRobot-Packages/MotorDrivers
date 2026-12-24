/**
 * @file    robstride.cpp
 * @date    2026-12-16
 * @author  Wleaf 水水水
 * @brief   灵足 RobStride CAN FD 关节电机驱动实现
 *
 * 这里实现了：
 * - 类型 2 反馈、0x18 主动上报、类型 21 故障反馈的接收过滤与解码（成员回调，由
 *   `bsp::can::Can` 广播）
 * - 输出轴物理量换算、圈数展开、软件归零与电机机械设零
 * - MIT / 位置(CSP) / 速度 / 电流四种模式的指令打包
 * - 使能、失能、清故障、单个参数读写（含运行模式）及电机数据保存
 *
 * 协议依据 RS00 / RS03 / RS05 / RS06 CANFD 使用说明书（260826）第 4 章。
 */
#include "robstride.hpp"
#include "isr_lock.h"

#include <algorithm>
#include <bit>
#include <cmath>

#define DEG2RAD(__DEG__) ((__DEG__) * 3.14159265358979323846f / 180.0f)
#define RAD2DEG(__RAD__) ((__RAD__) / 3.14159265358979323846f * 180.0f)
#define RPM2RPS(__RPM__) ((__RPM__) / 60 * 2 * 3.14159265358979323846f)
#define RPS2RPM(__RPS__) ((__RPS__) * 60 / 2 / 3.14159265358979323846f)

namespace motors
{

namespace
{
// 通信类型（扩展帧 ID bit28~24）。手册另有 0 获取设备 ID、7 改 CAN_ID、
// 23 改波特率、24 开关主动上报、25 改协议，本驱动不发送；
// 电机配置由灵足上位机负责。
constexpr uint8_t kMitCmd        = 1;    ///< 运控指令：力矩在 ID bit23~8，数据区大端
constexpr uint8_t kFeedback      = 2;    ///< 反馈：ID bit23~8 携带状态与电机 ID，数据区大端
constexpr uint8_t kEnable        = 3;    ///< 使能运行
constexpr uint8_t kStop          = 4;    ///< 停止运行；Byte0 = 1 时清故障
constexpr uint8_t kSetZero       = 6;    ///< 设置电机机械零位；Byte0 = 1
constexpr uint8_t kParamRead     = 17;   ///< 单个参数读取，数据区小端
constexpr uint8_t kParamWrite    = 18;   ///< 单个参数写入（RAM 生效，掉电丢失），数据区小端
constexpr uint8_t kFaultFeedback = 21;   ///< 故障反馈：Byte0~3 故障码，Byte4~7 告警码
constexpr uint8_t kSaveData      = 22;   ///< 电机数据保存，固定载荷 01 02 03 04 05 06 07 08
constexpr uint8_t kActiveReport  = 0x18; ///< 主动上报应答：格式同类型 2

// 驱动指令与模式用到的参数 index（手册“可读写单个参数列表”子集）
constexpr uint16_t kRunMode  = 0x7005; ///< uint8，运行模式（0:MIT 2:速度 3:电流 5:CSP）
constexpr uint16_t kIqRef    = 0x7006; ///< float，电流模式 Iq 指令，A
constexpr uint16_t kSpdRef   = 0x700A; ///< float，速度模式转速指令，rad/s
constexpr uint16_t kLocRef   = 0x7016; ///< float，位置模式角度指令，rad
constexpr uint16_t kLimitSpd = 0x7017; ///< float，位置模式（CSP）速度限制，rad/s
constexpr uint16_t kLimitCur = 0x7018; ///< float，速度 / 位置模式电流限制，A

/// 各型号共用的角度编码窗口 ±12.57 rad（手册 P_MIN / P_MAX）；类型 2 反馈在此窗口内周期回绕。
constexpr float kPosMaxRad = 12.57f;
/// 窗口半跨度（deg）
constexpr float kHalfSpanDeg = RAD2DEG(kPosMaxRad);

/// 组装 29 位扩展帧 ID：类型 | 数据区 2 | 目标地址
constexpr uint32_t make_id(const uint8_t type, const uint16_t data, const uint8_t target)
{
    return (static_cast<uint32_t>(type) << 24) | (static_cast<uint32_t>(data) << 8) | target;
}

/// 物理量限幅到 [min, max] 后线性映射为 16 位编码；调用方须先排除非有限值。
/// 入参与限幅在 double 域完成：有限超量程值不会因 float 换算中间溢出而丢帧，
/// 收窄到 16 位编码前先限幅。
constexpr uint16_t float_to_uint(const double x, const double min, const double max)
{
    const double normalized = (std::clamp(x, min, max) - min) / (max - min);
    return static_cast<uint16_t>(normalized * 65535.0);
}

/// 16 位编码 → 物理量（`float_to_uint` 的逆映射）
constexpr float uint_to_float(const uint16_t code, const float min, const float max)
{
    return min + static_cast<float>(code) / 65535.0f * (max - min);
}

/// 小端读取 4 字节（类型 21 手册未写字节序，按与类型 18 一致的小端处理）
constexpr uint32_t read_u32_le(const uint8_t* p)
{
    return static_cast<uint32_t>(p[0]) | static_cast<uint32_t>(p[1]) << 8 |
           static_cast<uint32_t>(p[2]) << 16 | static_cast<uint32_t>(p[3]) << 24;
}

/// 帧受理：写入硬件或软件队列即视为受理，均不保证总线物理发送成功
constexpr bool accepted(const bsp::can::SendResult r)
{
    return r == bsp::can::SendResult::Submitted || r == bsp::can::SendResult::Queued ||
           r == bsp::can::SendResult::ReplacedOldest;
}
} // namespace

const RobStrideMotor::Range& RobStrideMotor::range_of(const Type type)
{
    // 按各型号 CANFD 使用说明书（260826）的类型 1/2 编码量程与参数表：
    //              速度编码 spd_ref  力矩   Kp      Kd     电流
    static constexpr Range RS00{ 33.0f, 33.0f, 14.0f, 500.0f, 5.0f, 16.0f };
    static constexpr Range RS03{ 20.0f, 20.0f, 60.0f, 5000.0f, 100.0f, 43.0f };
    static constexpr Range RS05{ 50.0f, 33.0f, 5.5f, 500.0f, 5.0f, 16.0f };
    static constexpr Range RS06{ 50.0f, 50.0f, 36.0f, 5000.0f, 100.0f, 57.0f };

    switch (type)
    {
    case Type::RS00:
        return RS00;
    case Type::RS03:
        return RS03;
    case Type::RS05:
        return RS05;
    case Type::RS06:
        return RS06;
    default:
        Error_Handler();
        return RS03;
    }
}

RobStrideMotor::RobStrideMotor(const Config& cfg) :
    cfg_(cfg), range_(range_of(cfg.type)), sign_(cfg.reverse ? -1.0f : 1.0f)
{
    // 开启 CAN FD + BRS 时要求 can_driver2 的 FDCAN 后端；Classic CAN 可用于 bxCAN 与 FDCAN。
    if (cfg_.can_fd_brs && !bsp::can::Can::SupportsFD)
        Error_Handler();

    // 非法减速比（非有限、非正）回退为 1，后续收发统一使用规范化后的值。
    if (!std::isfinite(cfg_.reduction_rate) || !(cfg_.reduction_rate > 0))
        cfg_.reduction_rate = 1.0f;
    inv_reduction_rate_ = 1.0f / cfg_.reduction_rate; // 取倒数将除法转为乘法
    // 极小正减速比会使倒数溢出为 Inf，污染角度 / 速度反馈，同样回退为 1。
    if (!std::isfinite(inv_reduction_rate_))
    {
        cfg_.reduction_rate    = 1.0f;
        inv_reduction_rate_ = 1.0f;
    }

    angle_zero_ = cfg_.default_angle_zero;

    // 借用回调：本对象必须在 Can::start() 之前构造，并存活到该总线不再使用。
    if (cfg_.can.register_callback<&RobStrideMotor::on_can>(*this) != bsp::can::Status::Ok)
        Error_Handler();
}

void RobStrideMotor::on_can(const bsp::can::FrameView& frame) noexcept
{
    const auto& header = frame.header;

    // 应答为扩展数据帧、8 字节负载；硬件过滤器不比较 RTR 与长度，在此严格验帧。
    // 帧格式（FD / Classic）不作要求：数据内容相同，放宽接收不影响解析。
    if (header.id_type != bsp::can::IdType::Extended ||
        header.type != bsp::can::FrameType::Data || frame.data.size() != 8)
        return;

    // 电机发给主机的帧：bit15~8 为电机 ID、bit7~0 为主机 ID，与请求帧方向相反。
    if (static_cast<uint8_t>(header.id >> 8) != cfg_.motor_id ||
        static_cast<uint8_t>(header.id) != cfg_.master_id)
        return;

    const uint8_t* data = frame.data.data();
    switch (header.id >> 24)
    {
    case kFeedback:
    case kActiveReport:
        decode(data, static_cast<uint8_t>((header.id >> 16) & 0x3FU),
               static_cast<State>((header.id >> 22) & 0x03U));
        break;
    case kParamRead:
    {
        // Byte0~1 为小端 index，Byte2~3 必须为 0。ID bit23~16 为读取结果。
        auto pending = read_state_.load(std::memory_order_acquire);
        if (pending.status != ReadStatus::Pending || read_u32_le(data) != pending.index)
            break;

        // 以接收回调为准。迟到帧不能交付参数值或刷新在线状态。
        if (readTimedOut())
        {
            read_state_.compare_exchange_strong(pending, { pending.index, ReadStatus::Timeout },
                                                std::memory_order_release);
            break;
        }
        bool success = static_cast<uint8_t>(header.id >> 16) == 0;
        if (success && pending.index == kRunMode)
        {
            const auto mode = static_cast<Mode>(data[4]);
            success = mode == Mode::MIT || mode == Mode::Vel || mode == Mode::Cur ||
                      mode == Mode::Pos;
        }
        if (success)
            read_value_ = read_u32_le(data + 4);
        const ReadState reply{ pending.index, success ? ReadStatus::Success : ReadStatus::Failed };
        if (read_state_.compare_exchange_strong(pending, reply, std::memory_order_release) && success)
            watchdog_.feed();
        break;
    }
    case kFaultFeedback:
        on_fault_feedback(data);
        break;
    default:
        break;
    }
}

void RobStrideMotor::on_fault_feedback(const uint8_t data[8]) noexcept
{
    watchdog_.feed();

    fault_code_   = read_u32_le(data);
    warning_code_ = read_u32_le(data + 4);
}

float RobStrideMotor::unwrapped_angle() const
{
    return static_cast<float>(feedback_.count) * kHalfSpanDeg * 2 + feedback_.angle;
}

double RobStrideMotor::to_motor_rad(const float deg) const
{
    // double 中间计算：deg→rad 的乘法不因 float 域溢出把有限输入变成 Inf。
    return DEG2RAD(static_cast<double>(angle_zero_) +
                   static_cast<double>(sign_ * deg) * cfg_.reduction_rate);
}

void RobStrideMotor::resetAngle()
{
    // 零点记在电机展开角度上，位置类指令据此换算，因此不清除回绕计数。
    angle_zero_ = unwrapped_angle();
    abs_angle_  = 0;
}

void RobStrideMotor::syncAfterMechanicalZero()
{
    ISRGuard guard;
    // 电机坐标系已改变，旧圈数和软件偏置不再适用。保留电机实际反馈的残余角度。
    feedback_.count = 0;
    angle_zero_     = 0.0f;
    abs_angle_      = sign_ * feedback_.angle * inv_reduction_rate_;
}

void RobStrideMotor::decode(const uint8_t data[8], const uint8_t fault_bits, const State state)
{
    // feed the watchdog to indicate motor is alive
    watchdog_.feed();

    // --- extract raw data ---
    // 角度、角速度、力矩、温度各 16 位，高字节在前。
    const auto raw_pos  = static_cast<uint16_t>(data[0] << 8 | data[1]);
    const auto raw_vel  = static_cast<uint16_t>(data[2] << 8 | data[3]);
    const auto raw_tor  = static_cast<uint16_t>(data[4] << 8 | data[5]);
    const auto raw_temp = static_cast<int16_t>(data[6] << 8 | data[7]);

    // --- convert to physical units ---
    const float feedback_angle = uint_to_float(raw_pos, -kPosMaxRad, kPosMaxRad);
    const float feedback_vel =
            uint_to_float(raw_vel, -range_.velocity_rad_s, range_.velocity_rad_s);
    const float feedback_torque = uint_to_float(raw_tor, -range_.torque_nm, range_.torque_nm);

    // --- convert to physical units used by current implementation ---
    const float angle_deg = RAD2DEG(feedback_angle);
    const float vel_rpm   = RPS2RPM(feedback_vel);

    // --- handle angle wrapping ---
    // 类型 2 角度在 ±12.57 rad 窗口内周期回绕，这里通过跨边界检测累计圈数。
    const float angle_delta = angle_deg - feedback_.angle;

    if (angle_delta < -kHalfSpanDeg)
        feedback_.count++;
    else if (angle_delta > kHalfSpanDeg)
        feedback_.count--;

    // --- update feedback struct ---
    feedback_.angle       = angle_deg;
    feedback_.velocity    = vel_rpm;
    feedback_.torque      = feedback_torque;
    feedback_.temperature = static_cast<float>(raw_temp) * 0.1f; // ℃ × 10
    feedback_.fault_bits  = fault_bits;
    feedback_.state       = state;
    feedback_count_++;

    // --- calculate absolute angle and velocity considering reverse and reduction ---
    // 协议本身即电机输出轴口径，这里只再折算外接减速比与方向。
    abs_angle_ = sign_ * (unwrapped_angle() - angle_zero_) * inv_reduction_rate_;
    velocity_  = sign_ * vel_rpm * inv_reduction_rate_;

    // --- automatic zeroing after 50 feedbacks ---
    if (feedback_count_ == 50 && cfg_.auto_zero)
    {
        resetAngle();
    }
}

/**
 * 设置低层输出
 * @param current MIT 模式下为力矩（Nm）；电流模式下为 Iq（A）
 */
void RobStrideMotor::setCurrent(const float current)
{
    if (!std::isfinite(current))
        return;

    switch (cfg_.mode)
    {
    case Mode::MIT:
        // MIT 可以退化成单独的力矩输入（Kp = Kd = 0 时 p/v 项不产生力矩）。
        setInternalMIT(current, 0, 0, 0, 0);
        break;
    case Mode::Cur:
    {
        const float iq = std::clamp(sign_ * current, -range_.current_a, range_.current_a);
        (void)writeParam(kIqRef, iq);
        break;
    }
    default:
        break;
    }
}

void RobStrideMotor::setInternalVelocity(const float rpm, const float maxi)
{
    if (cfg_.mode != Mode::Vel || !std::isfinite(rpm))
        return;

    const float rps = std::clamp(sign_ * RPM2RPS(rpm) * cfg_.reduction_rate,
                                 -range_.spd_ref_rad_s, range_.spd_ref_rad_s);

    if (maxi != kNoLimit)
    {
        if (!std::isfinite(maxi))
            return;
        const float limit_cur = std::clamp(std::fabs(maxi), 0.0f, range_.current_a);
        // 限幅未受理时不发参考，避免以旧限幅执行新目标。
        if (!accepted(writeParam(kLimitCur, limit_cur)))
            return;
    }
    (void)writeParam(kSpdRef, rps);
}

void RobStrideMotor::setInternalPosition(const float pos, const float maxv)
{
    if (cfg_.mode != Mode::Pos)
        return;

    // loc_ref 为 float 弧度，不是类型 1 的 16 位角度字段，因此不套用 ±12.57 rad 窗口。
    const float pos_rad = static_cast<float>(to_motor_rad(pos));
    if (!std::isfinite(pos_rad))
        return;

    if (maxv != kNoLimit)
    {
        if (!std::isfinite(maxv))
            return;
        const float limit_spd = std::clamp(RPM2RPS(std::fabs(maxv)) * cfg_.reduction_rate, 0.0f,
                                           range_.spd_ref_rad_s);
        // 限幅未受理时不发参考，避免以旧限幅执行新目标。
        if (!accepted(writeParam(kLimitSpd, limit_spd)))
            return;
    }
    (void)writeParam(kLocRef, pos_rad);
}

/**
 * MIT 控制指令
 * @param t_ff 前馈力矩，单位 Nm
 * @param p_ref 位置参考，单位 deg
 * @param v_ref 速度参考，单位 deg/s
 * @param kp Kp
 * @param kd Kd
 */
void RobStrideMotor::setInternalMIT(const float t_ff, const float p_ref, const float v_ref,
                                    const float kp, const float kd)
{
    if (cfg_.mode != Mode::MIT)
        return;

    // MIT 五元组里的 `v_ref` 不是普通速度模式的目标转速，而是与 `p_ref` 配套的速度项，
    // 通常可以理解成位置参考的导数。因此这里按 deg/s -> rad/s 换算，而不是走 rpm 语义。
    // 先拒绝原始 NaN/Inf 输入；deg→rad 用 double 中间类型换算，有限超量程输入不会因
    // 中间溢出被整帧丢弃，收窄到编码前按协议量程限幅。
    if (!std::isfinite(t_ff) || !std::isfinite(p_ref) || !std::isfinite(v_ref) ||
        !std::isfinite(kp) || !std::isfinite(kd))
        return;

    const double p = to_motor_rad(p_ref);
    const double v = static_cast<double>(sign_) * DEG2RAD(static_cast<double>(v_ref)) *
                     cfg_.reduction_rate;
    const double t = static_cast<double>(sign_) * t_ff;
    if (!std::isfinite(p) || !std::isfinite(v) || !std::isfinite(t))
        return;

    // 先在 MCU 侧限幅到协议量程，再压成 16 位编码。
    const auto p_  = float_to_uint(p, -kPosMaxRad, kPosMaxRad);
    const auto v_  = float_to_uint(v, -range_.velocity_rad_s, range_.velocity_rad_s);
    const auto t_  = float_to_uint(t, -range_.torque_nm, range_.torque_nm);
    const auto kp_ = float_to_uint(kp, 0.0f, range_.kp_max);
    const auto kd_ = float_to_uint(kd, 0.0f, range_.kd_max);

    // 力矩编码放在 ID bit23~8；数据区依次为角度、角速度、Kp、Kd，各 16 位大端。
    const uint8_t data[8] = { static_cast<uint8_t>(p_ >> 8),  static_cast<uint8_t>(p_),
                              static_cast<uint8_t>(v_ >> 8),  static_cast<uint8_t>(v_),
                              static_cast<uint8_t>(kp_ >> 8), static_cast<uint8_t>(kp_),
                              static_cast<uint8_t>(kd_ >> 8), static_cast<uint8_t>(kd_) };

    (void)send(make_id(kMitCmd, t_, cfg_.motor_id), data);
}

bsp::can::Status RobStrideMotor::CAN_FilterInit(bsp::can::Can& can, const uint32_t filter_index,
                                                const uint8_t master_id)
{
    // 只比较目标地址（bit7~0）= 主机 ID：类型 2、0x18、17、21 的编号无法用同一掩码单独选出，
    // 通信类型、电机 ID 与故障 / 状态位均由回调过滤。
    // index 语义随后端而定：bxCAN 为 filter bank，FDCAN 为扩展 ID 过滤器数组内的 element 下标。
    // 命中帧写入 FIFO0（与 DM 一致）。
    const bsp::can::IdFilter filter{ .index   = filter_index,
                                     .id_type = bsp::can::IdType::Extended,
                                     .mode    = bsp::can::FilterMode::Mask,
                                     .action  = bsp::can::FilterAction::Fifo0,
                                     .id1     = master_id,
                                     .id2     = 0xFFU };
    return can.configure_filter(filter);
}

bsp::can::SendResult RobStrideMotor::enable() const
{
    // ID bit15~8 为主机 CAN_ID；数据区全 0。
    constexpr uint8_t data[8] = {};
    return send(make_id(kEnable, cfg_.master_id, cfg_.motor_id), data);
}

bsp::can::SendResult RobStrideMotor::disable() const
{
    constexpr uint8_t data[8] = {};
    return send(make_id(kStop, cfg_.master_id, cfg_.motor_id), data);
}

bsp::can::SendResult RobStrideMotor::clearFault() const
{
    constexpr uint8_t data[8] = { 1 };
    return send(make_id(kStop, cfg_.master_id, cfg_.motor_id), data);
}

bsp::can::SendResult RobStrideMotor::setMechanicalZero() const
{
    constexpr uint8_t data[8] = { 1 };
    return send_when_reset(kSetZero, data);
}

bsp::can::SendResult RobStrideMotor::saveData() const
{
    constexpr uint8_t data[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    return send_when_reset(kSaveData, data);
}

bsp::can::SendResult RobStrideMotor::writeMode() const
{
    return writeParam(kRunMode, static_cast<uint8_t>(cfg_.mode));
}

bsp::can::SendResult RobStrideMotor::readParam(const uint16_t index, const uint32_t timeout_ms)
{
    // 只有宿主能从 Idle 发起请求，接收回调只处理 Pending。
    if (read_state_.load(std::memory_order_acquire).status != ReadStatus::Idle)
        return bsp::can::SendResult::Busy;

    const uint8_t data[8] = { static_cast<uint8_t>(index), static_cast<uint8_t>(index >> 8) };
    read_timeout_ms_ = timeout_ms;
    if (timeout_ms != 0)
        read_start_tick_ = HAL_GetTick();
    // 发送前发布完整的计时信息，避免漏掉 send() 返回前到达的应答。
    read_state_.store({ index, ReadStatus::Pending }, std::memory_order_release);
    const auto sent = send(make_id(kParamRead, cfg_.master_id, cfg_.motor_id), data);
    if (!accepted(sent))
        cancelParamRead(index);
    return sent;
}

RobStrideMotor::ReadStatus RobStrideMotor::readParamResult(const uint16_t index, uint32_t& value)
{
    auto reply = read_state_.load(std::memory_order_acquire);
    if (reply.index != index || reply.status == ReadStatus::Idle)
        return ReadStatus::Idle;
    if (reply.status == ReadStatus::Pending)
    {
        if (!readTimedOut())
            return ReadStatus::Pending;
        // 检查时可能被接收中断抢占。只从 Pending 释放，若已有应答则取回其终态。
        if (read_state_.compare_exchange_strong(reply, {}, std::memory_order_acq_rel))
            return ReadStatus::Timeout;
    }
    if (reply.status == ReadStatus::Success)
        value = read_value_;
    read_state_.store({}, std::memory_order_relaxed);
    return reply.status;
}

RobStrideMotor::ReadStatus RobStrideMotor::readParamResult(const uint16_t index, uint16_t& value)
{
    uint32_t raw;
    const auto status = readParamResult(index, raw);
    if (status == ReadStatus::Success)
        value = static_cast<uint16_t>(raw);
    return status;
}

RobStrideMotor::ReadStatus RobStrideMotor::readParamResult(const uint16_t index, uint8_t& value)
{
    uint32_t raw;
    const auto status = readParamResult(index, raw);
    if (status == ReadStatus::Success)
        value = static_cast<uint8_t>(raw);
    return status;
}

RobStrideMotor::ReadStatus RobStrideMotor::readParamResult(const uint16_t index, float& value)
{
    uint32_t raw;
    const auto status = readParamResult(index, raw);
    if (status == ReadStatus::Success)
        value = std::bit_cast<float>(raw);
    return status;
}

void RobStrideMotor::cancelParamRead(const uint16_t index)
{
    if (read_state_.load(std::memory_order_relaxed).index == index)
        read_state_.store({}, std::memory_order_relaxed);
}

bsp::can::SendResult RobStrideMotor::readMode(const uint32_t timeout_ms)
{
    return readParam(kRunMode, timeout_ms);
}

RobStrideMotor::ReadStatus RobStrideMotor::modeReadResult(Mode& mode)
{
    uint8_t raw;
    const auto status = readParamResult(kRunMode, raw);
    if (status == ReadStatus::Success)
        mode = static_cast<Mode>(raw);
    return status;
}

void RobStrideMotor::cancelModeRead()
{
    cancelParamRead(kRunMode);
}

bsp::can::SendResult RobStrideMotor::writeParam(const uint16_t index, const float value) const
{
    // 发送边界护栏：NaN / Inf 参数不上总线。
    if (!std::isfinite(value))
        return bsp::can::SendResult::InvalidFrame;

    return write_raw_param(index, std::bit_cast<uint32_t>(value));
}

bsp::can::SendResult RobStrideMotor::writeParam(const uint16_t index, const uint8_t value) const
{
    return write_raw_param(index, value);
}

bsp::can::SendResult RobStrideMotor::writeParam(const uint16_t index, const uint16_t value) const
{
    return write_raw_param(index, value);
}

bsp::can::SendResult RobStrideMotor::writeParam(const uint16_t index, const uint32_t value) const
{
    return write_raw_param(index, value);
}

bsp::can::SendResult RobStrideMotor::send_when_reset(const uint8_t type, const uint8_t (&data)[8]) const
{
    ISRGuard guard;
    // 初始状态也是 Reset，参数应答也会喂狗，不能只检查 state() 或 isConnected()。
    if (feedback_count_ == 0 || !isConnected() || state() != State::Reset)
        return bsp::can::SendResult::Busy;

    return send(make_id(type, cfg_.master_id, cfg_.motor_id), data);
}

bsp::can::SendResult RobStrideMotor::send(const uint32_t id, const uint8_t (&data)[8]) const
{
    const bsp::can::FrameHeader header{
        .id              = id,
        .id_type         = bsp::can::IdType::Extended,
        .format          = cfg_.can_fd_brs ? bsp::can::FrameFormat::Fd
                                           : bsp::can::FrameFormat::Classic,
        .type            = bsp::can::FrameType::Data,
        .bit_rate_switch = cfg_.can_fd_brs
    };
    return cfg_.can.send({ header, data });
}

bsp::can::SendResult RobStrideMotor::write_raw_param(const uint16_t index,
                                                     const uint32_t raw) const
{
    // Byte0~1 index 小端，Byte2~3 为 0，Byte4~7 为小端数据（短整型高位自动补 0）。
    const uint8_t data[8] = { static_cast<uint8_t>(index),     static_cast<uint8_t>(index >> 8),
                              0,
                              0,
                              static_cast<uint8_t>(raw),       static_cast<uint8_t>(raw >> 8),
                              static_cast<uint8_t>(raw >> 16), static_cast<uint8_t>(raw >> 24) };
    return send(make_id(kParamWrite, cfg_.master_id, cfg_.motor_id), data);
}

} // namespace motors
