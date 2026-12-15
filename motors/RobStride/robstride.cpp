/**
 * @file    robstride.cpp
 * @date    2026-12-15
 * @brief   灵足 RobStride 关节电机驱动实现
 *
 * 这里实现了：
 * - 类型 2 反馈、类型 17 参数应答、类型 21 故障反馈的接收过滤与解码（成员回调，由
 *   `bsp::can::Can` 广播）
 * - 反馈数据到输出轴物理量的换算、圈数展开与软件归零
 * - MIT / 位置(CSP) / 速度 / 电流四种模式的指令打包
 * - 使能、失能、清故障与运行模式写入
 */
#include "robstride.hpp"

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
// 通信类型（扩展帧 ID bit28~24）。手册另有 0 获取设备 ID、6 设机械零位、7 改 CAN_ID、
// 22 数据保存、23 改波特率、24 主动上报、25 改协议，本驱动不使用。
constexpr uint8_t kMitCmd        = 1;  ///< 运控指令：力矩在 ID bit23~8，数据区大端
constexpr uint8_t kFeedback      = 2;  ///< 反馈：ID bit23~8 携带状态与电机 ID，数据区大端
constexpr uint8_t kEnable        = 3;  ///< 使能运行
constexpr uint8_t kStop          = 4;  ///< 停止运行；Byte0 = 1 时清故障
constexpr uint8_t kParamRead     = 17; ///< 单个参数读取；应答 ID bit23~16 为读取结果，数据区小端
constexpr uint8_t kParamWrite    = 18; ///< 单个参数写入（掉电丢失），数据区小端
constexpr uint8_t kFaultFeedback = 21; ///< 故障反馈：Byte0~3 故障码，Byte4~7 告警码

/// 小端读取 4 字节（类型 17/18 数据区为小端；类型 21 手册未写，按小端处理）
constexpr uint32_t read_u32_le(const uint8_t* p)
{
    return static_cast<uint32_t>(p[0]) | static_cast<uint32_t>(p[1]) << 8 |
           static_cast<uint32_t>(p[2]) << 16 | static_cast<uint32_t>(p[3]) << 24;
}

// 参数 index（手册 4.1.12 子集）
constexpr uint16_t kRunMode  = 0x7005; ///< uint8，运行模式
constexpr uint16_t kIqRef    = 0x7006; ///< float，电流模式 Iq 指令，A
constexpr uint16_t kSpdRef   = 0x700A; ///< float，速度模式转速指令，rad/s
constexpr uint16_t kLocRef   = 0x7016; ///< float，位置模式角度指令，rad
constexpr uint16_t kLimitSpd = 0x7017; ///< float，位置模式速度限制，rad/s
constexpr uint16_t kLimitCur = 0x7018; ///< float，速度 / 位置模式电流限制，A

/// 各型号共用的角度编码窗口 ±4π rad；类型 2 反馈在此窗口内周期回绕（手册 4.2.3）。
constexpr float kPosMaxRad = 4.0f * 3.14159265358979323846f;
/// 窗口半跨度 720°，全跨度 1440°
constexpr float kHalfSpanDeg = RAD2DEG(kPosMaxRad);

/// 组装 29 位扩展帧 ID：类型 | 数据区 2 | 目标地址
constexpr uint32_t make_id(const uint8_t type, const uint16_t data, const uint8_t target)
{
    return (static_cast<uint32_t>(type) << 24) | (static_cast<uint32_t>(data) << 8) | target;
}

/// 物理量限幅到 [min, max] 后线性映射为 16 位编码；调用方须先排除非有限值。
constexpr uint16_t float_to_uint(const float x, const float min, const float max)
{
    const float normalized = (std::clamp(x, min, max) - min) / (max - min);
    return static_cast<uint16_t>(normalized * 65535.0f);
}

/// 16 位编码 → 物理量（`float_to_uint` 的逆映射）
constexpr float uint_to_float(const uint16_t code, const float min, const float max)
{
    return min + static_cast<float>(code) / 65535.0f * (max - min);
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
    // RS03 沿用 product_manual_robStride03 §4.2.5；RS05/06 采用厂商 CAN2.0 User Manual
    // 260713 §4.1、§4.3（1 为 PP，5 为 CSP）。RS06 电流按型号手册 0x7006/0x7018 的 57 A。
    static constexpr Range RS03{ 20.0f, 60.0f, 5000.0f, 100.0f, 43.0f, 1 };
    static constexpr Range RS05{ 50.0f, 5.5f, 500.0f, 5.0f, 11.0f, 5 };
    static constexpr Range RS06{ 50.0f, 36.0f, 5000.0f, 100.0f, 57.0f, 5 };

    switch (type)
    {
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
    // 非法减速比回退为 1，后续收发统一使用规范化后的值。
    if (!(cfg_.reduction_rate > 0))
        cfg_.reduction_rate = 1.0f;
    inv_reduction_rate_ = 1.0f / cfg_.reduction_rate; // 取倒数将除法转为乘法

    angle_zero_ = cfg_.default_angle_zero;

    // 借用回调：本对象必须在 Can::start() 之前构造，并存活到该总线不再使用。
    if (cfg_.can.register_callback<&RobStrideMotor::on_can>(*this) != bsp::can::Status::Ok)
        Error_Handler();
}

void RobStrideMotor::on_can(const bsp::can::FrameView& frame) noexcept
{
    const auto& header = frame.header;

    // 应答均为 Classic 扩展数据帧；硬件过滤器不比较 RTR 与长度，在此严格验帧。
    if (header.id_type != bsp::can::IdType::Extended ||
        header.format != bsp::can::FrameFormat::Classic ||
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
        decode(data, static_cast<uint8_t>((header.id >> 16) & 0x3FU),
               static_cast<State>((header.id >> 22) & 0x03U));
        break;
    case kParamRead:
        on_param_reply(header.id, data);
        break;
    case kFaultFeedback:
        on_fault_feedback(data);
        break;
    default:
        break;
    }
}

void RobStrideMotor::on_param_reply(const uint32_t id, const uint8_t data[8]) noexcept
{
    watchdog_.feed();

    // Byte0~1 为 index（小端），Byte4~7 为参数值（小端，1 字节参数在 Byte4）。
    const auto index = static_cast<uint16_t>(data[0] | data[1] << 8);
    const bool ok    = ((id >> 16) & 0xFFU) == 0x00U;
    // 15 位序号，0 保留为“尚未收到应答”，回绕时跳过。
    auto seq = static_cast<uint16_t>(((param_tag_.load(std::memory_order_relaxed) >> 17) + 1) & 0x7FFFU);
    if (seq == 0)
        seq = 1;

    // 先写 value 再写 tag；ISR 不会被任务打断，读者靠前后两次 tag 一致判断未被撕裂。
    param_value_.store(read_u32_le(data + 4), std::memory_order_relaxed);
    param_tag_.store(static_cast<uint32_t>(seq) << 17 | static_cast<uint32_t>(ok) << 16 | index,
                     std::memory_order_release);
}

void RobStrideMotor::on_fault_feedback(const uint8_t data[8]) noexcept
{
    watchdog_.feed();

    fault_code_   = read_u32_le(data);
    warning_code_ = read_u32_le(data + 4);
}

std::optional<RobStrideMotor::ParamReply> RobStrideMotor::paramReply() const
{
    // CAN ISR 可能在两次读取之间写入新应答，此时 tag 改变，重读即可；单核上必然收敛。
    for (;;)
    {
        const uint32_t tag   = param_tag_.load(std::memory_order_acquire);
        const uint32_t value = param_value_.load(std::memory_order_relaxed);
        if (param_tag_.load(std::memory_order_acquire) != tag)
            continue;
        const auto seq = static_cast<uint16_t>(tag >> 17);
        if (seq == 0)
            return std::nullopt; // 尚未收到任何应答
        return ParamReply{ .index = static_cast<uint16_t>(tag),
                           .ok    = ((tag >> 16) & 1U) != 0,
                           .raw   = value,
                           .seq   = seq };
    }
}

float RobStrideMotor::ParamReply::asFloat() const
{
    return std::bit_cast<float>(raw);
}

bsp::can::SendResult RobStrideMotor::readParam(const uint16_t index) const
{
    // Byte0~1 index 小端，其余为 0。
    const uint8_t data[8] = {
        static_cast<uint8_t>(index), static_cast<uint8_t>(index >> 8), 0, 0, 0, 0, 0, 0
    };
    return send(make_id(kParamRead, cfg_.master_id, cfg_.motor_id), data);
}

float RobStrideMotor::unwrapped_angle() const
{
    return static_cast<float>(feedback_.count) * kHalfSpanDeg * 2 + feedback_.angle;
}

float RobStrideMotor::to_motor_rad(const float deg) const
{
    return DEG2RAD(angle_zero_ + sign_ * deg * cfg_.reduction_rate);
}

void RobStrideMotor::resetAngle()
{
    // 零点记在电机展开角度上，位置类指令据此换算，因此不清除回绕计数。
    angle_zero_ = unwrapped_angle();
    abs_angle_  = 0;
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
    // 类型 2 角度在 ±720° 窗口内周期回绕，这里通过跨边界检测累计圈数。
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
        (void)write_param(kIqRef, iq);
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
                                 -range_.velocity_rad_s, range_.velocity_rad_s);

    if (maxi != kNoLimit)
    {
        if (!std::isfinite(maxi))
            return;
        const float limit_cur = std::clamp(std::fabs(maxi), 0.0f, range_.current_a);
        // 限幅未受理时不发参考，避免以旧限幅执行新目标。
        if (!accepted(write_param(kLimitCur, limit_cur)))
            return;
    }
    (void)write_param(kSpdRef, rps);
}

void RobStrideMotor::setInternalPosition(const float pos, const float maxv)
{
    if (cfg_.mode != Mode::Pos)
        return;

    // loc_ref 为 float 弧度，不是类型 1 的 16 位角度字段，因此不套用 ±4π 窗口。
    const float pos_rad = to_motor_rad(pos);
    if (!std::isfinite(pos_rad))
        return;

    if (maxv != kNoLimit)
    {
        if (!std::isfinite(maxv))
            return;
        const float limit_spd = std::clamp(RPM2RPS(std::fabs(maxv)) * cfg_.reduction_rate, 0.0f,
                                           range_.velocity_rad_s);
        // 限幅未受理时不发参考，避免以旧限幅执行新目标。
        if (!accepted(write_param(kLimitSpd, limit_spd)))
            return;
    }
    (void)write_param(kLocRef, pos_rad);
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
    const float p = to_motor_rad(p_ref);
    const float v = sign_ * DEG2RAD(v_ref) * cfg_.reduction_rate;
    const float t = sign_ * t_ff;
    if (!std::isfinite(p) || !std::isfinite(v) || !std::isfinite(t) || !std::isfinite(kp) ||
        !std::isfinite(kd))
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
    // 只比较目标地址（bit7~0）= 主机 ID：类型 2、17、21 的编号无法用同一掩码单独选出，
    // 通信类型、电机 ID 与故障 / 状态位均由回调过滤。
    // can_driver2 的 index 语义随后端而定：bxCAN 为 filter bank 编号，FDCAN 为扩展 ID
    // 过滤器数组内的 element 下标，两者不可互换。命中帧写入 FIFO0（与 DM 一致）。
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
    // ID bit15~8 保留主机 CAN_ID（手册样例代码误清零，以 4.1 表为准）；数据区全 0。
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

bsp::can::SendResult RobStrideMotor::writeMode() const
{
    const auto value = cfg_.mode == Mode::Pos ? range_.csp_mode : static_cast<uint8_t>(cfg_.mode);
    return write_param(kRunMode, value);
}

bsp::can::SendResult RobStrideMotor::send(const uint32_t id, const uint8_t (&data)[8]) const
{
    const bsp::can::FrameHeader header{ .id      = id,
                                        .id_type = bsp::can::IdType::Extended,
                                        .format  = bsp::can::FrameFormat::Classic,
                                        .type    = bsp::can::FrameType::Data };
    return cfg_.can.send({ header, data });
}

bsp::can::SendResult RobStrideMotor::write_param(const uint16_t index, const float value) const
{
    // Byte0~1 index 小端，Byte2~3 为 0，Byte4~7 为 IEEE-754 单精度小端。
    const auto    raw     = std::bit_cast<uint32_t>(value);
    const uint8_t data[8] = { static_cast<uint8_t>(index),     static_cast<uint8_t>(index >> 8),
                              0,
                              0,
                              static_cast<uint8_t>(raw),       static_cast<uint8_t>(raw >> 8),
                              static_cast<uint8_t>(raw >> 16), static_cast<uint8_t>(raw >> 24) };
    return send(make_id(kParamWrite, cfg_.master_id, cfg_.motor_id), data);
}

bsp::can::SendResult RobStrideMotor::write_param(const uint16_t index, const uint8_t value) const
{
    // 1 字节参数放在 Byte4。
    const uint8_t data[8] = {
        static_cast<uint8_t>(index), static_cast<uint8_t>(index >> 8), 0, 0, value, 0, 0, 0
    };
    return send(make_id(kParamWrite, cfg_.master_id, cfg_.motor_id), data);
}

} // namespace motors
