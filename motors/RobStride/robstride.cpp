/**
 * @file    robstride.cpp
 * @date    2026-12-15
 * @brief   灵足 RobStride 关节电机驱动实现
 *
 * 这里实现了：
 * - 类型 2 反馈帧的接收过滤与解码（成员回调，由 `bsp::can::Can` 在 ISR 广播）
 * - 反馈数据到输出轴物理量的换算、圈数展开与软件归零
 * - MIT / 位置(CSP) / 速度 / 电流各模式的指令打包与合法性校验
 * - 显式使能、停止、清故障与运行模式写入
 */
#include "robstride.hpp"

#include "can_driver.hpp"

#include <cmath>

namespace motors
{

namespace
{
// 角度/转速单位换算（精确常量，避免重复除法）
constexpr float kDegPerRad  = 180.0f / robstride::kPi;
constexpr float kRadPerDeg  = robstride::kPi / 180.0f;
constexpr float kRadPerRpm  = 2.0f * robstride::kPi / 60.0f;
constexpr float kRpmPerRad_s = 60.0f / (2.0f * robstride::kPi);

/// 反馈角度窗口半跨度（4.1 表 ±4π rad → ±720°），全跨度 1440°
constexpr float kHalfSpanDeg = robstride::kPosMaxRad * kDegPerRad;

/// 帧受理：写入硬件或软件队列即视为受理，均不保证总线物理发送成功
[[nodiscard]] constexpr bool accepted(const bsp::can::SendResult r) noexcept
{
    return r == bsp::can::SendResult::Submitted || r == bsp::can::SendResult::Queued ||
           r == bsp::can::SendResult::ReplacedOldest;
}
} // namespace

RobStrideMotor::RobStrideMotor(const Config& cfg) :
    cfg_(cfg), profile_(profileFor(cfg.type)), sign_(cfg.reverse ? -1.0f : 1.0f)
{
    if (!profile_)
    {
        Error_Handler();
        return;
    }
    // 借用回调：本对象必须在 Can::start() 之前构造，并存活到该总线不再使用。
    if (cfg_.can.register_callback<&RobStrideMotor::on_can>(*this) != bsp::can::Status::Ok)
        Error_Handler();
}

void RobStrideMotor::on_can(const bsp::can::FrameView& frame) noexcept
{
    // 反馈为经典扩展数据帧；硬件过滤器不比较 RTR 与负载长度，在此严格验帧。
    if (frame.header.id_type != bsp::can::IdType::Extended ||
        frame.header.format != bsp::can::FrameFormat::Classic ||
        frame.header.type != bsp::can::FrameType::Data)
        return;

    // 类型 2 严格地址验帧：类型、电机 CAN_ID（bit8~15）、主机 CAN_ID（bit7~0）全匹配。
    const auto fb = robstride::decode_feedback(*profile_, frame.header.id, frame.data,
                                               cfg_.motor_id, cfg_.master_id);
    if (!fb)
        return;

    decode(*fb);
}

void RobStrideMotor::decode(const robstride::Feedback& fb) noexcept
{
    const float raw_deg = fb.angle_rad * kDegPerRad;

    // 按 ±720° 窗口回绕累计圈数；要求相邻有效帧实际转角小于半跨度，首帧不检测。
    if (has_feedback_)
    {
        const float delta = raw_deg - feedback_angle_deg_;
        if (delta < -kHalfSpanDeg)
            wrap_count_++;
        else if (delta > kHalfSpanDeg)
            wrap_count_--;
    }
    feedback_angle_deg_ = raw_deg;
    has_feedback_       = true;
    const float angle = static_cast<float>(wrap_count_) * (2.0f * kHalfSpanDeg) + raw_deg;

    // 协议本身即输出轴口径，不再折算内置减速比。
    motor_angle_deg_.store(angle, std::memory_order_relaxed);
    velocity_rpm_.store(sign_ * fb.velocity_rad_s * kRpmPerRad_s, std::memory_order_relaxed);
    torque_nm_.store(sign_ * fb.torque_nm, std::memory_order_relaxed);
    temperature_c_.store(fb.temperature_c, std::memory_order_relaxed);
    fault_bits_.store(fb.fault_bits, std::memory_order_relaxed);
    drive_state_.store(fb.drive_state, std::memory_order_relaxed);
    watchdog_.feed();
}

void RobStrideMotor::resetAngle()
{
    angle_zero_ = motor_angle_deg_.load(std::memory_order_relaxed);
}

void RobStrideMotor::setCurrent(const float current)
{
    switch (cfg_.mode)
    {
    case Mode::MIT:
    {
        // 力矩输入（Nm）：运控帧退化为纯力矩（Kp=Kd=0 时 p/v 项不产生力矩）。
        const auto frame =
                robstride::encode_mit(*profile_, cfg_.motor_id, sign_ * current, 0, 0, 0, 0);
        if (frame)
            (void)send(*frame);
        break;
    }
    case Mode::Cur:
        // 电流输入（A）：写电机侧 q 轴电流，不做力矩换算。
        if (robstride::in_range(current, -profile_->current_a, profile_->current_a))
            (void)writeParamF32(robstride::ParamIndex::IqRef, sign_ * current);
        break;
    default:
        return; // 模式不符：无效不发
    }
}

void RobStrideMotor::setInternalVelocity(const float rpm, const float maxi)
{
    if (cfg_.mode != Mode::Vel)
        return;

    const float ref_rad_s = sign_ * rpm * kRadPerRpm;
    if (!robstride::in_range(ref_rad_s, -profile_->velocity_rad_s, profile_->velocity_rad_s))
        return;

    if (maxi != kNoLimit)
    {
        if (!robstride::in_range(maxi, 0.0f, profile_->current_a))
            return;
        if (!accepted(writeParamF32(robstride::ParamIndex::LimitCur, maxi)))
            return;
    }
    (void)writeParamF32(robstride::ParamIndex::SpdRef, ref_rad_s);
}

void RobStrideMotor::setInternalPosition(const float pos, const float maxv)
{
    if (cfg_.mode != Mode::Pos)
        return;

    // 4.1.12 的 loc_ref 为 float，不是类型 1 的 16 位角度字段。
    const float ref_rad = kRadPerDeg * toMotorDeg(pos);
    if (!std::isfinite(ref_rad))
        return;

    if (maxv != kNoLimit)
    {
        const float maxv_rad_s = maxv * kRadPerRpm;
        if (!robstride::in_range(maxv_rad_s, 0.0f, profile_->velocity_rad_s))
            return;
        if (!accepted(writeParamF32(robstride::ParamIndex::LimitSpd, maxv_rad_s)))
            return;
    }
    (void)writeParamF32(robstride::ParamIndex::LocRef, ref_rad);
}

void RobStrideMotor::setInternalMIT(const float t_ff, const float p_ref, const float v_ref,
                                    const float kp, const float kd)
{
    if (cfg_.mode != Mode::MIT)
        return;

    // p_ref 经软件零点与方向映射后进 ±4π rad 窗口；v_ref 是 MIT 速度项（p_ref 的
    // 导数语义），按 deg/s -> rad/s 换算，不走 rpm。任一量越界则整帧不发。
    const auto frame = robstride::encode_mit(*profile_, cfg_.motor_id, sign_ * t_ff,
                                             kRadPerDeg * toMotorDeg(p_ref),
                                             sign_ * v_ref * kRadPerDeg, kp, kd);
    if (frame)
        (void)send(*frame);
}

bsp::can::SendResult RobStrideMotor::enable()
{
    return send(robstride::encode_enable(cfg_.master_id, cfg_.motor_id));
}

bsp::can::SendResult RobStrideMotor::stop()
{
    return send(robstride::encode_stop(cfg_.master_id, cfg_.motor_id, false));
}

bsp::can::SendResult RobStrideMotor::clearFault()
{
    return send(robstride::encode_stop(cfg_.master_id, cfg_.motor_id, true));
}

bsp::can::SendResult RobStrideMotor::writeMode()
{
    const auto value = cfg_.mode == Mode::Pos ? profile_->csp_mode
                                              : static_cast<std::uint8_t>(cfg_.mode);
    return writeParamU8(robstride::ParamIndex::RunMode, value);
}

bsp::can::SendResult RobStrideMotor::send(const robstride::TxFrame& frame) const
{
    const bsp::can::FrameHeader header{ .id      = frame.id,
                                        .id_type = bsp::can::IdType::Extended,
                                        .format  = bsp::can::FrameFormat::Classic,
                                        .type    = bsp::can::FrameType::Data };
    return cfg_.can.send({ header, frame.payload });
}

bsp::can::SendResult RobStrideMotor::writeParamF32(const robstride::ParamIndex index,
                                                   const float                 value) const
{
    return send(robstride::encode_param_write_f32(cfg_.master_id, cfg_.motor_id, index, value));
}

bsp::can::SendResult RobStrideMotor::writeParamU8(const robstride::ParamIndex index,
                                                  const std::uint8_t          value) const
{
    return send(robstride::encode_param_write_u8(cfg_.master_id, cfg_.motor_id, index, value));
}

} // namespace motors
