/**
 * @file    gpmd.cpp
 * @author  Fang_Shuohan
 * @date    2026-12-2
 * @brief   自研电调驱动实现
 *
 * 对gpmd.hpp的实现
 * 具体到实现来说，我们与自研电调的交互只需要知道请求帧数据和反馈帧数据段协议即可
 * 请求帧数据段格式：8字节数据帧，byte 0：控制模式；byte 1-4：大端float，目标值，停止模式下忽略；byte 5-7:保留，目前版本忽略
 * 反馈帧数据段格式：16字节数据帧，byte 0：当前控制模式；byte 1-4：大端float，机械速度，rpm；byte 5-8：大端float，累计机械位置，deg；byte 9-12：大端float，q轴电流，A；剩余字节保留，不反馈信息，目前全为0
 */

#include "gpmd.hpp"

#include <bit>
#include <cstddef>

namespace motors
{
GPMD::GPMD(const Config& cfg) : cfg_(cfg)
{
    if (cfg_.can.register_callback<&GPMD::decode>(*this) != bsp::can::Status::Ok)
        Error_Handler();
}

float GPMD::getAngle() const
{
    return angle_deg_ - angle_zero_deg_;
}

float GPMD::getVelocity() const
{
    return velocity_rpm_;
}

float GPMD::getCurrent() const
{
    return current_a_;
}

void GPMD::resetAngle()
{
    angle_zero_deg_ = angle_deg_;
}

bool GPMD::isConnected() const
{
    return watchdog_.isFed();
}

void GPMD::decode(const bsp::can::FrameView& frame) noexcept
{    
    watchdog_.feed();

    const auto& header = frame.header;
    if (header.id != cfg_.id ||
        header.id_type != bsp::can::IdType::Standard ||
        header.format != bsp::can::FrameFormat::Fd ||
        header.type != bsp::can::FrameType::Data ||
        frame.data.size() != 16)
    {
        return;
    }

    const auto data = frame.data;
    const auto read_float = [data](std::size_t offset) {
        const std::uint32_t bits =
            (std::uint32_t{data[offset]}     << 24) |
            (std::uint32_t{data[offset + 1]} << 16) |
            (std::uint32_t{data[offset + 2]} <<  8) |
             std::uint32_t{data[offset + 3]};
        return std::bit_cast<float>(bits);
    };

    // Byte 0 为模式。速度、累计角度和电流分别从 Byte 1、5、9 开始。
    velocity_rpm_ = read_float(1);
    angle_deg_ = read_float(5);
    current_a_ = read_float(9);
    ++feedback_count_;
}

void GPMD::setCurrent(float current_a)
{
    const auto bits = std::bit_cast<std::uint32_t>(current_a);
    const std::uint8_t data[8] = {
        static_cast<std::uint8_t>(Mode::CurrentControl),
        static_cast<std::uint8_t>(bits >> 24),
        static_cast<std::uint8_t>(bits >> 16),
        static_cast<std::uint8_t>(bits >> 8),
        static_cast<std::uint8_t>(bits),
    };

    (void)cfg_.can.send({
        {.id = cfg_.id, .format = bsp::can::FrameFormat::Fd, .bit_rate_switch = true},
        data,
    });
}

void GPMD::setInternalVelocity(float rpm, float /*maxi*/)
{
    const auto bits = std::bit_cast<std::uint32_t>(rpm);
    const std::uint8_t data[8] = {
        static_cast<std::uint8_t>(Mode::SpeedControl),
        static_cast<std::uint8_t>(bits >> 24),
        static_cast<std::uint8_t>(bits >> 16),
        static_cast<std::uint8_t>(bits >> 8),
        static_cast<std::uint8_t>(bits),
    };

    (void)cfg_.can.send({
        {.id = cfg_.id, .format = bsp::can::FrameFormat::Fd, .bit_rate_switch = true},
        data,
    });
}

void GPMD::setInternalPosition(float pos_deg, float /*maxv*/)
{
    const float target_deg =
        pos_deg + angle_zero_deg_;
    const auto bits = std::bit_cast<std::uint32_t>(target_deg);
    const std::uint8_t data[8] = {
        static_cast<std::uint8_t>(Mode::PositionControl),
        static_cast<std::uint8_t>(bits >> 24),
        static_cast<std::uint8_t>(bits >> 16),
        static_cast<std::uint8_t>(bits >> 8),
        static_cast<std::uint8_t>(bits),
    };

    (void)cfg_.can.send({
        {.id = cfg_.id, .format = bsp::can::FrameFormat::Fd, .bit_rate_switch = true},
        data,
    });
}

void GPMD::setReady()
{
    constexpr std::uint8_t data[8] = {static_cast<std::uint8_t>(Mode::Ready)};

    (void)cfg_.can.send({
        {.id = cfg_.id, .format = bsp::can::FrameFormat::Fd, .bit_rate_switch = true},
        data,
    });
}

bsp::can::Status GPMD::CAN_FilterInit(
    bsp::can::Can& can, std::uint32_t filter_index, std::uint16_t id)
{
    return can.configure_filter(bsp::can::IdFilter{
        .index = filter_index,
        .id1 = id,
        .id2 = 0x7FF,
    });
}
} // namespace motors