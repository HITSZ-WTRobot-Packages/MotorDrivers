/**
 * @file    gpmd.hpp
 * @author  Fang_Shuohan
 * @date    2026-12-2
 * @brief   自研电调驱动实现
 *
 * GPMD为WTR自研电调，用来和编码器配套驱动一些裸电机，但一般不用来驱动DJI，DM等成品电机
 * 本驱动使用注意事项：
 * 1.目前自研电调对外只开放了传入电机ID的接口，所以我们构建对象的时候也只需要传入挂载的CAN总线和电调ID即可
 * 2.如果需要修改位置，速度，电流环三环PID参数，需要使用配套的上位机，无法通过本驱动进行直接修改
 * 3.在使用自研电调驱动电机前，应使用配套的上位机先进行参数校准
 * 4.目前自研电调只能使用FDCAN（仲裁段1M，数据段5M）进行控制
 * 5.与其他电调不同，自研电调不需要在构建的时候指定控制模式。电调自身会在收到不同的请求帧时根据帧内容自行切换控制模式。
 * 这也意味着你可以同时构建速度控制器和位置控制器，并同时持有该电调对象。
 * 6.当然，如果你觉得每次改PID参数都要到上位机中去修改很麻烦的话，也可以直接在构建控制器的时候使用ExternalPID模式，这样控制器会自己进行PID计算并通过电调的电流模式控制电机
 */

#pragma once

#include "can_driver.hpp"
#include "motor_if.hpp"
#include "watchdog.hpp"

#include <cstdint>

namespace motors
{
class GPMD final : public IMotor
{
public:
    enum class Mode
    {
        Ready           = 1,        //停止态
        PositionControl = 2,        //位置控制
        SpeedControl    = 3,        //速度控制
        CurrentControl  = 4,        //电流控制
        Fault           = 5,        //保留
    };

    struct Config
    {
        bsp::can::Can& can;
        std::uint16_t id; // 电调的 11 位标准 ID
    };

    explicit GPMD(const Config& cfg);

    GPMD(const GPMD&) = delete;
    GPMD& operator=(const GPMD&) = delete;
    GPMD(GPMD&&) = delete;
    GPMD& operator=(GPMD&&) = delete;

    float getAngle() const override;            // 相对本地零点，deg
    float getVelocity() const override;         // 机械速度，rpm
    float getCurrent() const;                   // q 轴电流，A
    bool isConnected() const override;

    bool supportsCurrent() const override
    {
        return true;
    }

    void resetAngle() override;

    void decode(const bsp::can::FrameView& frame) noexcept;

    void setReady();
    void setCurrent(float current_a) override;
    void setInternalVelocity(float rpm, float maxi) override;
    void setInternalPosition(float pos_deg, float maxv) override;

    [[nodiscard]] InternalVelocitySupportLevel internalVelocitySupportLevel() const override
    {
        return InternalVelocitySupportLevel::RefOnly;
    }

    [[nodiscard]] InternalPositionSupportLevel internalPositionSupportLevel() const override
    {
        return InternalPositionSupportLevel::RefOnly;
    }

    static bsp::can::Status CAN_FilterInit(
        bsp::can::Can& can, std::uint32_t filter_index, std::uint16_t id);

private:
    Config cfg_;
    service::Watchdog watchdog_;
    std::uint32_t feedback_count_{0}; // 已解码的反馈帧数
    float angle_deg_{0.0f};
    float angle_zero_deg_{0.0f};
    float velocity_rpm_{0.0f};
    float current_a_{0.0f};
};
} // namespace motors