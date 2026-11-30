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
        Ready           = 1,
        PositionControl = 2,
        SpeedControl    = 3,
        CurrentControl  = 4,
        Fault           = 5,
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
    float angle_deg_{0.0f};
    float angle_zero_deg_{0.0f};
    float velocity_rpm_{0.0f};
    float current_a_{0.0f};
};
} // namespace motors