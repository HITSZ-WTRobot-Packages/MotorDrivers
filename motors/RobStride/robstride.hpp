/**
 * @file    robstride.hpp
 * @date    2026-12-15
 * @brief   灵足 RobStride RS03、RS05、RS06 关节电机驱动
 *
 * 使用私有 CAN 2.0 扩展帧、1 Mbps，协议编解码
 * 见 robstride_protocol.hpp。本类只做反馈解码、能力接口与指令打包，不做通用参数
 * 管理、参数持久化（类型 22）或硬件设零（类型 6）。
 *
 * 单位与口径：
 * - 协议角度/速度/力矩均为负载端（输出轴）口径，电机内部减速已含在反馈中，
 *   驱动不再除减速比；对外统一 deg / rpm / Nm。
 * - 反馈角度按 4.1 表 ±4π rad（±720°）窗口编码，跨边界按回绕累计圈数展开成连续
 *   角度（与 DJI/DM 同法）；若实测为饱和截断而非回绕，需按实测调整。
 * - 软件零点：`resetAngle()` 把当前输出轴角度定为 0。位置类参考（loc_ref、MIT 的
 *   p_ref）使用相同零点和方向。只有 MIT 参考受 ±720° 编码窗口限制，软件归零
 *   不扩展此窗口，也不改写电机内部零位。
 *
 * 模式与管理帧（手册 4.2）：
 * - `cfg_.mode` 固定为对象选定的运行模式；对应能力接口只在该模式下发帧，模式不符
 *   不发送。切换模式须停机后由宿主重新写入（`writeMode()`），驱动不自动切模式、
 *   不自动使能上电，也不在取得控制权时隐式动作。
 * - 使能（类型 3，保留主机 ID）、停止（类型 4）、清故障（类型 4，Byte[0]=1）均显式
 *   调用；设备真实运行状态以反馈 ID 的模式状态位为准。
 * - 速度/位置指令带限幅参数时（limit_cur / limit_spd），先发限幅帧并确认受理后才发
 *   参考帧，避免限幅失败后仍发出参考。
 *
 * 过滤器由宿主管理：类型 2 反馈 ID 的 bit23~16 携带故障与模式状态、逐帧变化，硬件
 * 掩码须掩掉 bit23~16。建议（IdType::Extended，Mask）：
 * id1 = (0x02U << 24) | (motor_id << 8) | master_id，id2(掩码) = (0x1FU << 24) | 0xFFFFU。
 *
 * 并发约定：CAN ISR 独占跨圈计算，按物理量原子发布；单个 getter 只读一个采样值，
 * 多个 getter 不保证来自同一帧。软件归零、读取角度及控制下发由同一控制上下文串行执行。
 *
 * 生命周期：构造时向 `cfg_.can` 注册成员回调，因此本对象必须在 `Can::start()` 之前
 * 构造，并存活到该总线不再使用（can_driver2 无注销接口）。对象禁止复制与移动。
 */
#pragma once
#include "can_driver_types.hpp"
#include "motor_if.hpp"
#include "robstride_protocol.hpp"
#include "watchdog.hpp"

#include <atomic>

namespace bsp::can
{
class Can;
}

namespace motors
{

/**
 * @brief 灵足 RobStride 关节电机驱动对象
 */
class RobStrideMotor final : public IMotor
{
public:
    /**
     * @brief 已封装的灵足电机型号
     */
    enum class Type
    {
        RS03, ///< 本地旧版协议，力矩 ±60 Nm，速度 ±20 rad/s
        RS05, ///< CAN 2.0，力矩 ±5.5 Nm，速度 ±50 rad/s
        RS06, ///< CAN 2.0，力矩 ±36 Nm，速度 ±50 rad/s
    };

    /// 构造时按型号绑定一份只读量程，避免在 CAN ISR 中查表。
    [[nodiscard]] static constexpr const robstride::Profile* profileFor(Type type) noexcept
    {
        switch (type)
        {
        case Type::RS03: return &robstride::kRS03;
        case Type::RS05: return &robstride::kRS05;
        case Type::RS06: return &robstride::kRS06;
        }
        return nullptr;
    }

    /**
     * @brief 驱动逻辑模式，Pos 的线上编号取决于型号，不直接转换为 run_mode。
     */
    enum class Mode : std::uint8_t
    {
        MIT = 0, ///< 运控模式：类型 1 五元组（角度/角速度/Kp/Kd/力矩）
        Pos = 1, ///< 位置模式（CSP）：loc_ref + limit_spd
        Vel = 2, ///< 速度模式：spd_ref + limit_cur
        Cur = 3, ///< 电流模式：iq_ref
    };

    /**
     * @brief RobStride 配置
     */
    struct Config
    {
        bsp::can::Can& can;        ///< 所在 CAN 总线（借用，须比本对象长寿）
        std::uint8_t   master_id;  ///< 主机 CAN_ID，完整 8 位（请求帧 bit15~8、反馈帧 bit7~0）
        std::uint8_t   motor_id;   ///< 电机 CAN_ID，完整 8 位（请求帧 bit7~0、反馈帧 bit8~15）
        Type           type;       ///< 电机型号
        Mode           mode;       ///< 运行模式，须与驱动器 run_mode 一致（由 writeMode() 写入）
        bool           reverse = false; ///< 输出方向取反
    };

    explicit RobStrideMotor(const Config& cfg);
    /// 析构不注销 CAN 回调（can_driver2 无 unregister），对象须存活至总线不再使用。
    ~RobStrideMotor() override = default;

    RobStrideMotor(const RobStrideMotor&)            = delete;
    RobStrideMotor& operator=(const RobStrideMotor&) = delete;
    RobStrideMotor(RobStrideMotor&&)                 = delete;
    RobStrideMotor& operator=(RobStrideMotor&&)      = delete;

    /**
     * @brief 获取输出轴绝对角度
     * @return 角度，单位 deg（含软件零点与方向）
     */
    [[nodiscard]] float getAngle() const override
    {
        return sign_ * (motor_angle_deg_.load(std::memory_order_relaxed) - angle_zero_);
    }
    /**
     * @brief 获取输出轴角速度
     * @return 速度，单位 rpm
     */
    [[nodiscard]] float getVelocity() const override { return velocity_rpm_.load(std::memory_order_relaxed); }
    /**
     * @brief 获取反馈力矩
     * @return 力矩，单位 Nm（输出轴口径）
     */
    [[nodiscard]] float getTorque() const { return torque_nm_.load(std::memory_order_relaxed); }
    /**
     * @brief 获取电机温度
     * @return 温度，单位 ℃（反馈帧 Byte6~7 = ℃×10）
     */
    [[nodiscard]] float temperature() const { return temperature_c_.load(std::memory_order_relaxed); }
    /**
     * @brief 最近一次反馈的故障位（ID bit16~21），见 FeedbackFault
     */
    [[nodiscard]] std::uint8_t faultBits() const { return fault_bits_.load(std::memory_order_relaxed); }
    /**
     * @brief 最近一次反馈的驱动器模式状态（ID bit22~23）
     */
    [[nodiscard]] robstride::DriveState driveState() const
    {
        return drive_state_.load(std::memory_order_relaxed);
    }

    /**
     * @brief 把当前输出轴角度重新定义为零点（软件零位，不下发硬件设零）
     */
    void resetAngle() override;

    [[nodiscard]] bool isConnected() const override { return watchdog_.isFed(); }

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
        case Mode::Cur:
            return controllers::ControlMode::ExternalPID;
        }
        return controllers::ControlMode::ExternalPID;
    }

    /**
     * @brief 是否支持最低层电流 / 力矩输入
     *
     * MIT 与电流模式支持；两种模式下入参物理意义不同，见 `setCurrent()`。
     */
    [[nodiscard]] bool supportsCurrent() const override
    {
        return cfg_.mode == Mode::MIT || cfg_.mode == Mode::Cur;
    }
    /**
     * @brief 下发最低层输出
     * @param current MIT 模式：力矩，单位 Nm（类型 1 纯力矩帧，Kp=Kd=0）；
     *                电流模式：Iq 电流，单位 A（参数 iq_ref，范围见型号 Profile）
     *
     * 模式不符或输入非有限、超出量程时不发送。
     */
    void setCurrent(float current) override;

    [[nodiscard]] InternalVelocitySupportLevel internalVelocitySupportLevel() const override
    {
        return cfg_.mode == Mode::Vel ? InternalVelocitySupportLevel::RefAndMaxi
                                      : InternalVelocitySupportLevel::NotSupported;
    }
    /**
     * @brief 发送内部速度参考（仅速度模式）
     * @param rpm 速度参考，单位 rpm（换算到 rad/s 写入 spd_ref）
     * @param maxi 电流限制，单位 A（写入 limit_cur）；传 kNoLimit 跳过限幅帧，
     *             保留驱动器当前限幅
     *
     * 带限幅时先发 limit_cur 帧并确认受理，再发 spd_ref；限幅未受理则不发参考。
     * 速度参考与方向一致（reverse 时取反）。输入非有限或越界时不发送。
     */
    void setInternalVelocity(float rpm, float maxi) override;

    [[nodiscard]] InternalPositionSupportLevel internalPositionSupportLevel() const override
    {
        return cfg_.mode == Mode::Pos ? InternalPositionSupportLevel::RefAndMaxv
                                      : InternalPositionSupportLevel::NotSupported;
    }
    /**
     * @brief 发送内部位置参考（仅位置模式 CSP）
     * @param pos 位置参考，单位 deg（经软件零点与方向映射后写入 loc_ref）
     * @param maxv 速度限制，单位 rpm（换算到 rad/s 写入 limit_spd）；传 kNoLimit 跳过
     *             限幅帧，保留驱动器当前限幅
     *
     * 带限幅时先发 limit_spd 帧并确认受理，再发 loc_ref；限幅未受理则不发参考。
     * loc_ref 是浮点弧度值，不套用 MIT 编码窗口。机械工作范围由宿主限制。
     */
    void setInternalPosition(float pos, float maxv) override;

    [[nodiscard]] bool supportsInternalMIT() const override { return cfg_.mode == Mode::MIT; }
    /**
     * @brief 发送运控模式控制指令（仅 MIT 模式）
     * @param t_ff 前馈力矩，单位 Nm，量程由型号决定
     * @param p_ref 位置参考，单位 deg（经软件零点与方向映射，映射 ±720°）
     * @param v_ref 速度参考，单位 deg/s（MIT 速度项，p_ref 的导数）
     * @param kp 刚度，按型号量程编码
     * @param kd 阻尼，按型号量程编码
     *
     * 模式不符或任一量非有限、超出量程时不发送。
     */
    void setInternalMIT(float t_ff, float p_ref, float v_ref, float kp, float kd) override;

    /**
     * @brief 发送使能运行帧（通信类型 3）
     * @return 帧受理结果；受理不等于总线发送成功
     */
    [[nodiscard]] bsp::can::SendResult enable();
    /**
     * @brief 发送停止运行帧（通信类型 4，数据区清 0）
     * @return 帧受理结果；受理不等于总线发送成功
     */
    [[nodiscard]] bsp::can::SendResult stop();
    /**
     * @brief 发送清故障帧（通信类型 4，Byte[0]=1）
     * @return 帧受理结果；受理不等于总线发送成功
     */
    [[nodiscard]] bsp::can::SendResult clearFault();
    /**
     * @brief 把 cfg_.mode 写入驱动器 run_mode（通信类型 18）
     *
     * 手册要求运行中不可切换控制方式，仅停机时由宿主调用；驱动不自动切模式。
     * 写入为 RAM 生效、掉电丢失（手册 4.1.9），不触发保存。
     *
     * @return 帧受理结果；受理不等于总线发送成功
     */
    [[nodiscard]] bsp::can::SendResult writeMode();

private:
    Config cfg_;   ///< 构造时保存的配置
    const robstride::Profile* const profile_; ///< 两个方向共享的协议量程
    float  sign_;  ///< 方向符号：正转 1，反转 -1

    service::Watchdog watchdog_; ///< 反馈存活看门狗，收到合法反馈帧即喂食

    // 仅 CAN ISR 访问；首帧不做回绕检测。
    float        feedback_angle_deg_{};
    std::int32_t wrap_count_{};
    bool         has_feedback_{};

    static_assert(std::atomic<float>::is_always_lock_free &&
                  std::atomic<std::uint8_t>::is_always_lock_free &&
                  std::atomic<robstride::DriveState>::is_always_lock_free);
    std::atomic<float>                 motor_angle_deg_{};
    std::atomic<float>                 velocity_rpm_{};
    std::atomic<float>                 torque_nm_{};
    std::atomic<float>                 temperature_c_{};
    std::atomic<std::uint8_t>          fault_bits_{};
    std::atomic<robstride::DriveState> drive_state_{ robstride::DriveState::Reset };
    float angle_zero_{}; ///< 控制上下文独占的软件零点（电机坐标，deg）

    /**
     * @brief CAN 接收回调，由 `Can` 在 ISR 上下文广播调用
     *
     * 只消费类型 2 且电机 ID、主机 ID 严格匹配的反馈帧（见 decode_feedback），
     * 不触碰 HAL。
     */
    void on_can(const bsp::can::FrameView& frame) noexcept;
    /**
     * @brief 把解码后的反馈并入状态（仅在 ISR 上下文调用）
     */
    void decode(const robstride::Feedback& fb) noexcept;

    /**
     * @brief 提交一帧协议数据（Classic 扩展帧；负载借用，返回前已被消费）
     */
    [[nodiscard]] bsp::can::SendResult send(const robstride::TxFrame& frame) const;
    /**
     * @brief 写入 float 参数（通信类型 18），不做量程校验
     */
    [[nodiscard]] bsp::can::SendResult writeParamF32(robstride::ParamIndex index,
                                                     float                 value) const;
    /**
     * @brief 写入 1 字节参数（通信类型 18）
     */
    [[nodiscard]] bsp::can::SendResult writeParamU8(robstride::ParamIndex index,
                                                    std::uint8_t          value) const;

    /**
     * @brief 软件输出轴坐标（deg）→ 电机帧坐标（deg）：叠加软件零点与方向
     */
    [[nodiscard]] float toMotorDeg(const float deg) const { return angle_zero_ + sign_ * deg; }
};

} // namespace motors
