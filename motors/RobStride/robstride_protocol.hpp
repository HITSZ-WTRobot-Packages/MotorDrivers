/**
 * @file    robstride_protocol.hpp
 * @date    2026-12-15
 * @brief   灵足 robStride 关节电机 CAN 协议编解码（板级无关）
 *
 * 依据本地手册《product_manual_robStride03》第 4 章：
 * - CAN 2.0 扩展帧（29 位 ID），经典 8 字节数据区；
 *   ID 布局：bit28~24 通信类型 | bit23~8 数据区 2 | bit7~0 目标地址。
 * - 字节序按帧族区分：类型 1/2 为大端（高字节在前），类型 18 参数为小端。
 *
 * 本头文件只做协议位编解码与量程映射，不依赖 CAN 驱动类、HAL 或板级配置，
 * 全部函数 `constexpr`，可在主机/ARM 上做编译期验证。
 * 所有量程取手册 4.1 表：角度 ±4π rad（±720°，输出轴）、速度 ±20 rad/s、
 * 力矩 ±60 Nm、Kp 0~5000、Kd 0~100、iq ±43 A。
 */
#pragma once

#include <array>
#include <bit>
#include <cstdint>
#include <optional>
#include <span>

namespace motors::robstride
{

inline constexpr float kPi = 3.14159265358979323846f;

/**
 * @brief 通信类型（扩展帧 ID bit28~24，手册 4.1）
 *
 * 手册另有 0 获取设备 ID、6 设机械零位、7 改 CAN_ID、17 参数读取、
 * 21 故障反馈、22 数据保存，本驱动不使用，故不在列。
 */
enum class CommType : std::uint8_t
{
    MitCmd     = 1,  ///< 运控模式电机控制指令（力矩在 ID bit23~8，数据区大端）
    Feedback   = 2,  ///< 电机反馈数据（ID bit8~23 携带状态，数据区大端）
    Enable     = 3,  ///< 电机使能运行
    Stop       = 4,  ///< 电机停止运行（Byte[0]=1 时清故障）
    ParamWrite = 18, ///< 单个参数写入（掉电丢失，数据区小端）
};

/**
 * @brief 参数 index（手册 4.1.12 子集，本驱动用到的 6 项）
 */
enum class ParamIndex : std::uint16_t
{
    RunMode   = 0x7005, ///< 运行模式，uint8：0 运控 / 1 位置(CSP) / 2 速度 / 3 电流
    IqRef     = 0x7006, ///< 电流模式 Iq 指令，float，±43 A
    SpdRef    = 0x700A, ///< 速度模式转速指令，float，±20 rad/s
    LocRef    = 0x7016, ///< 位置模式角度指令，float，rad
    LimitSpd  = 0x7017, ///< 位置模式速度限制，float，0~20 rad/s
    LimitCur  = 0x7018, ///< 速度/位置模式电流限制，float，0~43 A
};

// ---- 4.1 表映射量程（输出轴口径，电机内部 9:1 已含在反馈中）----
inline constexpr float kPosMinRad       = -4.0f * kPi; ///< 目标/当前角度下限（-4π rad = -720°）
inline constexpr float kPosMaxRad       = 4.0f * kPi;  ///< 目标/当前角度上限（+4π rad = +720°）
inline constexpr float kVelMaxRad_s     = 20.0f;      ///< 目标/当前角速度上限，rad/s
inline constexpr float kTorqueMaxNm     = 60.0f;      ///< 目标/当前力矩上限，Nm
inline constexpr float kKpMax           = 5000.0f;    ///< MIT 刚度上限
inline constexpr float kKdMax           = 100.0f;     ///< MIT 阻尼上限
inline constexpr float kIqMaxA          = 43.0f;      ///< iq_ref 上限，A
inline constexpr float kLimitCurMaxA    = 43.0f;      ///< limit_cur 上限，A
inline constexpr float kLimitSpdMaxRad_s = 20.0f;     ///< limit_spd 上限，rad/s

/**
 * @brief 反馈故障位（类型 2 反馈 ID bit16~21，0 无 1 有）
 */
enum class FeedbackFault : std::uint8_t
{
    None         = 0,
    UnderVoltage = 1U << 0, ///< ID bit16 欠压故障
    OverCurrent  = 1U << 1, ///< ID bit17 过流
    OverTemp     = 1U << 2, ///< ID bit18 过温
    MagEncoder   = 1U << 3, ///< ID bit19 磁编码故障
    HallEncoder  = 1U << 4, ///< ID bit20 HALL 编码故障
    Uncalibrated = 1U << 5, ///< ID bit21 未标定
};

/**
 * @brief 驱动器模式状态（类型 2 反馈 ID bit22~23）
 */
enum class DriveState : std::uint8_t
{
    Reset = 0, ///< Reset 模式（复位，含失能）
    Cali  = 1, ///< Cali 模式（标定）
    Motor = 2, ///< Motor 模式（运行）
};

/**
 * @brief 类型 2 反馈帧解码结果（输出轴口径）
 */
struct Feedback
{
    float        angle_rad;      ///< 当前角度，rad（映射 ±4π rad）
    float        velocity_rad_s; ///< 当前角速度，rad/s（映射 ±20 rad/s）
    float        torque_nm;      ///< 当前力矩，Nm（映射 ±60 Nm）
    float        temperature_c;  ///< 当前温度，℃（Byte6~7 = ℃×10）
    std::uint8_t fault_bits;     ///< 故障位，见 FeedbackFault
    DriveState   drive_state;    ///< 模式状态，见 DriveState
};

/**
 * @brief 一帧待发送的协议数据：29 位扩展 ID + 8 字节数据区
 *
 * 与 CAN 驱动类解耦，由调用方转成 `bsp::can::FrameView` 提交。
 */
struct TxFrame
{
    std::uint32_t               id{};      ///< 29 位扩展帧 ID
    std::array<std::uint8_t, 8> payload{}; ///< 8 字节数据区
};

/**
 * @brief 组装 29 位扩展帧 ID
 * @param type   通信类型（bit28~24）
 * @param data   数据区 2（bit23~8），如运控力矩编码、主机 CAN_ID
 * @param target 目标地址（bit7~0）
 */
[[nodiscard]] constexpr std::uint32_t make_id(const CommType type, const std::uint16_t data,
                                              const std::uint8_t target) noexcept
{
    return (static_cast<std::uint32_t>(type) << 24) | (static_cast<std::uint32_t>(data) << 8) |
           target;
}

/**
 * @brief 物理量 → 16 位编码（0~65535 线性映射到 [min, max]，取整截断）
 * @return 编码值；x 为 NaN/Inf 或越界时返回 `std::nullopt`（调用方不得发送）
 */
[[nodiscard]] constexpr std::optional<std::uint16_t> quantize(const float x, const float min,
                                                              const float max) noexcept
{
    if (!(x >= min && x <= max)) // NaN 比较恒为 false，一并排除
        return std::nullopt;
    // 先归一化，保证量程上端点恰好编码为 0xFFFF。
    const float normalized = (x - min) / (max - min);
    return static_cast<std::uint16_t>(normalized * 65535.0f);
}

/**
 * @brief 16 位编码 → 物理量（`quantize` 的逆映射）
 */
[[nodiscard]] constexpr float dequantize(const std::uint16_t code, const float min,
                                         const float max) noexcept
{
    return min + (static_cast<float>(code) / 65535.0f) * (max - min);
}

/**
 * @brief 判断 x 是否落在 [min, max]（NaN/Inf 一并排除）
 */
[[nodiscard]] constexpr bool in_range(const float x, const float min, const float max) noexcept
{
    return x >= min && x <= max;
}

/**
 * @brief 编码运控模式电机控制指令（通信类型 1，手册 4.1.2）
 *
 * 力矩编码放 ID bit23~8；数据区 Byte0~7 依次为目标角度、目标角速度、Kp、Kd，
 * 各 16 位，大端（高字节在前）。
 *
 * @param motor_id    目标电机 CAN_ID（bit7~0）
 * @param torque_nm   力矩，Nm（映射 ±60）
 * @param pos_rad     目标角度，rad（映射 ±4π）
 * @param vel_rad_s   目标角速度，rad/s（映射 ±20）
 * @param kp          刚度（映射 0~5000）
 * @param kd          阻尼（映射 0~100）
 * @return 编码结果；任一量非有限或超出量程返回 `std::nullopt`（无效不发）
 */
[[nodiscard]] constexpr std::optional<TxFrame> encode_mit(const std::uint8_t  motor_id,
                                                          const float         torque_nm,
                                                          const float         pos_rad,
                                                          const float         vel_rad_s,
                                                          const float         kp,
                                                          const float         kd) noexcept
{
    const auto t   = quantize(torque_nm, -kTorqueMaxNm, kTorqueMaxNm);
    const auto p   = quantize(pos_rad, kPosMinRad, kPosMaxRad);
    const auto v   = quantize(vel_rad_s, -kVelMaxRad_s, kVelMaxRad_s);
    const auto kpc = quantize(kp, 0.0f, kKpMax);
    const auto kdc = quantize(kd, 0.0f, kKdMax);
    if (!t || !p || !v || !kpc || !kdc)
        return std::nullopt;

    return TxFrame{ make_id(CommType::MitCmd, *t, motor_id),
                    { static_cast<std::uint8_t>(*p >> 8),   static_cast<std::uint8_t>(*p),
                      static_cast<std::uint8_t>(*v >> 8),   static_cast<std::uint8_t>(*v),
                      static_cast<std::uint8_t>(*kpc >> 8), static_cast<std::uint8_t>(*kpc),
                      static_cast<std::uint8_t>(*kdc >> 8), static_cast<std::uint8_t>(*kdc) } };
}

/**
 * @brief 编码电机使能运行帧（通信类型 3，手册 4.1.4）
 *
 * ID bit15~8 保留主机 CAN_ID（手册样例代码误清零，以 4.1 表为准）；数据区全 0。
 */
[[nodiscard]] constexpr TxFrame encode_enable(const std::uint8_t master_id,
                                              const std::uint8_t motor_id) noexcept
{
    return { make_id(CommType::Enable, master_id, motor_id), {} };
}

/**
 * @brief 编码电机停止运行帧（通信类型 4，手册 4.1.5）
 *
 * 正常停止数据区清 0；clear_fault 为 true 时 Byte[0]=1 清故障（同一帧语义）。
 */
[[nodiscard]] constexpr TxFrame encode_stop(const std::uint8_t master_id,
                                            const std::uint8_t motor_id,
                                            const bool        clear_fault) noexcept
{
    TxFrame frame{ make_id(CommType::Stop, master_id, motor_id),
                   {} };
    if (clear_fault)
        frame.payload[0] = 1;
    return frame;
}

/**
 * @brief 编码单个参数写入帧（通信类型 18，手册 4.1.9，掉电丢失）
 *
 * Byte0~1 index 小端，Byte2~3 = 0，Byte4~7 float 参数（IEEE-754 单精度）小端。
 * 参数值的合法性由调用方按各自量程校验。
 */
[[nodiscard]] constexpr TxFrame encode_param_write_f32(const std::uint8_t master_id,
                                                       const std::uint8_t motor_id,
                                                       const ParamIndex  index,
                                                       const float       value) noexcept
{
    TxFrame frame{ make_id(CommType::ParamWrite, master_id,
                           motor_id),
                   {} };
    const auto raw = std::bit_cast<std::uint32_t>(value);
    frame.payload[0] = static_cast<std::uint8_t>(static_cast<std::uint16_t>(index));
    frame.payload[1] = static_cast<std::uint8_t>(static_cast<std::uint16_t>(index) >> 8);
    frame.payload[4] = static_cast<std::uint8_t>(raw);
    frame.payload[5] = static_cast<std::uint8_t>(raw >> 8);
    frame.payload[6] = static_cast<std::uint8_t>(raw >> 16);
    frame.payload[7] = static_cast<std::uint8_t>(raw >> 24);
    return frame;
}

/**
 * @brief 编码单个 1 字节参数写入帧（通信类型 18；1 字节数据在 Byte4）
 */
[[nodiscard]] constexpr TxFrame encode_param_write_u8(const std::uint8_t master_id,
                                                      const std::uint8_t motor_id,
                                                      const ParamIndex  index,
                                                      const std::uint8_t value) noexcept
{
    TxFrame frame{ make_id(CommType::ParamWrite, master_id,
                           motor_id),
                   {} };
    frame.payload[0] = static_cast<std::uint8_t>(static_cast<std::uint16_t>(index));
    frame.payload[1] = static_cast<std::uint8_t>(static_cast<std::uint16_t>(index) >> 8);
    frame.payload[4] = value;
    return frame;
}

/**
 * @brief 解码电机反馈数据帧（通信类型 2，手册 4.1.3），严格地址验帧
 *
 * 帧内 ID bit8~15 为当前电机 CAN_ID、bit7~0 为主机 CAN_ID，与请求帧方向相反；
 * 两者必须与本机配置完全一致才接受。数据区 Byte0~7 依次为角度、角速度、力矩、
 * 温度（℃×10），各 16 位大端；温度手册未注明符号，按有符号处理。
 *
 * @param id        29 位扩展帧 ID
 * @param data      8 字节数据区
 * @param motor_id  期望的电机 CAN_ID
 * @param master_id 期望的主机 CAN_ID
 * @return 解码结果；类型不符、地址不符或长度非 8 返回 `std::nullopt`
 */
[[nodiscard]] constexpr std::optional<Feedback>
decode_feedback(const std::uint32_t id, const std::span<const std::uint8_t> data,
                const std::uint8_t motor_id, const std::uint8_t master_id) noexcept
{
    if (data.size() != 8)
        return std::nullopt;
    if ((id >> 24) != static_cast<std::uint32_t>(CommType::Feedback))
        return std::nullopt;
    if (static_cast<std::uint8_t>(id >> 8) != motor_id || static_cast<std::uint8_t>(id) != master_id)
        return std::nullopt;

    const auto code16 = [&data](const std::size_t i) -> std::uint16_t
    {
        return static_cast<std::uint16_t>((static_cast<std::uint16_t>(data[i]) << 8) | data[i + 1]);
    };

    Feedback fb{};
    fb.angle_rad      = dequantize(code16(0), kPosMinRad, kPosMaxRad);
    fb.velocity_rad_s = dequantize(code16(2), -kVelMaxRad_s, kVelMaxRad_s);
    fb.torque_nm      = dequantize(code16(4), -kTorqueMaxNm, kTorqueMaxNm);
    fb.temperature_c  = static_cast<float>(static_cast<std::int16_t>(code16(6))) * 0.1f;
    fb.fault_bits     = static_cast<std::uint8_t>((id >> 16) & 0x3FU);
    fb.drive_state    = static_cast<DriveState>((id >> 22) & 0x03U);
    return fb;
}

} // namespace motors::robstride
