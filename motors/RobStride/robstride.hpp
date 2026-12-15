/**
 * @file    robstride.hpp
 * @date    2026-12-15
 * @brief   灵足 RobStride 关节电机驱动
 */
#pragma once
#include "can_driver.hpp"
#include "motor_if.hpp"
#include "watchdog.hpp"

#include <atomic>
#include <cstdint>
#include <optional>

namespace motors {

    /**
     * @brief 灵足（RobStride）关节电机驱动对象
     *
     * 使用私有 CAN 2.0 协议：Classic 扩展帧（29 位 ID），8 字节数据区。扩展 ID 布局为
     * bit28~24 通信类型 | bit23~8 数据区 2 | bit7~0 目标地址。
     *
     * 驱动支持四种驱动器运行模式：
     * - MIT（运控模式，通信类型 1 五元组）
     * - 内部位置（CSP，参数 loc_ref + limit_spd）
     * - 内部速度（参数 spd_ref + limit_cur）
     * - 电流（参数 iq_ref）
     *
     * 协议角度 / 速度 / 力矩均为电机输出轴口径，电机内部减速已含在反馈中；`reduction_rate`
     * 只用于电机之外再接的减速机构。
     *
     * 与 DM 不同，灵足协议不需要心跳：`CAN_TIMEOUT` 默认关闭，本驱动也不在取得控制权时
     * 隐式使能。使能、失能、清故障和写运行模式都由宿主显式调用；空闲时在线检测靠宿主
     * 周期发请求（如 `readParam()`）换取应答，或在支持的固件上开启主动上报（通信类型 24，
     * 本地 RS03 手册没有该类型，新版 RS03 需固件 0.3.1.41 以上），驱动不发送类型 24。
     *
     * 接收的电机应答有三种：类型 2 反馈、类型 17 参数读取应答、类型 21 故障反馈。
     *
     * 反馈通过 `bsp::can::Can` 的成员回调接收：构造时即向 `cfg.can` 注册 `on_can`，因此
     * 本对象必须在 `Can::start()` 之前构造，并存活到该总线不再使用（can_driver2 没有注销
     * 接口）。对象禁止复制与移动，避免回调借用旧地址。
     */
    class RobStrideMotor : public IMotor {
      public:
        /**
         * @brief 已封装的灵足电机型号
         */
        enum class Type {
            RS03, ///< 力矩 ±60 Nm，速度 ±20 rad/s
            RS05, ///< 力矩 ±5.5 Nm，速度 ±50 rad/s
            RS06, ///< 力矩 ±36 Nm，速度 ±50 rad/s

            MotorTypeCount, ///< 类型计数，占位用
        };
        /**
         * @brief 驱动器运行模式
         *
         * 这里不是 MCU 侧控制器模式，而是驱动器参数 run_mode 当前的取值。`Pos` 写入
         * run_mode 的编号随型号而定（RS03 为 1，RS05/RS06 为 5），因此不直接转换。
         */
        enum class Mode : uint8_t {
            MIT = 0, ///< 运控模式
            Pos = 1, ///< 位置模式（CSP）
            Vel = 2, ///< 速度模式
            Cur = 3, ///< 电流模式
        };
        /**
         * @brief 驱动器模式状态（反馈帧 ID bit22~23）
         */
        enum class State : uint8_t {
            Reset = 0, ///< 复位（含失能）
            Cali = 1,  ///< 标定
            Motor = 2, ///< 运行
        };
        /**
         * @brief 类型 2 反馈帧携带的故障摘要位（ID bit16~21，置 1 表示存在该故障）
         *
         * 完整故障码见类型 21 故障反馈帧，即 `faultCode()` 与 FaultCode。
         */
        enum Fault : uint8_t {
            UnderVoltage = 1U << 0,  ///< 欠压
            OverCurrent = 1U << 1,   ///< 过流（RS05/RS06 中文手册称驱动故障）
            OverTemp = 1U << 2,      ///< 过温
            MagEncoder = 1U << 3,    ///< 磁编码故障
            StallOverload = 1U << 4, ///< RS05/RS06 堵转过载；RS03 旧协议为 HALL 编码故障
            Uncalibrated = 1U << 5,  ///< 未标定
        };
        /**
         * @brief 类型 21 故障反馈帧的故障码位（Byte0~3，非 0 表示有故障）
         *
         * bit0~7 与 bit16 在各版本手册中一致。bit8~15 随固件版本不同：本地 RS03 手册为
         * 整段过载故障（LegacyOverload），RS05/RS06 与新版 RS03 手册为 bit14 / bit9 / bit8
         * 三项；驱动不判断固件版本，宿主按电机实际版本选用。
         */
        struct FaultCode {
            enum : uint32_t {
                MotorOverTemp = 1U << 0,       ///< 电机过温（阈值随版本：80 / 135 / 145 ℃）
                DriverChip = 1U << 1,          ///< 驱动芯片故障
                UnderVoltage = 1U << 2,        ///< 欠压
                OverVoltage = 1U << 3,         ///< 过压
                PhaseBOverCurrent = 1U << 4,   ///< B 相电流采样过流
                PhaseCOverCurrent = 1U << 5,   ///< C 相电流采样过流
                EncoderUncalibrated = 1U << 7, ///< 编码器未标定
                PhaseAOverCurrent = 1U << 16,  ///< A 相电流采样过流

                LegacyOverload = 0xFF00U, ///< 本地 RS03 手册：bit15~8 过载故障

                HardwareId = 1U << 8,     ///< RS05/RS06、新版 RS03：硬件识别故障
                PositionInit = 1U << 9,   ///< RS05/RS06、新版 RS03：位置初始化故障
                StallOverload = 1U << 14, ///< RS05/RS06、新版 RS03：堵转过载算法保护
            };
        };
        /**
         * @brief 类型 21 故障反馈帧的告警码位（Byte4~7）
         */
        struct WarningCode {
            enum : uint32_t {
                MotorOverTemp = 1U << 0, ///< 电机过温预警（阈值随版本：75 / 135 ℃）
            };
        };
        /**
         * @brief 类型 17 参数读取应答
         */
        struct ParamReply {
            uint16_t index; ///< 参数 index
            bool ok;        ///< 应答 ID bit23~16 为 00 时读取成功，01 时失败
            uint32_t raw;   ///< Byte4~7 小端组成的原始值；1 字节参数在最低字节
            uint16_t seq;   ///< 应答序号，每收到一帧加 1，用于判断是否为新应答

            /// 按 float 参数解释
            [[nodiscard]] float asFloat() const;
            /// 按 1 字节参数解释
            [[nodiscard]] uint8_t asU8() const { return static_cast<uint8_t>(raw); }
        };

        /**
         * @brief 灵足电机配置
         */
        struct Config {
            bsp::can::Can& can; ///< 所在 CAN 总线（借用，须比本对象长寿）
            uint8_t master_id;  ///< 主机 CAN_ID（请求帧 bit15~8、反馈帧 bit7~0）
            uint8_t motor_id;   ///< 电机 CAN_ID（请求帧 bit7~0、反馈帧 bit15~8）
            Type type;          ///< 电机型号
            Mode mode;          ///< 驱动器运行模式，须与 run_mode 一致（可由 writeMode() 写入）

            float default_angle_zero = 0; ///< 默认零点，理解为零点时电机反馈的展开角度，单位 deg

            bool auto_zero = false;      ///< 上电收够一段稳定反馈后，是否自动把当前角度设为零点
            bool reverse = false;        ///< 是否反转输出方向
            float reduction_rate = 1.0f; ///< 外接减速比（不含电机内置减速）
        };

        explicit RobStrideMotor(const Config& cfg);
        /// 析构不注销 CAN 回调（can_driver2 无 unregister），对象须存活至总线不再使用。
        ~RobStrideMotor() override = default;

        RobStrideMotor(const RobStrideMotor&) = delete;
        RobStrideMotor& operator=(const RobStrideMotor&) = delete;
        RobStrideMotor(RobStrideMotor&&) = delete;
        RobStrideMotor& operator=(RobStrideMotor&&) = delete;

        /**
         * @brief 获取输出轴角度
         * @return 角度，单位 deg（含软件零点、方向与外接减速比）
         */
        [[nodiscard]] float getAngle() const override {
            return abs_angle_;
        }
        /**
         * @brief 获取输出轴角速度
         * @return 速度，单位 rpm
         */
        [[nodiscard]] float getVelocity() const override {
            return velocity_;
        }
        /**
         * @brief 获取反馈力矩
         * @return 电机输出轴力矩，单位 Nm（已按方向取符号，未乘外接减速比）
         */
        [[nodiscard]] float getTorque() const {
            return sign_ * feedback_.torque;
        }
        /**
         * @brief 获取电机温度
         * @return 温度，单位 ℃
         */
        [[nodiscard]] float temperature() const {
            return feedback_.temperature;
        }
        /**
         * @brief 把当前输出角度设置为零点（软件零位，不下发硬件设零）
         */
        void resetAngle() override;

        [[nodiscard]] controllers::ControlMode defaultControlMode() const override {
            switch (cfg_.mode) {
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
         * @brief 解码一帧灵足反馈（通信类型 2）
         * @param data 8 字节数据区
         * @param fault_bits 反馈 ID bit16~21，见 Fault
         * @param state 反馈 ID bit22~23
         */
        void decode(const uint8_t data[8], uint8_t fault_bits, State state);

        [[nodiscard]] bool isConnected() const override {
            return watchdog_.isFed();
        }

        [[nodiscard]] bool supportsCurrent() const override {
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

        [[nodiscard]] InternalVelocitySupportLevel internalVelocitySupportLevel() const override {
            return cfg_.mode == Mode::Vel ? InternalVelocitySupportLevel::RefAndMaxi
                                          : InternalVelocitySupportLevel::NotSupported;
        }
        /**
         * @brief 发送内部速度参考（仅速度模式）
         *
         * `rpm` 为输出轴转速，驱动内部换算成协议要求的电机 rad/s 写入 spd_ref。
         * `maxi` 单位 A，写入 limit_cur；传 kNoLimit 时跳过限幅帧，保留驱动器当前限幅。
         * 带限幅时先发 limit_cur 帧，受理后才发 spd_ref。超出量程时限幅后发送。
         */
        void setInternalVelocity(float rpm, float maxi) override;

        [[nodiscard]] InternalPositionSupportLevel internalPositionSupportLevel() const override {
            return cfg_.mode == Mode::Pos ? InternalPositionSupportLevel::RefAndMaxv
                                          : InternalPositionSupportLevel::NotSupported;
        }
        /**
         * @brief 发送内部位置参考（仅位置模式 CSP）
         *
         * `pos` 为输出轴角度，单位 deg，经软件零点、方向与外接减速比换算成电机 rad 写入
         * loc_ref；loc_ref 是浮点值，不受 MIT 编码窗口限制，机械工作范围由宿主约束。
         * `maxv` 单位 rpm，写入 limit_spd；传 kNoLimit 时跳过限幅帧。带限幅时先发
         * limit_spd 帧，受理后才发 loc_ref。
         */
        void setInternalPosition(float pos, float maxv) override;

        [[nodiscard]] bool supportsInternalMIT() const override {
            return cfg_.mode == Mode::MIT;
        }
        /**
         * @brief 发送 MIT 控制指令（仅 MIT 模式）
         *
         * 当前实现约定：
         * - `p_ref` 使用输出轴 deg，经软件零点与方向换算后须落在电机 ±4π rad 编码窗口内
         * - `v_ref` 使用输出轴 deg/s，是 MIT 五元组的速度项（通常为 `p_ref` 的导数），不是 rpm
         * - `t_ff` 使用电机输出轴 Nm
         * - `kp`、`kd` 为电机侧协议值，量程随型号而定
         *
         * 各量超出协议量程时限幅后发送；任一量非有限时不发送。
         */
        void setInternalMIT(float t_ff, float p_ref, float v_ref, float kp, float kd) override;

        /**
         * @brief 初始化灵足反馈的 CAN 滤波器
         *
         * 配置扩展 ID 掩码 `id1 = master_id`、`id2 = 0xFF`，把目标地址（bit7~0）为该主机 ID
         * 的扩展帧送入 FIFO0，即电机发给主机的类型 2 反馈、类型 17 参数应答与类型 21 故障
         * 反馈。三种类型的编号无法用一个掩码单独选出，因此通信类型、电机 ID 与逐帧变化的
         * 状态位都不参与掩码，由回调再严格匹配。
         *
         * @param can 目标总线（须在 `Can::start()` 之前调用）
         * @param filter_index 过滤器资源编号。bxCAN 为 filter bank 编号，FDCAN 为扩展过滤器
         *                     数组内的 element 下标，两者不可互换。
         * @param master_id 该总线上灵足电机使用的主机 CAN_ID
         * @return can_driver2 状态码；调用方需自行检查
         */
        [[nodiscard]] static bsp::can::Status CAN_FilterInit(
            bsp::can::Can& can, uint32_t filter_index, uint8_t master_id);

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
         * @brief 把 `cfg.mode` 写入驱动器 run_mode（通信类型 18）
         *
         * 手册要求运行中不可切换控制方式，仅在停机时由宿主调用。写入为 RAM 生效、掉电丢失，
         * 不触发保存。
         *
         * @return 帧受理结果；受理不等于总线发送成功
         */
        [[nodiscard]] bsp::can::SendResult writeMode() const;
        /**
         * @brief 发送参数读取请求（通信类型 17），不等待应答
         *
         * 应答在 CAN ISR 中保存，宿主随后用 `paramReply()` 读取，并按 index 与 seq 判断是否为
         * 本次请求的新应答。手册 4.1.12 列出的 0x70xx 参数可读；0x30xx 观测参数（如 faultSta
         * 0x3022）能否用类型 17 读取，手册未明确，需实测。
         *
         * @param index 参数 index
         * @return 帧受理结果；受理不等于总线发送成功，也不代表会收到应答
         */
        [[nodiscard]] bsp::can::SendResult readParam(uint16_t index) const;

        /**
         * @brief 最近一次反馈的驱动器模式状态
         */
        [[nodiscard]] State state() const {
            return feedback_.state;
        }
        /**
         * @brief 最近一次反馈的故障位，见 Fault
         */
        [[nodiscard]] uint8_t faultBits() const {
            return feedback_.fault_bits;
        }
        /**
         * @brief 最近一次类型 21 故障反馈帧的故障码，见 FaultCode；未收到时为 0
         *
         * 只在收到类型 21 帧时更新。手册未说明故障清除后是否会再发全 0 帧，当前故障状态
         * 应结合 `faultBits()` 判断。字节序按小端解析，未经实板确认。
         */
        [[nodiscard]] uint32_t faultCode() const {
            return fault_code_;
        }
        /**
         * @brief 最近一次类型 21 故障反馈帧的告警码，见 WarningCode；未收到时为 0
         *
         * 与 `faultCode()` 分别读取时，二者不保证来自同一帧。
         */
        [[nodiscard]] uint32_t warningCode() const {
            return warning_code_;
        }
        /**
         * @brief 最近一次类型 17 参数读取应答；尚未收到任何应答时为空
         *
         * 可在任务上下文调用；返回的 index、ok、raw、seq 来自同一帧。
         */
        [[nodiscard]] std::optional<ParamReply> paramReply() const;

      private:
        /// 协议满量程，非持续工作额定值或机构安全限位。
        struct Range {
            float velocity_rad_s; ///< 类型 1/2、spd_ref、limit_spd
            float torque_nm;      ///< 类型 1/2
            float kp_max;         ///< 类型 1 Kp
            float kd_max;         ///< 类型 1 Kd
            float current_a;      ///< iq_ref、limit_cur
            uint8_t csp_mode;     ///< 位置模式（CSP）写入 run_mode 的编号
        };

        Config cfg_;         ///< 构造时保存的配置
        const Range& range_; ///< 型号对应的协议量程

        uint32_t feedback_count_ = 0; ///< 反馈计数，用于上电自动清零
        service::Watchdog watchdog_;
        struct {
            float angle{0};       ///< 当前窗口内角度（电机口径），单位 deg
            float velocity{0};    ///< 电机输出轴速度，单位 rpm
            float torque{0};      ///< 电机输出轴力矩，单位 Nm
            float temperature{0}; ///< 电机温度，单位 ℃

            uint8_t fault_bits{0};     ///< 故障位
            State state{State::Reset}; ///< 驱动器模式状态

            int32_t count{0}; ///< 窗口回绕计数，用于展开成连续角度
        } feedback_{};
        float angle_zero_{0};      ///< 零点对应的电机展开角度，单位 deg
        float inv_reduction_rate_; ///< 外接减速比倒数

        float abs_angle_ = 0; ///< 输出轴绝对角度，单位 deg
        float velocity_ = 0;  ///< 输出轴速度，单位 rpm

        float sign_; ///< 方向符号，正转为 1，反转为 -1

        uint32_t fault_code_ = 0;   ///< 类型 21 故障码，仅 CAN ISR 写
        uint32_t warning_code_ = 0; ///< 类型 21 告警码，仅 CAN ISR 写

        // 类型 17 应答由 CAN ISR 写、任务读。tag = seq(bit31~17) | ok(bit16) | index(bit15~0)；
        // ISR 先写 value 再写 tag，读者前后两次读到同一 tag 即说明 value 属于该应答。
        static_assert(std::atomic<uint32_t>::is_always_lock_free);
        std::atomic<uint32_t> param_tag_{0};
        std::atomic<uint32_t> param_value_{0};

        /**
         * @brief CAN 接收回调，由 `Can` 在 ISR 上下文广播调用
         *
         * 只消费本对象自己的合法应答：Classic 扩展数据帧、8 字节负载，电机 ID（bit15~8）与
         * 主机 ID（bit7~0）都与配置一致，且通信类型为 2、17 或 21。任一合法应答都喂狗。
         */
        void on_can(const bsp::can::FrameView& frame) noexcept;
        /**
         * @brief 保存类型 17 参数读取应答（仅在 ISR 上下文调用）
         */
        void on_param_reply(uint32_t id, const uint8_t data[8]) noexcept;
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
         */
        [[nodiscard]] float to_motor_rad(float deg) const;

        /**
         * @brief 发送一帧 Classic 扩展数据帧
         */
        [[nodiscard]] bsp::can::SendResult send(uint32_t id, const uint8_t (&data)[8]) const;
        /**
         * @brief 写入 float 参数（通信类型 18，掉电丢失）
         */
        [[nodiscard]] bsp::can::SendResult write_param(uint16_t index, float value) const;
        /**
         * @brief 写入 1 字节参数（通信类型 18，掉电丢失）
         */
        [[nodiscard]] bsp::can::SendResult write_param(uint16_t index, uint8_t value) const;
    };

} // namespace motors
