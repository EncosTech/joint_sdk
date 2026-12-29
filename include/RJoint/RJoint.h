// SPDX-FileCopyrightText: 2026 Encos
// SPDX-License-Identifier: MIT

#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>

#include "BaseJoint.h"
#include "JsonSchemaGenerator.h"

namespace encos {

template <typename... JointTypes>
class JointManager;

/**
 * @brief 旋转关节实现类
 *
 * 基于Motor的旋转关节控制类，支持位置、速度、电流、扭矩控制，
 * 并提供限位保护和方向反转功能
 */
class RJoint : public BaseJoint {
    friend class JointManager<>;

public:
    /**
     * @brief RJoint配置结构体
     *
     * 使用GENERATE_CONFIG宏生成字段声明、JSON Schema和反序列化函数
     */
    struct Config {
        // clang-format off
        GENERATE_CONFIG(RJoint,
                        ((motorParams, MotorParams, Complex, true, "Motor initialization parameters"))
                        ((limit, Range<float>, Range, true, "Position limit range"))
                        ((maxSpd, float, Float, true, "Maximum speed"))
                        ((maxTor, float, Float, true, "Maximum torque"))
                        ((reverse, bool, Bool, true, "Reverse direction")))
        // clang-format on
    };

    /**
     * @brief 由 Config 和预创建 Motor 构造
     *
     * @param config 关节配置
     * @param motor 底层电机实例
     */
    explicit RJoint(const Config& config, Motor* motor)
        : BaseJoint{config.limit, config.maxSpd, config.maxTor, config.reverse} {
        if (!motor) {
            throw std::invalid_argument("RJoint motor must not be null");
        }
        motor_ = motor;
        const auto ranges = motor_->GetProperties();
        if (!std::isfinite(ranges.kt) || ranges.kt <= 0.0f) {
            throw std::invalid_argument("RJoint motor kt must be positive");
        }
        maxCur_ = config.maxTor / ranges.kt;
        InstallStatusDispatcher(ranges.kt);
    }

    ~RJoint() override {
        if (motor_) {
            motor_->SetOnStatus(nullptr);
        }
    }

    /**
     * @brief 设置旋转关节的软件位置限位。
     * @param limit 关节坐标系下的新限位范围。
     */
    void SetLimit(Range<float> limit) override {
        std::lock_guard<std::mutex> lock(status_mutex_);
        SetValidatedLimit(limit);
    }

    /**
     * @brief 执行旋转关节 PVT 控制；目标位置不限幅，实际位置进入保护区后拦截向外命令。
     * @param kp 位置比例增益。
     * @param kd 速度微分增益。
     * @param pos 目标位置，单位 rad，关节坐标系。
     * @param spd 目标速度，单位 rad/s，关节坐标系。
     * @param torque 目标扭矩，单位 Nm，关节坐标系。
     * @throw std::invalid_argument 当任一控制输入不是有限值时抛出。
     */
    void PVTControl(float kp, float kd, float pos, float spd, float torque) override {
        RecordPVTCommandForLog(kp, kd, pos, spd, torque, PVTControlMode::MotorPVT);
        RejectNonFiniteControlInput("PVT", kp, kd, pos, spd, torque);
        spd = ClampControl(spd, -maxSpd_, maxSpd_, "PVT", "speed");
        torque = ClampControl(torque, -maxTor_, maxTor_, "PVT", "torque");
        ApplyReverse(pos, spd, torque);

        const auto motor_pos = ReadControlMotorPosition("PVT");
        if (!motor_pos) {
            return;
        }
        const bool hold_at_limit = ShouldHoldPVTAtLimit(limit_, *motor_pos, pos, spd, torque);
        LogProtection("PVT", "outward position limit; position hold", hold_at_limit);
        if (hold_at_limit) {
            SendLimitHold(*motor_pos, 1);
            return;
        }
        pos -= position_offset_.load();
        const auto ranges = motor_->GetProperties();
        motor_->PVTControl<0>(
            ClampControl(kp, ranges.kp.min, ranges.kp.max, "PVT", "motor kp"),
            ClampControl(kd, ranges.kd.min, ranges.kd.max, "PVT", "motor kd"),
            ClampControl(pos, ranges.position.min, ranges.position.max, "PVT", "motor position"),
            ClampControl(spd, ranges.speed.min, ranges.speed.max, "PVT", "motor speed"),
            ClampControl(torque, ranges.torque.min, ranges.torque.max, "PVT", "motor torque"));
    }

    /**
     * @brief 执行旋转关节位置控制。与其他运动控制共用缓存反馈保护。
     * @param pos 目标位置，单位 rad，关节坐标系。
     * @param spd 速度上限，单位 rad/s；<=0 时使用关节最大速度。
     * @param current 电流上限，单位 A；<=0 时按最大扭矩和 kt 计算。
     * @param feedback 底层电机反馈模式。
     * @throw std::invalid_argument 当任一控制输入不是有限值时抛出。
     */
    void PosControl(float pos, float spd = 0, float current = 0, int feedback = 1) override {
        RecordPosCommandForLog(pos, spd, current, feedback);
        RejectNonFiniteControlInput("PosControl", pos, spd, current);
        if (reverse_)
            pos = -pos;
        LogProtection("PosControl", "speed limit", spd > maxSpd_);
        LogProtection("PosControl", "current limit", current > maxCur_);
        if (spd <= 0 || spd > maxSpd_)
            spd = maxSpd_;
        if (current <= 0 || current > maxCur_)
            current = maxCur_;

        if (ReadControlMotorPosition("PosControl")) {
            SendPosition(pos, spd, current, feedback);
        }
    }

    /**
     * @brief 执行旋转关节速度控制。
     * @param spd 目标速度，单位 rad/s，关节坐标系。
     * @param current 电流上限，单位 A；<=0 时按最大扭矩和 kt 计算。
     * @param feedback 底层电机反馈模式。
     * @throw std::invalid_argument 当任一控制输入不是有限值时抛出。
     */
    void SpdControl(float spd, float current = 0, int feedback = 1) override {
        RecordSpdCommandForLog(spd, current, feedback);
        RejectNonFiniteControlInput("SpdControl", spd, current);
        if (reverse_)
            spd = -spd;
        LogProtection("SpdControl", "current limit", current > maxCur_);
        if (current <= 0 || current > maxCur_)
            current = maxCur_;
        spd = ClampControl(spd, -maxSpd_, maxSpd_, "SpdControl", "speed");

        const auto motor_pos = ReadControlMotorPosition("SpdControl");
        if (!motor_pos) {
            return;
        }
        const bool hold_at_limit = ShouldHoldDynamicAtLimit(*motor_pos, spd);
        LogProtection("SpdControl", "outward position limit; position hold", hold_at_limit);
        if (hold_at_limit) {
            SendLimitHold(*motor_pos, feedback);
            return;
        }
        motor_->SpdControl<0>(spd, current, feedback);
    }

    /**
     * @brief 执行旋转关节电流控制。
     * @param current 目标电流，单位 A，正负方向按关节坐标系解释。
     * @param feedback 底层电机反馈模式。
     * @throw std::invalid_argument 当 current 不是有限值时抛出。
     */
    void CurControl(float current = 0, int feedback = 1) override {
        RecordCurCommandForLog(current, feedback);
        RejectNonFiniteControlInput("CurControl", current);
        if (reverse_)
            current = -current;
        current = ClampControl(current, -maxCur_, maxCur_, "CurControl", "current");

        const auto motor_pos = ReadControlMotorPosition("CurControl");
        if (!motor_pos) {
            return;
        }
        const bool hold_at_limit = ShouldHoldDynamicAtLimit(*motor_pos, current);
        LogProtection("CurControl", "outward position limit; position hold", hold_at_limit);
        if (hold_at_limit) {
            SendLimitHold(*motor_pos, feedback);
            return;
        }
        motor_->CurControl<0>(current, feedback);
    }

    /**
     * @brief 执行旋转关节扭矩控制。
     * @param torque 目标扭矩，单位 Nm，关节坐标系。
     * @param feedback 底层电机反馈模式。
     * @throw std::invalid_argument 当 torque 不是有限值时抛出。
     */
    void TorControl(float torque = 0, int feedback = 1) override {
        RecordTorCommandForLog(torque, feedback);
        RejectNonFiniteControlInput("TorControl", torque);
        if (reverse_)
            torque = -torque;
        torque = ClampControl(torque, -maxTor_, maxTor_, "TorControl", "torque");

        const auto motor_pos = ReadControlMotorPosition("TorControl");
        if (!motor_pos) {
            return;
        }
        const bool hold_at_limit = ShouldHoldDynamicAtLimit(*motor_pos, torque);
        LogProtection("TorControl", "outward position limit; position hold", hold_at_limit);
        if (hold_at_limit) {
            SendLimitHold(*motor_pos, feedback);
            return;
        }
        motor_->TorControl<0>(torque, feedback);
    }

    /** @brief 查询底层电机是否带机械抱闸。 */
    bool HasBrake() const override {
        return motor_->HasBrake();
    }

    /** @brief 控制机械抱闸：true 抱紧，false 释放，返回驱动操作结果。 */
    bool Brake(bool enabled) override {
        RecordBrakeCommandForLog(enabled);
        if (!HasBrake()) {
            WarnProtection("Brake", "The current joint does not use brake-equipped motors");
            return false;
        }
        return motor_->Brake(enabled);
    }

    /** @brief 查询机械抱闸状态；协议值 0 表示抱紧，1 表示释放。 */
    bool GetBrakeStatus() override {
        if (!HasBrake()) {
            WarnProtection("GetBrakeStatus",
                           "The current joint does not use brake-equipped motors");
            return false;
        }
        return motor_->GetParameter<MotorParameter::BrakeStatus>() == 0;
    }

    /**
     * @brief 向底层电机发送停止命令。
     * @param mode 停止模式。
     * @param current 停止电流，非有限值会被归零。
     * @param feedback 底层电机反馈模式。
     */
    void Stop(MotorStopMode mode, float current = 0, int feedback = 1) override {
        RecordStopCommandForLog(mode, current, feedback);
        const bool finite_current = std::isfinite(current);
        LogProtection("Stop", "non-finite current; using zero", !finite_current);
        if (!finite_current) {
            current = 0.0f;
        }
        motor_->Stop<0>(mode, current, feedback);
    }

    /**
     * @brief 将当前位置换算成指定限位方向的零点偏移量。
     * @param dir 限位方向，关节坐标系；正数使用 max，负数使用 min。
     * @return 当前位置相对对应限位的偏移量，单位 rad；位置不可用时返回 NaN。
     */
    float PosAsOffset(int dir) override {
        if (reverse_)
            dir = -dir;
        float motorPos = CorrectMotorPosition(ReadMotorPosition(false));
        if (!std::isfinite(motorPos))
            return std::nanf("");
        float limitPos = (dir > 0 ? limit_.max : limit_.min);
        float offset = motorPos - limitPos;
        if (reverse_)
            offset = -offset;
        return offset;
    }

    /**
     * @brief 读取旋转关节状态。
     * @param autoSendCommand 为 true 且缓存状态不可用时，发送一次 PVT 查询命令。
     * @param lifeCycleDeduction 读取状态时扣减的生命周期值。
     * @return 关节坐标系下的状态；没有可用电机状态时返回 std::nullopt。
     * @warning 关节运动过程中不得将 autoSendCommand 设为 true；内部零目标 PVT 反馈命令
     *          可能改变关节运动状态。
     */
    std::optional<JointStatus> GetStatus(bool autoSendCommand = false,
                                         int lifeCycleDeduction = 1) override {
        auto status = motor_->GetStatus(lifeCycleDeduction);
        if (!status) {
            if (autoSendCommand) {
                motor_->PVTControl<0>(0, 1, 0, 0, 0);
            }
            return std::nullopt;
        }
        return ToJointStatus(*status, motor_->GetProperties().kt);
    }

    /**
     * @brief 注册或取消旋转关节状态回调。
     * @param onStatus 状态回调；传入 nullptr 时取消用户回调，内部状态分发仍保持启用。
     */
    void SetOnStatus(std::function<void(const JointStatus&)> onStatus) override {
        std::lock_guard<std::mutex> lock(status_mutex_);
        status_callback_ = std::move(onStatus);
    }

    /**
     * @brief 读取底层电机原始位置。
     * @param read_cache true 时优先读取缓存状态；false 时直接读取电机参数。
     * @param life_cycle_deduction 读取缓存状态时扣减的生命周期值。
     * @return 电机坐标系下的位置，单位 rad。
     */
    float GetMotorPosition(bool read_cache = true, int life_cycle_deduction = 0) {
        const float raw = ReadMotorPosition(read_cache, life_cycle_deduction);
        ResolvePositionOffset(raw);
        return raw;
    }

    /**
     * @brief 获取反转后的当前位置（关节坐标系）
     * @return 关节坐标系的位置
     */
    float GetReversedPosition() {
        float pos = CorrectMotorPosition(ReadMotorPosition());
        return reverse_ ? -pos : pos;
    }

    /**
     * @brief 获取电机扭矩常数。
     * @return 扭矩常数，单位 Nm/A。
     */
    float GetTorqueConstant() const {
        return motor_->GetProperties().kt;
    }

    /**
     * @brief 获取关节允许的最大电流。
     * @return 最大电流绝对值，单位 A。
     */
    float GetMaxCurrent() const {
        return maxCur_;
    }

    /**
     * @brief 获取关节允许的最大扭矩。
     * @return 最大扭矩绝对值，单位 Nm。
     */
    float GetMaxTorque() const {
        return maxTor_;
    }

    /**
     * @brief 获取关节允许的最大速度。
     * @return 最大速度绝对值，单位 rad/s。
     */
    float GetMaxSpeed() const {
        return maxSpd_;
    }

    /**
     * @brief 查询关节方向是否反转。
     * @return reverse 配置值。
     */
    bool IsReversed() const {
        return reverse_;
    }

    /**
     * @brief 获取关节坐标系下的软件限位。
     * @return 关节坐标系限位，单位 rad。
     */
    Range<float> GetJointLimit() const {
        return reverse_ ? Range<float>{-limit_.max, -limit_.min} : limit_;
    }

protected:
    Motor* motor_{nullptr};  ///< Bus-owned, non-owning motor instance
    float maxCur_;           ///< 最大电流
    std::mutex status_mutex_;
    std::function<void(const JointStatus&)> status_callback_;

    // NaN 表示尚未确定。只在首次解析时与 SetLimit 互斥，运行中沿用电机的连续反馈。
    std::atomic<float> position_offset_{std::numeric_limits<float>::quiet_NaN()};

    // 仅用于保护保持。缓存过期后仍保留最后的电机原始实测位置。
    std::atomic<float> last_raw_position_{std::numeric_limits<float>::quiet_NaN()};
    std::atomic<unsigned> missing_cycles_{0};
    static constexpr unsigned kRecoveryCycles = 10;

    float ResolvePositionOffset(float raw_pos) {
        constexpr double kTurn = 6.28318530717958647692;
        float offset = position_offset_.load();
        if (std::isfinite(offset) || !std::isfinite(raw_pos)) {
            return offset;
        }
        std::lock_guard<std::mutex> lock(status_mutex_);
        offset = position_offset_.load();
        if (std::isfinite(offset)) {
            return offset;
        }
        if (limit_.max - limit_.min >= static_cast<float>(kTurn)) {
            offset = 0.f;
        } else {
            // limit_ 已按 reverse 转到电机方向。选择最靠近限位中心的等效角。
            const double center = (static_cast<double>(limit_.min) + limit_.max) / 2;
            offset = static_cast<float>(std::round((center - raw_pos) / kTurn) * kTurn);
        }
        // 首帧可能来自注册回调之前就存在的缓存。
        last_raw_position_.store(raw_pos);
        position_offset_.store(offset);
        return offset;
    }

    float CorrectMotorPosition(float raw_pos) {
        return raw_pos + ResolvePositionOffset(raw_pos);
    }

    JointStatus ToJointStatus(const MotorStatus& status, float kt) {
        const float dir = reverse_ ? -1.f : 1.f;
        JointStatus result{};
        result.pos = dir * CorrectMotorPosition(status.position);
        result.spd = dir * status.speed;
        result.tor = dir * status.current * kt;
        result.mosTemperature = status.mos_temperature;
        result.motorTemperature = status.motor_temperature;
        result.error = status.error;
        return result;
    }

    void InstallStatusDispatcher(float kt) {
        motor_->SetOnStatus([this, kt](const MotorStatus& s) {
            const auto joint_status = ToJointStatus(s, kt);
            if (std::isfinite(s.position)) {
                last_raw_position_.store(s.position);
            }
            RecordStatusForLog(joint_status);
            std::function<void(const JointStatus&)> callback;
            {
                std::lock_guard<std::mutex> lock(status_mutex_);
                callback = status_callback_;
            }
            if (callback) {
                callback(joint_status);
            }
        });
    }

    /**
     * @brief 验证控制输入均为有限值，失败时先停止电机。
     * @tparam Values 控制输入参数类型。
     * @param values 需要检查的控制输入。
     * @throw std::invalid_argument 当任一输入不是有限值时抛出。
     */
    template <typename... Values>
    void RejectNonFiniteControlInput(const char* mode, Values... values) {
        if ((std::isfinite(values) && ...)) {
            return;
        }
        WarnProtection(mode, "non-finite input; FullBrake");
        Stop(MotorStopMode::FullBrake);
        throw std::invalid_argument("RJoint control input must be finite");
    }

    /**
     * @brief 应用反转方向
     * @param pos 位置（将被修改）
     * @param spd 速度（将被修改）
     * @param torque 扭矩（将被修改）
     */
    void ApplyReverse(float& pos, float& spd, float& torque) {
        if (reverse_) {
            pos = -pos;
            spd = -spd;
            torque = -torque;
        }
    }

    /**
     * @brief 将位置控制目标钳制到带安全余量的软件限位内。
     */
    void ClampPosition(float& pos) {
        pos = ClampControl(pos, limit_.min + kLimitSlack, limit_.max - kLimitSlack, "PosControl",
                           "position");
    }

    bool ShouldHoldDynamicAtLimit(float current_pos, float command) const {
        const float lower = limit_.min + kLimitSlack;
        const float upper = limit_.max - kLimitSlack;
        if (current_pos <= lower) {
            return command <= 0.0f;
        }
        if (current_pos >= upper) {
            return command >= 0.0f;
        }
        return false;
    }

    // 正常位控和保护保持共用限位与整圈偏移，保护下发不能再次检查缓存。
    void SendPosition(float pos, float spd, float current, int feedback) {
        ClampPosition(pos);
        motor_->PosControl<0>(pos - position_offset_.load(), spd, current, feedback);
    }

    void SendLimitHold(float current_pos, int feedback) {
        RecordPosCommandForLog(reverse_ ? -current_pos : current_pos, maxSpd_, maxCur_, feedback);
        SendPosition(current_pos, maxSpd_, maxCur_, feedback);
    }

    /** @brief 每次运动控制只检查一次缓存。首次缺失即保护，再缺失 10 个周期后抛异常。 */
    std::optional<float> ReadControlMotorPosition(const char* mode) {
        constexpr auto kHold = "position feedback unavailable; position hold";
        constexpr auto kBrake = "position feedback unavailable; no known position; FullBrake";
        constexpr auto kTimeout = "position feedback timeout after 10 recovery cycles";
        std::optional<MotorStatus> status;
        try {
            status = motor_->GetStatus(0);
        } catch (...) {
            WarnProtection(mode, "position read failed; FullBrake");
            try {
                Stop(MotorStopMode::FullBrake);
            } catch (...) {
                // Preserve the original feedback error even if transport also fails to stop.
            }
            throw;
        }
        const float pos = status ? CorrectMotorPosition(status->position)
                                 : std::numeric_limits<float>::quiet_NaN();
        if (std::isfinite(pos)) {
            if (missing_cycles_.load() != 0) {
                missing_cycles_.store(0);
                LogProtection(mode, kHold, false);
                LogProtection(mode, kBrake, false);
                LogProtection(mode, kTimeout, false);
            }
            return pos;
        }

        const auto cycle = missing_cycles_.load();
        const bool timeout = cycle >= kRecoveryCycles;
        if (!timeout) {
            ++missing_cycles_;
        }
        const float last = CorrectMotorPosition(last_raw_position_.load());
        const bool can_hold = std::isfinite(last);
        LogProtection(mode, kHold, can_hold);
        LogProtection(mode, kBrake, !can_hold);
        // 即使原命令未请求反馈，保护帧也请求位置反馈，不同步等待回包。
        if (can_hold) {
            SendLimitHold(last, 1);
        } else {
            Stop(MotorStopMode::FullBrake, 0, 1);
        }
        if (timeout) {
            LogProtection(mode, kTimeout, true);
            throw JointException(JointError::kPositionFeedbackTimeout,
                                 GetProtectionName() + ": " + kTimeout);
        }
        return std::nullopt;
    }

    /**
     * @brief 读取底层电机位置。
     * @param read_cache true 时优先读取电机状态缓存，false 时直接读取电机参数。
     * @param life_cycle_deduction 读取状态缓存时扣减的生命周期值。
     * @return 电机坐标系下的位置，单位 rad。
     */
    float ReadMotorPosition(bool read_cache = true, int life_cycle_deduction = 0) {
        if (read_cache) {
            const auto status = motor_->GetStatus(life_cycle_deduction);
            if (status && std::isfinite(status->position)) {
                return status->position;
            }
        }
        // 仅显式读位置与校准接口允许同步查询，控制路径不得调用此方法。
        const float raw = motor_->GetParameter<MotorParameter::Position>();
        if (std::isfinite(raw)) {
            last_raw_position_.store(raw);
        }
        return raw;
    }
};

}  // namespace encos
