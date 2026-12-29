// SPDX-FileCopyrightText: 2026 Encos
// SPDX-License-Identifier: MIT

#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "BaseJoint.h"
#include "JsonSchemaGenerator.h"

namespace encos {

template <typename... JointTypes>
class JointManager;

/// 单圈角度接口的舵关节。电机坐标保留圈数，只有电机 PVT 受其位置量程约束。
class SteeringJoint : public BaseJoint {
    friend class JointManager<>;

public:
    struct Config {
        // clang-format off
        GENERATE_CONFIG(SteeringJoint,
                        ((motorParams, MotorParams, Complex, true, "Motor initialization parameters"))
                        ((maxSpd, float, Float, true, "Maximum speed"))
                        ((maxTor, float, Float, true, "Maximum torque"))
                        ((reverse, bool, Bool, true, "Reverse direction")))
        // clang-format on
    };

    explicit SteeringJoint(const Config& config, Motor* motor)
        : BaseJoint{config.maxSpd, config.maxTor, config.reverse}, motor_{motor} {
        if (!motor_) {
            throw std::invalid_argument("SteeringJoint motor must not be null");
        }
        const auto ranges = motor_->GetProperties();
        ValidateLimit(ranges.position);
        ValidateOrderedRange(ranges.kp);
        ValidateOrderedRange(ranges.kd);
        ValidateMotionRange(ranges.speed);
        ValidateMotionRange(ranges.torque);
        ValidateMotionRange(ranges.current);
        kt_ = ranges.kt;
        if (!std::isfinite(kt_) || kt_ <= 0 || !std::isfinite(maxTor_ / kt_)) {
            throw std::invalid_argument("Invalid SteeringJoint torque constant");
        }
        maxCur_ = maxTor_ / kt_;
        dispatcher_->joint = this;
        motor_->SetOnStatus([state = dispatcher_](const MotorStatus& status) {
            JointStatus converted;
            std::function<void(const JointStatus&)> callback;
            {
                std::lock_guard<std::mutex> lock(state->mutex);
                if (!state->joint) {
                    return;
                }
                converted = state->joint->ToJointStatus(status);
                state->joint->RecordStatusForLog(converted);
                callback = state->callback;
            }
            if (callback) {
                callback(converted);
            }
        });
    }

    ~SteeringJoint() override {
        // 驱动线程可能已经复制了回调，先断开该回调对关节的访问。
        {
            std::lock_guard<std::mutex> lock(dispatcher_->mutex);
            dispatcher_->joint = nullptr;
        }
        motor_->SetOnStatus(nullptr);
    }

    void PVTControl(float kp, float kd, float pos, float spd, float torque) override {
        PVTControl(kp, kd, pos, spd, torque, PVTControlMode::MotorPVT);
    }

    /// 三种模式共用电机闭环，正常 PVT 帧固定请求类型 1 回报。
    void PVTControl(float kp, float kd, float pos, float spd, float torque,
                    PVTControlMode mode) override {
        if (!IsValidPVTControlMode(mode)) {
            throw std::invalid_argument("Invalid PVT control mode");
        }
        RecordPVTCommandForLog(kp, kd, pos, spd, torque, mode);
        RequireFinite("PVT", kp, kd, pos, spd, torque);
        const auto actual = ReadPositionForTarget("PVT", pos);
        if (!actual) {
            return;
        }
        const auto r = motor_->GetProperties();
        const float target = MotorTarget(*actual, pos);
        spd = ToMotor(spd, maxSpd_, r.speed, "PVT", "speed");
        torque = ToMotor(torque, maxTor_, r.torque, "PVT", "torque");
        const bool hold = *actual < r.position.min || *actual > r.position.max ||
                          ShouldHoldPVTAtLimit(r.position, *actual, target, spd, torque);
        LogProtection("PVT", "motor position limit; position hold", hold);
        if (hold) {
            // 普通位置控制能表达量程外的原圈位置，不能把当前角度折回另一圈。
            SendPosition(*actual, 0, 0, r);
            return;
        }
        motor_->PVTControl<0>(
            ClampControl(kp, r.kp.min, r.kp.max, "PVT", "motor kp"),
            ClampControl(kd, r.kd.min, r.kd.max, "PVT", "motor kd"),
            ClampControl(target, r.position.min, r.position.max, "PVT", "motor position"), spd,
            torque);
    }

    void PosControl(float pos, float speed = 0, float current = 0, int /*feedback*/ = 1) override {
        RecordPosCommandForLog(pos, speed, current, kPositionFeedback);
        RequireFinite("PosControl", pos, speed, current);
        if (const auto actual = ReadPositionForTarget("PosControl", pos)) {
            SendPosition(MotorTarget(*actual, pos), speed, current, motor_->GetProperties());
        }
    }

    void SpdControl(float speed, float current = 0, int /*feedback*/ = 1) override {
        RecordSpdCommandForLog(speed, current, kPositionFeedback);
        RequireFinite("SpdControl", speed, current);
        const auto r = motor_->GetProperties();
        motor_->SpdControl<0>(ToMotor(speed, maxSpd_, r.speed, "SpdControl", "speed"),
                              CurrentLimit(current, r, "SpdControl"), kPositionFeedback);
    }

    void CurControl(float current = 0, int /*feedback*/ = 1) override {
        RecordCurCommandForLog(current, kPositionFeedback);
        RequireFinite("CurControl", current);
        current = ToMotor(current, std::min(maxCur_, kSignedLimit), motor_->GetProperties().current,
                          "CurControl", "current");
        motor_->CurControl<0>(current, kPositionFeedback);
    }

    void TorControl(float torque = 0, int /*feedback*/ = 1) override {
        RecordTorCommandForLog(torque, kPositionFeedback);
        RequireFinite("TorControl", torque);
        torque = ToMotor(torque, std::min(maxTor_, kSignedLimit), motor_->GetProperties().torque,
                         "TorControl", "torque");
        motor_->TorControl<0>(torque, kPositionFeedback);
    }

    void Stop(MotorStopMode mode, float current = 0, int /*feedback*/ = 1) override {
        RecordStopCommandForLog(mode, current, kPositionFeedback);
        LogProtection("Stop", "non-finite current; using zero", !std::isfinite(current));
        const float limit = std::min({maxCur_, motor_->GetProperties().current.max, kSignedLimit});
        current =
            ClampControl(std::isfinite(current) ? current : 0.f, 0.f, limit, "Stop", "current");
        motor_->Stop<0>(mode, current, kPositionFeedback);
    }

    bool HasBrake() const override {
        return motor_->HasBrake();
    }

    bool Brake(bool enabled) override {
        RecordBrakeCommandForLog(enabled);
        return HasBrake() ? motor_->Brake(enabled) : BaseJoint::Brake(enabled);
    }

    bool GetBrakeStatus() override {
        return HasBrake() ? motor_->GetParameter<MotorParameter::BrakeStatus>() == 0
                          : BaseJoint::GetBrakeStatus();
    }

    void SetLimit(Range<float>) override {
        ThrowUnsupported("SetLimit");
    }

    float PosAsOffset(int) override {
        ThrowUnsupported("PosAsOffset");
    }

    std::optional<JointStatus> GetStatus(bool autoSendCommand = false,
                                         int lifeCycleDeduction = 1) override {
        if (const auto status = motor_->GetStatus(lifeCycleDeduction)) {
            return ToJointStatus(*status);
        }
        if (autoSendCommand) {
            motor_->CurControl<0>(0, kPositionFeedback);
        }
        return std::nullopt;
    }

    void SetOnStatus(std::function<void(const JointStatus&)> callback) override {
        std::lock_guard<std::mutex> lock(dispatcher_->mutex);
        dispatcher_->callback = std::move(callback);
    }

private:
    static constexpr int kPositionFeedback = 2;
    static constexpr float kSignedLimit = 327.67f;  // int16，单位 0.01 A 或 0.01 N·m
    static constexpr double kPi = 3.14159265358979323846;
    static constexpr float kPiFloat = static_cast<float>(kPi);

    struct Dispatcher {
        std::mutex mutex;
        SteeringJoint* joint{};
        std::function<void(const JointStatus&)> callback;
    };

    static void ValidateMotionRange(Range<float> range) {
        ValidateOrderedRange(range);
        if (range.min > 0 || range.max < 0 || range.min == range.max) {
            throw std::invalid_argument("SteeringJoint motor range must include zero");
        }
    }

    static double Wrap(double value) {
        const double angle = std::remainder(value, 2 * kPi);
        return angle == kPi ? -kPi : angle;
    }

    // float 的 π 略大于 double 的 π，直接取余会把 −π 放到接近 +π 的一侧。
    static double SingleTurn(float value) {
        return std::abs(value) == kPiFloat ? -kPi : Wrap(value);
    }

    float Direction() const {
        return reverse_ ? -1.f : 1.f;
    }

    // 只折叠角差，避免丢失电机实际圈数。两个 float 端点代表同一个方向。
    float MotorTarget(float actual, float target) const {
        const double delta = Wrap(SingleTurn(target) - SingleTurn(Direction() * actual));
        return static_cast<float>(actual + Direction() * delta);
    }

    JointStatus ToJointStatus(const MotorStatus& s) const {
        const float pos = static_cast<float>(SingleTurn(Direction() * s.position));
        return {pos == kPiFloat ? -kPiFloat : pos,
                Direction() * s.speed,
                Direction() * s.current * kt_,
                s.mos_temperature,
                s.motor_temperature,
                s.error};
    }

    std::optional<float> ReadPositionForTarget(const char* mode, float target) {
        if (std::abs(target) > kPiFloat) {
            throw std::invalid_argument("SteeringJoint target must be in [-pi, pi]");
        }
        const auto status = motor_->GetStatus(0);
        const bool valid = status && std::isfinite(status->position);
        LogProtection(mode, "position feedback unavailable; FullBrake", !valid);
        if (!valid) {
            Stop(MotorStopMode::FullBrake);
            return std::nullopt;
        }
        return status->position;
    }

    float ToMotor(float value, float limit, Range<float> range, const char* mode,
                  const char* field) const {
        return ClampControl(Direction() * value, std::max(-limit, range.min),
                            std::min(limit, range.max), mode, field);
    }

    float CurrentLimit(float current, const MotorProperties& r, const char* mode) const {
        const float max = std::min({maxCur_, r.current.max, kSignedLimit});
        return ClampControl(current <= 0 ? max : current, 0, max, mode, "current limit");
    }

    void SendPosition(float target, float speed, float current, const MotorProperties& r) {
        const float max = std::min(maxSpd_, r.speed.max);
        speed = ClampControl(speed <= 0 ? max : speed, 0, max, "PosControl", "speed limit");
        motor_->PosControl<0>(target, speed, CurrentLimit(current, r, "PosControl"),
                              kPositionFeedback);
    }

    template <typename... Values>
    void RequireFinite(const char* mode, Values... values) {
        if (!(std::isfinite(values) && ...)) {
            WarnProtection(mode, "non-finite input; FullBrake");
            Stop(MotorStopMode::FullBrake);
            throw std::invalid_argument("SteeringJoint control input must be finite");
        }
    }

    [[noreturn]] void ThrowUnsupported(const char* operation) const {
        WarnProtection(operation, "unsupported operation");
        throw JointException(JointError::kSteeringJointUnsupportedOperation,
                             std::string{"SteeringJoint does not support "} + operation);
    }

    Motor* motor_;
    float kt_;
    float maxCur_;
    std::shared_ptr<Dispatcher> dispatcher_{std::make_shared<Dispatcher>()};
};

}  // namespace encos
