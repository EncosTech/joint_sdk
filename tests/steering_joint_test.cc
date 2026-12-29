// SPDX-FileCopyrightText: 2026 Encos
// SPDX-License-Identifier: MIT

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

#include "RJoint/SteeringJoint.h"
#include "fake_adapter_test_support.h"

namespace encos {
namespace {
constexpr float kPi = 3.14159265358979323846f;

class SteeringJointTest : public testing::Test {
protected:
    void Create(bool reverse = false, Range<float> position = {-12.5f, 12.5f}) {
        adapter =
            CreateFakeAdapterHarness(std::string("steering_") +
                                     testing::UnitTest::GetInstance()->current_test_info()->name());
        auto ranges = GetMotorModelRanges(MotorModel::EC_A4310_P2);
        ranges.position = position;
        ranges.kt = 2;
        motor = adapter->Adapter()->GetBus(0)->GetMotor(1, ranges);
        SyncFakeRangeSnapshot(*adapter, motor, ranges);
        joint = std::make_unique<SteeringJoint>(SteeringJoint::Config{{}, 2, 3, reverse}, motor);
    }

    void Seed(float position) {
        adapter->SetReplyMode(FakeReplyMode::Automatic);
        motor->PosControl<0>(position, 1, 1, 2);
        adapter->SetReplyMode(FakeReplyMode::Manual);
        adapter->ClearCommandRecords();
    }

    void TearDown() override {
        joint.reset();
        adapter->Control().ClearDecodedCommandObserver();
        EXPECT_TRUE(DeleteAdapter(adapter->Adapter()));
    }

    std::shared_ptr<FakeAdapterHarness> adapter;
    Motor* motor{};
    std::unique_ptr<SteeringJoint> joint;
};

TEST_F(SteeringJointTest, SelectsNearestTurnAcrossBothSeams) {
    Create();
    for (float sign : {-1.f, 1.f}) {
        for (float turns : {1.f, 5.f}) {
            const float initial = sign * (turns * kPi - 0.0001f);
            Seed(initial);
            const auto status = joint->GetStatus(false, 0);
            ASSERT_TRUE(status);
            EXPECT_NEAR(status->pos, sign * (kPi - 0.0001f), 0.000003f);
            joint->PosControl(-sign * kPi);
            joint->PosControl(-sign * kPi);
            joint->PosControl(sign * kPi);
            joint->PosControl(sign * (-kPi + 0.0001f));
            const auto frames = adapter->SnapshotCommandRecords();
            ASSERT_EQ(frames.size(), 4u);
            for (size_t i = 0; i < frames.size(); ++i) {
                const auto& p = std::get<FakePosControlPayload>(frames[i].payload);
                EXPECT_NEAR(p.position - initial, sign * (i == 3 ? 0.0002f : 0.0001f), 0.000004f);
                EXPECT_EQ(p.feedback_type, 2);
                EXPECT_NEAR(p.speed, 2, 0.02f);
                EXPECT_NEAR(p.current, 1.5f, 0.11f);
            }
        }
    }
}

TEST_F(SteeringJointTest, BothEndpointsReportMinusPiAndHalfTurnAlwaysGoesNegative) {
    Create();
    for (const float actual : {-kPi, kPi}) {
        Seed(actual);
        ASSERT_TRUE(joint->GetStatus(false, 0));
        EXPECT_FLOAT_EQ(joint->GetStatus(false, 0)->pos, -kPi);
        joint->PosControl(0);
        const auto& frame = adapter->GetCommandRecords().at(0);
        EXPECT_NEAR(std::get<FakePosControlPayload>(frame.payload).position, actual - kPi, 1e-6f);
    }
}

TEST_F(SteeringJointTest, SyncModeStopsImmediatelyButQueuesPositionHold) {
    Create();
    auto* bus = adapter->Adapter()->GetBus(0);
    bus->SetSyncMode(true);
    joint->PVTControl(5, 1, 0, 0, 0, PVTControlMode::HostKpMotorKd);
    auto frames = adapter->SnapshotCommandRecords();
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(std::get<FakeStopPayload>(frames.front().payload).feedback_type, 2);
    bus->SetSyncMode(false);
    Seed(12.49f);
    bus->SetSyncMode(true);
    joint->PVTControl(5, 1, 0, 1, 0);
    EXPECT_TRUE(adapter->SnapshotCommandRecords().empty());
    bus->Commit();
    frames = adapter->SnapshotCommandRecords();
    ASSERT_EQ(frames.size(), 1u);
    const auto& hold = std::get<FakePosControlPayload>(frames.front().payload);
    EXPECT_NEAR(hold.position, 12.49f, 0.000002f);
    EXPECT_EQ(hold.feedback_type, 2);
}

TEST_F(SteeringJointTest, ReverseAndHalfTurnUseJointCoordinates) {
    Create(true);
    Seed(0);
    joint->PosControl(kPi);
    joint->PosControl(-kPi);
    for (const auto& frame : adapter->SnapshotCommandRecords()) {
        EXPECT_NEAR(std::get<FakePosControlPayload>(frame.payload).position, kPi, 1e-6f);
    }
    Seed(-4 * kPi - 0.25f);
    auto status = joint->GetStatus(false, 0);
    ASSERT_TRUE(status);
    EXPECT_NEAR(status->pos, 0.25f, 0.000003f);
    EXPECT_FLOAT_EQ(status->tor, -2);
    joint->PosControl(0.5f);
    EXPECT_NEAR(
        std::get<FakePosControlPayload>(adapter->GetCommandRecords().at(0).payload).position,
        -4 * kPi - 0.5f, 0.000003f);
}

TEST_F(SteeringJointTest, AllPvtModesUseMotorLoopAcrossPiWithMissingSpeed) {
    Create(true);
    Seed(-kPi + 0.1f);
    joint->PVTControl(10, 1, -kPi + 0.1f, 5, 6);
    for (int mode : {0, 1, 2}) {
        joint->PVTControl(10, 1, -kPi + 0.1f, 5, 6, static_cast<PVTControlMode>(mode));
    }
    const auto frames = adapter->SnapshotCommandRecords();
    ASSERT_EQ(frames.size(), 4u);
    for (const auto& f : frames) {
        const auto& p = std::get<FakePVTControlPayload>(f.payload);
        EXPECT_NEAR(p.position, -kPi - 0.1f, 0.0004f);
        EXPECT_NEAR(p.speed, -2, 0.01f);
        EXPECT_NEAR(p.torque, -3, 0.02f);
        EXPECT_NEAR(p.kp, 10, 0.13f);
        EXPECT_NEAR(p.kd, 1, 0.02f);
    }
}

TEST_F(SteeringJointTest, ProtectsActualAsymmetricMotorRangeAndAllowsInwardMotion) {
    Create(false, {-5, 7});
    for (int mode : {0, 1, 2}) {
        auto control = [&](float pos, float speed, float torque) {
            joint->PVTControl(10, 1, pos, speed, torque, static_cast<PVTControlMode>(mode));
        };
        for (float sign : {-1.f, 1.f}) {
            const float limit = sign > 0 ? 7 : -5;
            const float actual = limit - sign * 0.01f;
            const float q = actual - sign * 2 * kPi;
            Seed(actual);
            control(q + sign, 0, 0);
            control(q - sign, sign, 0);
            control(q - sign, 0, sign);
            control(q - sign, 0, 0);
            auto frames = adapter->SnapshotCommandRecords();
            ASSERT_EQ(frames.size(), 4u);
            for (int i = 0; i < 3; ++i) {
                const auto& hold = std::get<FakePosControlPayload>(frames[i].payload);
                EXPECT_NEAR(hold.position, actual, 0.000002f);
                EXPECT_EQ(hold.feedback_type, 2);
            }
            EXPECT_NEAR(std::get<FakePVTControlPayload>(frames.back().payload).position,
                        actual - sign, 0.0003f);
            Seed(limit - sign * 0.5f);
            control(q + sign, 0, 0);
            EXPECT_NEAR(std::get<FakePVTControlPayload>(adapter->GetCommandRecords().at(0).payload)
                            .position,
                        limit, 0.0003f);
            Seed(limit + sign);
            control(q, 0, 0);
            EXPECT_NEAR(std::get<FakePosControlPayload>(adapter->GetCommandRecords().at(0).payload)
                            .position,
                        limit + sign, 0.000002f);
        }
    }
}

TEST_F(SteeringJointTest, AllNonPvtCommandsRequestPositionAndLimitMagnitudes) {
    Create(true);
    Seed(16);
    joint->SpdControl(10, 100, 0);
    joint->CurControl(10, 1);
    joint->TorControl(10, 3);
    joint->Stop(MotorStopMode::FullBrake, 0, 0);
    const auto f = adapter->SnapshotCommandRecords();
    ASSERT_EQ(f.size(), 4u);
    const auto& speed = std::get<FakeSpdControlPayload>(f[0].payload);
    EXPECT_EQ(speed.feedback_type, 2);
    EXPECT_NEAR(speed.speed, -2, 0.01f);
    EXPECT_NEAR(speed.current, 1.5f, 0.01f);
    const auto& current = std::get<FakeCurControlPayload>(f[1].payload);
    EXPECT_EQ(current.feedback_type, 2);
    EXPECT_NEAR(current.current, -1.5f, 0.01f);
    const auto& torque = std::get<FakeTorControlPayload>(f[2].payload);
    EXPECT_EQ(torque.feedback_type, 2);
    EXPECT_NEAR(torque.torque, -3, 0.01f);
    EXPECT_EQ(std::get<FakeStopPayload>(f[3].payload).feedback_type, 2);
}

TEST_F(SteeringJointTest, CallbackAndPollingFollowLatestFeedbackType) {
    Create();
    std::vector<JointStatus> statuses;
    joint->SetOnStatus([&](const JointStatus& s) {
        statuses.push_back(s);
        EXPECT_FLOAT_EQ(joint->GetStatus(false, 0).value().pos, s.pos);
    });
    Seed(2 * kPi + 0.25f);
    adapter->SetReplyMode(FakeReplyMode::Automatic);
    joint->PVTControl(10, 1, 0.5f, 1, 0, PVTControlMode::HostTorque);
    joint->PosControl(0.25f, 1, 1, 3);
    ASSERT_EQ(statuses.size(), 3u);
    for (int i : {0, 2}) {
        EXPECT_NEAR(statuses[i].pos, 0.25f, 0.000002f);
        EXPECT_TRUE(std::isnan(statuses[i].spd));
        EXPECT_TRUE(std::isnan(statuses[i].mosTemperature));
    }
    EXPECT_NEAR(statuses[1].pos, 0.5f, 0.001f);
    EXPECT_NEAR(statuses[1].spd, 1, 0.01f);
    EXPECT_TRUE(std::isfinite(statuses[1].mosTemperature));
    EXPECT_TRUE(std::isnan(joint->GetStatus()->spd));
}

TEST_F(SteeringJointTest, MissingAndExpiredPositionStopWithoutGuessingTurn) {
    Create();
    EXPECT_FALSE(joint->GetStatus(true));
    const auto& probe = std::get<FakeCurControlPayload>(adapter->GetCommandRecords().at(0).payload);
    EXPECT_EQ(probe.feedback_type, 2);
    EXPECT_EQ(probe.current, 0);
    joint->PosControl(0.5f);
    EXPECT_EQ(adapter->GetCommandRecords().at(1).kind, FakeCommandKind::Stop);
    motor->SetMaxStatusLifeCycle(1);
    Seed(0.1f);
    joint->PosControl(0.5f);
    EXPECT_TRUE(joint->GetStatus());
    joint->PVTControl(1, 0, 0, 0, 0);
    const auto& stop = std::get<FakeStopPayload>(adapter->GetCommandRecords().at(1).payload);
    EXPECT_EQ(stop.mode, MotorStopMode::FullBrake);
    EXPECT_EQ(stop.feedback_type, 2);
}

TEST_F(SteeringJointTest, RejectsInvalidInputAndUnsupportedCalibration) {
    Create();
    Seed(0);
    EXPECT_THROW(joint->SetLimit({-1, 1}), JointException);
    EXPECT_THROW(joint->PosAsOffset(1), JointException);
    EXPECT_THROW(joint->PVTControl(0, 0, 0, 0, 0, static_cast<PVTControlMode>(3)),
                 std::invalid_argument);
    EXPECT_THROW(joint->PosControl(4), std::invalid_argument);
    EXPECT_THROW(joint->PVTControl(0, 0, -4, 0, 0), std::invalid_argument);
    EXPECT_TRUE(adapter->GetCommandRecords().empty());
    EXPECT_THROW(joint->CurControl(std::numeric_limits<float>::infinity()), std::invalid_argument);
    ASSERT_EQ(adapter->GetCommandRecords().size(), 1u);
    EXPECT_EQ(adapter->GetCommandRecords().front().kind, FakeCommandKind::Stop);
}
}  // namespace
}  // namespace encos
