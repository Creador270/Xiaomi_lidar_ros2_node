#include <XiaomiLidar_cpp/lidar_protocol.h>
#include <XiaomiLidar_cpp/motor_controller.h>
#include <XiaomiLidar_cpp/sysfs_pwm.h>

#include <gtest/gtest.h>
#include <unistd.h>

#include <cmath>
#include <deque>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

using namespace XiaomiLidar_cpp;
using State = MotorController::State;

namespace {

std::vector<uint8_t> make_packet(int index, double rpm, uint16_t distance = 1500, uint8_t flags = 0) {
    std::vector<uint8_t> p{0xFA, static_cast<uint8_t>(0xA0 + index)};
    auto put = [&p](unsigned v) {
        p.push_back(static_cast<uint8_t>(v & 0xFF));
        p.push_back(static_cast<uint8_t>(v >> 8));
    };
    put(static_cast<unsigned>(rpm * 64));
    for (int i = 0; i < 4; ++i) {
        put(distance | static_cast<unsigned>(flags << 8));
        put(700);
    }
    uint32_t sum = 0;
    for (size_t i = 0; i < 20; i += 2) {
        sum = (sum << 1) + p[i] + (static_cast<uint32_t>(p[i + 1]) << 8);
    }
    put((sum + (sum >> 15)) & 0x7FFF);
    return p;
}

std::vector<Packet> parse(PacketParser& parser, const std::vector<uint8_t>& bytes) {
    std::vector<Packet> packets;
    for (const uint8_t b : bytes) {
        if (auto packet = parser.push(b)) {
            packets.push_back(*packet);
        }
    }
    return packets;
}

struct FakePwm : PwmOutput {
    explicit FakePwm(double& out) : duty(out) {}
    void start(double) override {}
    void set_duty(double d) override { duty = d; }
    void stop() noexcept override { duty = 0.0; }
    double& duty;
};

}  // namespace

TEST(Parser, DecodesDistancesAbove255mm) {
    PacketParser parser;
    const auto packets = parse(parser, make_packet(7, 300.0, 1500));
    ASSERT_EQ(packets.size(), 1U);
    EXPECT_EQ(packets[0].index, 7U);
    EXPECT_FLOAT_EQ(packets[0].rpm, 300.0F);
    EXPECT_EQ(packets[0].readings[3].distance_mm, 1500);
    EXPECT_EQ(packets[0].readings[3].intensity, 700);
}

TEST(Parser, RecoversFromFalseStartsAndCorruption) {
    PacketParser parser;
    std::vector<uint8_t> bytes{0x12, 0xFA, 0x33, 0xFA, 0xA0, 0x01, 0xFA};  // false starts
    const auto good = make_packet(1, 300.0);
    bytes.insert(bytes.end(), good.begin(), good.end());
    auto bad = make_packet(2, 300.0);
    bad[5] ^= 0x10;
    bytes.insert(bytes.end(), bad.begin(), bad.end());
    const auto next = make_packet(3, 300.0);
    bytes.insert(bytes.end(), next.begin(), next.end());

    const auto packets = parse(parser, bytes);
    ASSERT_EQ(packets.size(), 2U);
    EXPECT_EQ(packets[0].index, 1U);
    EXPECT_EQ(packets[1].index, 3U);
    EXPECT_GE(parser.checksum_errors(), 1U);
}

TEST(Assembler, LostPacketsBecomeNanAndDoNotKeepOldData) {
    PacketParser parser;
    ScanAssembler assembler(true);
    SteadyTime t{std::chrono::seconds(100)};
    std::vector<Revolution> turns;
    for (int turn = 0; turn < 3; ++turn) {
        for (int i = 0; i < 90; ++i) {
            t += std::chrono::microseconds(2222);
            if (turn == 1 && (i == 10 || i == 89)) continue;
            const auto packet = parse(parser, make_packet(i, 300.0)).at(0);
            if (auto r = assembler.add(packet, t)) turns.push_back(*r);
        }
    }
    ASSERT_EQ(turns.size(), 3U);
    EXPECT_FLOAT_EQ(turns[0].ranges_m[40], 1.5F);
    EXPECT_TRUE(std::isnan(turns[1].ranges_m[40]));
    EXPECT_TRUE(std::isnan(turns[1].ranges_m[359]));
    EXPECT_FLOAT_EQ(turns[2].ranges_m[40], 1.5F);
    EXPECT_EQ(turns[1].packets, 88U);
    EXPECT_NEAR(turns[0].duration_s, 0.2, 1e-6);
    EXPECT_NEAR(std::chrono::duration<double>(turns[2].start - turns[1].start).count(), 0.2, 1e-4);
}

TEST(Assembler, HonoursFlags) {
    PacketParser parser;
    const auto invalid = parse(parser, make_packet(89, 300.0, 0x35, 0x80)).at(0);
    const auto weak = parse(parser, make_packet(89, 300.0, 1500, 0x40)).at(0);
    ScanAssembler keep(true);
    ScanAssembler strict(false);
    EXPECT_TRUE(std::isnan(keep.add(invalid, {})->ranges_m[356]));
    EXPECT_FLOAT_EQ(keep.add(weak, {})->ranges_m[356], 1.5F);
    EXPECT_TRUE(std::isnan(strict.add(weak, {})->ranges_m[356]));
}

/// First-order motor. Like the real lidar it only reports between 180 and 349 rpm,
/// and the speed it reports is a little old (0.1 s here).
struct SimulatedMotor {
    double gain = 0.0, duty = 0.0, rpm = 0.0;
    std::deque<double> history = std::deque<double>(5, 0.0);
    std::optional<double> step(double dt) {
        rpm += (gain * duty - rpm) * dt / 0.4;
        history.push_back(rpm);
        const double seen = history.front();
        history.pop_front();
        return seen > 180 && seen < 349 ? std::optional<double>(seen) : std::nullopt;
    }
};

TEST(Motor, HoldsTargetForDifferentMotorsAndLoads) {
    for (const double gain : {420.0, 550.0, 680.0}) {
        SimulatedMotor motor;
        motor.gain = gain;
        MotorController controller(std::make_unique<FakePwm>(motor.duty), MotorConfig{});
        double worst_after_settling = 0.0;
        for (int i = 0; i < 50 * 40; ++i) {
            if (i == 50 * 20) motor.gain *= 0.95;  // some drag appears
            controller.update(motor.step(0.02), 0.02);
            if (i > 50 * 10 && i < 50 * 20) {
                worst_after_settling = std::max(worst_after_settling, std::abs(motor.rpm - 300));
            }
        }
        EXPECT_EQ(controller.state(), State::Running) << gain;
        EXPECT_LT(worst_after_settling, 3.0) << gain;
        EXPECT_NEAR(motor.rpm, 300.0, 1.0) << gain;
    }
}

TEST(Motor, StopsWhenThereIsNoFeedbackThenRetries) {
    double duty = 0.0;
    MotorConfig config;
    MotorController controller(std::make_unique<FakePwm>(duty), config);
    double highest = 0.0;
    for (int i = 0; i < 50 * 9; ++i) {
        controller.update(std::nullopt, 0.02);
        highest = std::max(highest, duty);
    }
    EXPECT_EQ(controller.state(), State::Stalled);
    EXPECT_EQ(duty, 0.0);
    EXPECT_LE(highest, config.max_duty);
    for (int i = 0; i < 50 * 5; ++i) controller.update(std::nullopt, 0.02);
    EXPECT_EQ(controller.state(), State::SpinUp);
}

TEST(Motor, TurnsPwmOffWhenDestroyed) {
    double duty = 0.0;
    { MotorController controller(std::make_unique<FakePwm>(duty), MotorConfig{}); EXPECT_GT(duty, 0.0); }
    EXPECT_EQ(duty, 0.0);
}

TEST(Pid, DoesNotWindUp) {
    Pid pid({0.003, 0.01, 0.0}, 0.0, 0.8);
    for (int i = 0; i < 5000; ++i) pid.update(300, 100, 0.02);  // saturated for 100 s
    EXPECT_LT(pid.update(300, 420, 0.02), 0.8);
}

TEST(SysfsPwm, WritesFixedPeriodAndDuty) {
    const auto chip = std::filesystem::temp_directory_path() / ("pwmtest" + std::to_string(getpid()));
    std::filesystem::create_directories(chip / "pwm1");
    for (const char* f : {"period", "duty_cycle", "enable"}) std::ofstream(chip / "pwm1" / f) << 0;
    const auto value = [&chip](const char* f) {
        long v = -1;
        std::ifstream(chip / "pwm1" / f) >> v;
        return v;
    };
    {
        SysfsPwm pwm(chip, 1);
        EXPECT_THROW(pwm.set_duty(0.5), std::logic_error);
        pwm.start(10000);
        pwm.set_duty(0.25);
        EXPECT_EQ(value("period"), 100000);
        EXPECT_EQ(value("duty_cycle"), 25000);
        EXPECT_EQ(value("enable"), 1);
    }
    EXPECT_EQ(value("duty_cycle"), 0);
    EXPECT_EQ(value("enable"), 0);
    std::filesystem::remove_all(chip);
    EXPECT_THROW(SysfsPwm(chip, 1).start(10000), std::system_error);
}
