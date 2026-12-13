#include "bot/lift.hpp"

#include <cmath>

namespace bot {
namespace {

constexpr double PI = 3.14159;
constexpr double MAX_MOTOR_VOLTAGE_MV = 12000.0;

double clampVoltage(double voltage) {
    if (voltage > MAX_MOTOR_VOLTAGE_MV) return MAX_MOTOR_VOLTAGE_MV;
    if (voltage < -MAX_MOTOR_VOLTAGE_MV) return -MAX_MOTOR_VOLTAGE_MV;
    return voltage;
}

}

double degreesToHeight(
    double armAngleDegrees,
    double startingOffsetHeight,
    double armLength
) {
    return startingOffsetHeight +
        armLength * std::sin(armAngleDegrees * PI / 180.0);
}

Lift::Lift(
    std::initializer_list<pros::Motor*> motors,
    LiftConfig config
) : motors_(motors), config_(config) {
    if (config_.loopPeriodMs < 1) config_.loopPeriodMs = 10;
}

void Lift::setTargetHeight(double targetHeight) {
    const double maxHeight = getMaxHeight();
    const double minHeight = config_.startingOffsetHeight;
    if (targetHeight > maxHeight) targetHeight = maxHeight;
    if (targetHeight < minHeight) targetHeight = minHeight;
    targetHeight_.store(targetHeight);
}

double Lift::getTargetHeight() const {
    return targetHeight_.load();
}

// Arm Angle is from Horizontal, so 0 degrees is horizontal and 90 degrees is vertical.
double Lift::getMaxHeight() const {
    return degreesToHeight(
        config_.maxArmAngleDegrees,
        config_.startingOffsetHeight,
        config_.armLength
    );
}

double Lift::getCurrentHeight() const {
    if (motors_.empty() || motors_.front() == nullptr)
        return config_.startingOffsetHeight;

    const double motorPositionDegrees = motors_.front()->get_position();
    const double armAngleDegrees =
        config_.armAngleOffsetDegrees +
        motorPositionDegrees * config_.armDegreesPerMotorDegree;
    return degreesToHeight(
        armAngleDegrees,
        config_.startingOffsetHeight,
        config_.armLength
    );
}

int Lift::update() {
    if (motors_.empty() || motors_.front() == nullptr) return 0;

    // Use the first lift motor's encoder for position and velocity feedback.
    const double motorPositionDegrees = motors_.front()->get_position();
    const double motorVelocityRpm = motors_.front()->get_actual_velocity();
    const double armVelocityDegreesPerSecond = motorVelocityRpm * 6.0 *
        config_.armDegreesPerMotorDegree;

    const double armAngleDegrees =
        config_.armAngleOffsetDegrees +
        motorPositionDegrees * config_.armDegreesPerMotorDegree;
    const double armAngleRadians = armAngleDegrees * PI / 180.0;
    const double currentHeight = degreesToHeight(armAngleDegrees,
        config_.startingOffsetHeight, config_.armLength);
    const double heightError = targetHeight_.load() - currentHeight;

    // Gravity compensation holds the lift against its load; feedback drives
    // position error toward zero and damps motion.
    const double feedforwardMv = config_.kG * std::cos(armAngleRadians);
    const double feedbackMv =
        config_.kP * heightError -
        config_.kD * armVelocityDegreesPerSecond;
    const int voltageMv = static_cast<int>(
        std::lround(clampVoltage(feedforwardMv + feedbackMv))
    );

    for (pros::Motor* motor : motors_) {
        if (motor != nullptr) motor->move_voltage(voltageMv);
    }
    return voltageMv;
}

void Lift::run() {
    running_.store(true);
    while (running_.load()) {
        update();
        pros::delay(config_.loopPeriodMs);
    }
    for (pros::Motor* motor : motors_) {
        if (motor != nullptr) motor->move_voltage(0);
    }
}

void Lift::stop() {
    running_.store(false);
}

} // namespace bot
