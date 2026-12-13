#include "bot/claw.hpp"

namespace bot {
namespace {

int cartridgeMaxRpm(pros::Motor& motor) {
    switch (motor.get_gearing()) {
        case pros::MotorGears::red: return 100;
        case pros::MotorGears::green: return 200;
        case pros::MotorGears::blue: return 600;
        default: return 200;
    }
}

int percentToRpm(int percent, int maxRpm) {
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    return percent * maxRpm / 100;
}

} // namespace

PistonClaw::PistonClaw(ez::Piston& piston) : piston_(piston) {}

void PistonClaw::open() {
    piston_.set(false);
}

void PistonClaw::close() {
    piston_.set(true);
}

void PistonClaw::toggle() {
    piston_.set(!piston_.get());
}

RatchetClaw::RatchetClaw(pros::Motor& motor, RatchetClawConfig config)
    : motor_(motor), config_(config) {}

void RatchetClaw::intake() {
    motor_.move_velocity(percentToRpm(
        config_.intakeVelocityPercent,
        cartridgeMaxRpm(motor_)
    ));
}

void RatchetClaw::open() {
    motor_.move_velocity(-percentToRpm(
        config_.openVelocityPercent,
        cartridgeMaxRpm(motor_)
    ));
}

void RatchetClaw::stop() {
    motor_.move_velocity(0);
}

} // namespace bot
