#pragma once

#include "EZ-Template/piston.hpp"
#include "pros/motors.hpp"

namespace bot {

class PistonClaw {
public:
    explicit PistonClaw(ez::Piston& piston);

    void open();
    void close();
    void toggle();

private:
    ez::Piston& piston_;
};

struct RatchetClawConfig {
    // Motor speed as a percentage of the configured cartridge's rated RPM.
    int intakeVelocityPercent = 100;
    int openVelocityPercent = 100;
};

class RatchetClaw {
public:
    explicit RatchetClaw(
        pros::Motor& motor,
        RatchetClawConfig config = {}
    );

    // Spins in the ratchet's intake direction.
    void intake();
    // Reverses the motor to pull the claw open.
    void open();
    void stop();

private:
    pros::Motor& motor_;
    RatchetClawConfig config_;
};

} // namespace bot
