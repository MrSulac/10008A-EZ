#include "main.h"
#include "bot/config.hpp"
#include "autons/auton-config.hpp"

void test() {
    chassis.odom_xyt_set(0.235,-62.508,0);
    chassis.pid_wait();

    chassis.pid_odom_set({{-17.396,-48.182,282.529}, ez::fwd, 100}, true);
    chassis.pid_wait();
    chassis.pid_odom_set({{0.235,-37.714,0}, ez::rev, 100}, true);
    chassis.pid_wait();
    chassis.pid_odom_set({{0.235,-7.135,0}, ez::fwd, 100}, true);
    chassis.pid_wait();
}