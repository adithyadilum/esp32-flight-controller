#include "flight_control_math.h"

#include <cstdlib>
#include <iostream>
#include <limits>

using flight_control::mixMotorPulses;
using flight_control::PIDController;

namespace
{

void expect(bool condition, const char *message)
{
    if (!condition)
    {
        std::cerr << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

bool near(double actual, double expected)
{
    return std::abs(actual - expected) < 1e-6;
}

void testPidPauseAndRollover()
{
    PIDController pid;
    pid.initialize(2, 1, 0, -100, 100, 0.0f);
    pid.setSetpointSmoothing(1);
    pid.setpoint = 10;
    pid.input = 4;

    pid.enable(UINT32_MAX - 9);
    expect(near(pid.compute(10), 12.12), "PID must integrate over 20 ms across clock rollover");
    expect(near(pid.getLastDt(), 0.02), "PID elapsed time must be in seconds");

    pid.disable();
    expect(near(pid.compute(60000), 0), "Disabled PID must produce no output");
    pid.enable(60000);
    expect(near(pid.compute(60000), 0), "PID must reset its output on re-enable");
    expect(near(pid.compute(60020), 12.12), "PID must exclude time spent disabled");
}

void testPidDerivativeAndIntegralGate()
{
    PIDController pid;
    pid.initialize(0, 0, 0.5, -100, 100, 0.0f);
    pid.setDerivativeFilter(1);
    pid.setSetpointSmoothing(1);
    pid.input = 20;
    pid.enable(100);
    pid.setpoint = 50;
    expect(near(pid.compute(120), 0), "Setpoint changes must not kick the derivative term");
    pid.input = 22;
    expect(near(pid.compute(140), -50), "Derivative must oppose the measurement change");

    pid.initialize(5, 1, 0, -10, 10, 0.0f);
    pid.setSetpointSmoothing(1);
    pid.setpoint = 4;
    pid.enable(200);
    expect(near(pid.compute(220), 10) && pid.isOutputSaturated(), "PID must clamp output at its limit");
    const double integral = pid.getIntegralTerm();
    pid.compute(240);
    expect(near(pid.getIntegralTerm(), integral), "Integral must stop accumulating into saturation");
    pid.setpoint = -4;
    expect(near(pid.compute(260), -10), "PID must respond when the error changes sign");
    pid.setIntegralEnabled(false, false);
    pid.setpoint = 0.5;
    pid.compute(280);
    expect(near(pid.getIntegralTerm(), 0), "The integral gate must block new accumulation");
}

void testMixer()
{
    constexpr int minimum = 1000;
    constexpr int maximum = 2000;
    expect(mixMotorPulses(1500, 0, 0, 0, minimum, maximum) == std::array<int, 4>{{1500, 1500, 1500, 1500}},
           "Neutral axes must preserve throttle on all motors");
    expect(mixMotorPulses(1500, 200, 0, 0, minimum, maximum) == std::array<int, 4>{{1300, 1300, 1700, 1700}},
           "Roll correction must preserve X-frame motor order");
    expect(mixMotorPulses(1500, 0, 200, 0, minimum, maximum) == std::array<int, 4>{{1300, 1700, 1300, 1700}},
           "Pitch correction must preserve X-frame motor order");
    expect(mixMotorPulses(1500, 0, 0, 150, minimum, maximum) == std::array<int, 4>{{1650, 1350, 1350, 1650}},
           "Yaw correction must preserve X-frame motor order");
    expect(mixMotorPulses(1950, 200, 200, 150, minimum, maximum) == std::array<int, 4>{{1700, 1800, 1800, 2000}},
           "Upper saturation must scale positive corrections independently");
    expect(mixMotorPulses(1050, 200, 200, 150, minimum, maximum) == std::array<int, 4>{{1000, 1020, 1020, 1600}},
           "Lower saturation must scale negative corrections independently");
    expect(mixMotorPulses(1950, 100, 100, 75, minimum, maximum) == std::array<int, 4>{{1825, 1875, 1875, 2000}},
           "The mixer must also support the development sketch's gains");
    expect(mixMotorPulses(1500, std::numeric_limits<float>::quiet_NaN(), 0, 0, minimum, maximum) ==
               std::array<int, 4>{{minimum, minimum, minimum, minimum}},
           "Invalid corrections must fall back to the minimum pulse");

    for (int throttle = minimum - 100; throttle <= maximum + 100; throttle += 100)
    {
        for (int roll = -200; roll <= 200; roll += 100)
        {
            for (int pitch = -200; pitch <= 200; pitch += 100)
            {
                for (int yaw = -150; yaw <= 150; yaw += 75)
                {
                    for (int pulse : mixMotorPulses(throttle, roll, pitch, yaw, minimum, maximum))
                    {
                        expect(pulse >= minimum && pulse <= maximum, "Every mixed pulse must stay within ESC limits");
                    }
                }
            }
        }
    }
}

} // namespace

int main()
{
    testPidPauseAndRollover();
    testPidDerivativeAndIntegralGate();
    testMixer();
    std::cout << "PID and motor mixer checks passed\n";
}
