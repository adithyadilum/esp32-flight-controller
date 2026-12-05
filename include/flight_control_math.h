#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace flight_control
{

template <typename T>
constexpr T clampValue(T value, T lower, T upper)
{
    return value < lower ? lower : (value > upper ? upper : value);
}

// Time is supplied in ESP32 milliseconds so subtraction also works across rollover.
struct PIDController
{
    double setpoint;
    double smoothedSetpoint; // For setpoint smoothing
    double input;
    double filteredInput; // For derivative filtering
    double output;
    double kp, ki, kd;
    double lastFilteredInput;
    double iTerm;
    double outputMin, outputMax;
    double iTermMin, iTermMax; // Separate integral limits for anti-windup
    uint32_t lastTime;
    float integralLeak;
    bool enabled;
    bool allowIntegral; // Gating flag for integrator (throttle / on-ground suppression)

    // Cached last-loop terms for accurate diagnostics (avoid recomputation artifacts)
    double lastPTerm;
    double lastITerm;
    double lastDTerm;
    double lastDt; // seconds

    // Derivative filtering
    double derivativeAlpha; // Low-pass filter coefficient for derivative

    // Setpoint smoothing
    double setpointAlpha; // Smoothing factor for setpoint changes

    // Anti-windup flags
    bool wasOutputSaturated;
    bool wasIntegralSaturated;

    void initialize(double p, double i, double d, double minOut, double maxOut, float leak)
    {
        kp = p;
        ki = i;
        kd = d;
        outputMin = minOut;
        outputMax = maxOut;

        // Set integral limits to 50% of output range to prevent windup
        double range = outputMax - outputMin;
        iTermMin = outputMin + range * 0.25;
        iTermMax = outputMax - range * 0.25;

        input = 0;
        output = 0;
        lastFilteredInput = 0;
        filteredInput = 0;
        iTerm = 0;
        setpoint = 0;
        smoothedSetpoint = 0;
        lastTime = 0;
        integralLeak = leak;
        enabled = false;
        wasOutputSaturated = false;
        wasIntegralSaturated = false;
        allowIntegral = true;
        lastPTerm = 0;
        lastITerm = 0;
        lastDTerm = 0;
        lastDt = 0;

        // Filter coefficients (higher = more filtering)
        derivativeAlpha = 0.1; // 10% new, 90% old for derivative
        setpointAlpha = 0.05;  // 5% new, 95% old for setpoint smoothing
    }

    double compute(uint32_t now)
    {
        if (!enabled)
            return 0;

        double dt = static_cast<double>(now - lastTime) / 1000.0; // Convert to seconds for proper units

        // Only compute if sufficient time has passed (minimum 1ms)
        if (dt < 0.001)
            return output;

        // Setpoint smoothing - gradual transition to new setpoint
        smoothedSetpoint = smoothedSetpoint + setpointAlpha * (setpoint - smoothedSetpoint);

        // Input filtering for derivative term
        filteredInput = filteredInput + derivativeAlpha * (input - filteredInput);

        double error = smoothedSetpoint - input;

        // Proportional term
        double pTerm = kp * error;

        // Integral term with advanced anti-windup
        // Only accumulate integral if output is not saturated OR error is helping to reduce saturation
        const bool shouldAccumulateIntegral = !wasOutputSaturated ||
                                             (error > 0 && output <= outputMin) ||
                                             (error < 0 && output >= outputMax);
        if (shouldAccumulateIntegral && allowIntegral && ki != 0.0)
        {
            iTerm += ki * error * dt;

            // Clamp integral term to prevent windup
            wasIntegralSaturated = false;
            if (iTerm > iTermMax)
            {
                iTerm = iTermMax;
                wasIntegralSaturated = true;
            }
            else if (iTerm < iTermMin)
            {
                iTerm = iTermMin;
                wasIntegralSaturated = true;
            }
        }

        // Derivative term with filtered input to reduce noise
        const double dInput = (filteredInput - lastFilteredInput) / dt;
        double dTerm = -kd * dInput; // Negative because we want to reduce rate of change (derivative-on-measurement)

        // Compute final output
        double rawOutput = pTerm + iTerm + dTerm;

        // Output saturation/clamping
        output = rawOutput;
        if (output > outputMax)
        {
            output = outputMax;
            wasOutputSaturated = true;
        }
        else if (output < outputMin)
        {
            output = outputMin;
            wasOutputSaturated = true;
        }
        else
        {
            wasOutputSaturated = false;
        }

        // Remember values for next iteration
        lastFilteredInput = filteredInput;
        lastTime = now;

        // Store diagnostic terms
        lastPTerm = pTerm;
        lastITerm = iTerm;
        lastDTerm = dTerm;
        lastDt = dt;

        // iTerm leak: bleed accumulated bias slowly when enabled to prevent long-term windup memory
        if (allowIntegral && integralLeak > 0.0f)
        {
            iTerm *= (1.0 - integralLeak);
        }

        return output;
    }

private:
    void resetMeasurementHistory(uint32_t now)
    {
        iTerm = 0;
        output = 0;
        lastFilteredInput = input;
        filteredInput = input;
        lastTime = now;
        wasOutputSaturated = false;
        wasIntegralSaturated = false;
        lastPTerm = 0;
        lastITerm = 0;
        lastDTerm = 0;
        lastDt = 0;
    }

public:
    void reset(uint32_t now)
    {
        resetMeasurementHistory(now);
        smoothedSetpoint = setpoint;
    }

    void enable(uint32_t now)
    {
        if (!enabled)
        {
            resetMeasurementHistory(now);
            enabled = true;
        }
    }

    void disable() { enabled = false; }

    void setDerivativeFilter(double alpha)
    {
        derivativeAlpha = clampValue(alpha, 0.01, 1.0); // Limit to reasonable range
    }

    void setSetpointSmoothing(double alpha)
    {
        setpointAlpha = clampValue(alpha, 0.01, 1.0); // Limit to reasonable range
    }

    void setIntegralEnabled(bool enable, bool resetOnDisable = true)
    {
        allowIntegral = enable;
        if (!enable && resetOnDisable)
        {
            // Decay integral smoothly instead of hard zero to avoid step in output
            iTerm *= 0.5;
        }
    }

    void setIntegralLimits(double minPercent, double maxPercent)
    {
        double range = outputMax - outputMin;
        iTermMin = outputMin + range * clampValue(minPercent, 0.0, 0.5);
        iTermMax = outputMax - range * clampValue(maxPercent, 0.0, 0.5);
    }

    // Diagnostic functions
    double getProportionalTerm() const { return lastPTerm; }
    double getIntegralTerm() const { return lastITerm; }
    double getDerivativeTerm() const { return lastDTerm; }
    double getLastDt() const { return lastDt; }
    bool isOutputSaturated() const { return wasOutputSaturated; }
    bool isIntegralSaturated() const { return wasIntegralSaturated; }
};

// Pulse order follows the X-frame: front right, back right, front left, back left.
// Each axis correction is already scaled to microseconds by the caller.
inline std::array<int, 4> mixMotorPulses(float throttle, float roll, float pitch, float yaw,
                                       int minPulse, int maxPulse)
{
    if (!std::isfinite(throttle) || !std::isfinite(roll) ||
        !std::isfinite(pitch) || !std::isfinite(yaw))
    {
        return {{minPulse, minPulse, minPulse, minPulse}};
    }

    const float lower = static_cast<float>(minPulse);
    const float upper = static_cast<float>(maxPulse);
    throttle = clampValue(throttle, lower, upper);
    const std::array<float, 4> corrections{{
        -roll - pitch + yaw,
        -roll + pitch - yaw,
        roll - pitch - yaw,
        roll + pitch + yaw,
    }};

    float highest = 0.0f;
    float lowest = 0.0f;
    for (float correction : corrections)
    {
        if (correction > highest)
            highest = correction;
        if (correction < lowest)
            lowest = correction;
    }

    const float upperHeadroom = upper - throttle;
    const float lowerHeadroom = throttle - lower;
    const float positiveScale = highest > upperHeadroom ? upperHeadroom / highest : 1.0f;
    const float negativeScale = -lowest > lowerHeadroom ? lowerHeadroom / -lowest : 1.0f;

    std::array<int, 4> pulses{};
    for (std::size_t motor = 0; motor < pulses.size(); ++motor)
    {
        const float correction = corrections[motor];
        const float scale = correction >= 0.0f ? positiveScale : negativeScale;
        pulses[motor] = static_cast<int>(clampValue(throttle + scale * correction, lower, upper));
    }
    return pulses;
}

} // namespace flight_control
