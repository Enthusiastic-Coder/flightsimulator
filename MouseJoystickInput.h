#pragma once

#include <algorithm>

struct MouseJoystickAxes
{
    double roll = 0.0;
    double pitch = 0.0;
};

struct MouseJoystickSettings
{
    static constexpr double maxDeadzone = 0.30;
    static constexpr double minSensitivity = 0.25;
    static constexpr double maxSensitivity = 3.0;

    double deadzone = 0.02;
    double rollSensitivity = 1.0;
    double pitchSensitivity = 1.0;
    double exponential = 0.0;

    MouseJoystickSettings bounded() const
    {
        return {std::clamp(deadzone, 0.0, maxDeadzone),
                std::clamp(rollSensitivity, minSensitivity, maxSensitivity),
                std::clamp(pitchSensitivity, minSensitivity, maxSensitivity),
                std::clamp(exponential, 0.0, 1.0)};
    }

    MouseJoystickAxes map(MouseJoystickAxes normalised) const
    {
        return {mapAxis(normalised.roll, rollSensitivity), mapAxis(normalised.pitch, pitchSensitivity)};
    }

private:
    double mapAxis(double input, double sensitivity) const
    {
        const double magnitude = input < 0.0 ? -input : input;
        const double travel = std::clamp((magnitude - deadzone) / (1.0 - deadzone), 0.0, 1.0);
        // Sensitivity changes the slope while anchoring zero and full travel.
        const double adjusted = sensitivity * travel / (1.0 + (sensitivity - 1.0) * travel);
        const double output = adjusted * (1.0 - exponential + exponential * adjusted * adjusted);
        return input < 0.0 ? -output : output;
    }
};

struct MouseJoystickInput
{
    // Displacement is in logical pixels. Positive roll is right, positive pitch is up.
    MouseJoystickAxes displacement;
    MouseJoystickAxes normalised;
    MouseJoystickAxes processed;
    bool suppressed = true;
};

struct FlightControlDeflections
{
    // Roll and pitch report the left aileron and elevator angles in degrees.
    MouseJoystickAxes commanded;
    MouseJoystickAxes actual;
};
