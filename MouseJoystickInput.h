#pragma once

#include <algorithm>
#include <array>

enum class MouseJoystickProfile { A320, A380, SR22, Harrier };
enum class MouseFlightMode { RelativeMouse, VirtualJoystick };
inline constexpr std::array mouseJoystickProfileNames{"A320", "A380", "SR22", "Harrier"};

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
    static constexpr double minTravelGain = 0.25;

    double deadzone = 0.02;
    double rollSensitivity = 1.0;
    double pitchSensitivity = 1.0;
    double rollExpo = 0.60;
    double pitchExpo = 0.70;
    double travelGain = 1.0;

    static MouseJoystickSettings defaultsFor(MouseJoystickProfile profile);

    MouseJoystickSettings bounded() const
    {
        return {std::clamp(deadzone, 0.0, maxDeadzone),
                std::clamp(rollSensitivity, minSensitivity, maxSensitivity),
                std::clamp(pitchSensitivity, minSensitivity, maxSensitivity),
                std::clamp(rollExpo, 0.0, 1.0),
                std::clamp(pitchExpo, 0.0, 1.0),
                std::clamp(travelGain, minTravelGain, 1.0)};
    }

    MouseJoystickAxes map(MouseJoystickAxes normalised) const
    {
        return {mapAxis(normalised.roll, rollSensitivity, rollExpo),
                mapAxis(normalised.pitch, pitchSensitivity, pitchExpo)};
    }

private:
    double mapAxis(double input, double sensitivity, double expo) const
    {
        const double magnitude = input < 0.0 ? -input : input;
        const double travel = std::clamp((magnitude - deadzone) / (1.0 - deadzone), 0.0, 1.0);
        // Sensitivity changes the slope while anchoring zero and full travel.
        const double gain = travelGain * sensitivity;
        const double adjusted = gain * travel / (1.0 + (gain - 1.0) * travel);
        const double output = (1.0 - expo) * adjusted + expo * adjusted * adjusted * adjusted;
        return input < 0.0 ? -output : output;
    }
};

inline MouseJoystickSettings MouseJoystickSettings::defaultsFor(MouseJoystickProfile profile)
{
    MouseJoystickSettings settings;
    if (profile == MouseJoystickProfile::A320 || profile == MouseJoystickProfile::A380)
        settings.travelGain = 0.65;
    if (profile == MouseJoystickProfile::A320)
    {
        settings.pitchSensitivity = 0.50;
        settings.pitchExpo = 0.90;
    }
    return settings;
}

struct MouseJoystickLayout
{
    static constexpr double minSize = 0.15;

    // Position is a fraction of the available travel after accounting for size.
    double x = 0.50;
    double y = 0.50;
    double width = 0.20;
    double height = 0.40;

    static MouseJoystickLayout defaultsFor(MouseJoystickProfile profile)
    {
        if (profile == MouseJoystickProfile::A320 || profile == MouseJoystickProfile::A380)
            return {0.50, 0.80, 0.82, 0.40};
        return {};
    }

    MouseJoystickLayout bounded() const
    {
        return {std::clamp(x, 0.0, 1.0), std::clamp(y, 0.0, 1.0),
                std::clamp(width, minSize, 1.0), std::clamp(height, minSize, 1.0)};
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
