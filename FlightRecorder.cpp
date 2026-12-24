#include "stdafx.h"
#include "FlightRecorder.h"
#include <jibbs/math/MathSupport.h>
#include <glm/gtc/quaternion.hpp>
#include <cstring>

bool FlightRecorder::seekForVideo(double seconds)
{
    _videoOrientation.reset();
    _sampleVideoOrientation = true;
    const bool applied = seek(seconds);
    _sampleVideoOrientation = false;
    return applied;
}

void FlightRecorder::interpolateChannels(const unsigned char* start, const unsigned char* end, double fraction)
{
    if (!_sampleVideoOrientation || _pitchOffset < 0 || _headingOffset < 0 || _bankOffset < 0)
        return;

    const auto orientation = [this](const unsigned char* sample) {
        const auto read = [sample](int offset) {
            double angle;
            std::memcpy(&angle, sample + offset, sizeof(angle));
            return angle;
        };
        const auto q = MathSupport<double>::MakeQOrientation(read(_pitchOffset), read(_headingOffset), read(_bankOffset));
        return glm::dquat(q.n, q.v.x, q.v.y, q.v.z);
    };
    const auto q = glm::normalize(glm::slerp(orientation(start), orientation(end), fraction));
    _videoOrientation.emplace(q.w, q.x, q.y, q.z);
}

void FlightRecorder::hookEuler(const Vector3D& euler)
{
    _pitchOffset = addDataRef(euler.x);
    _headingOffset = addDataRef(euler.y);
    _bankOffset = addDataRef(euler.z);
}

void FlightRecorder::hookWorldPosition(const Vector3D& position)
{
    _worldPositionOffset = addDataRef(position);
}

std::optional<Vector3D> FlightRecorder::worldPositionAt(double seconds) const
{
    return sampleDoubleVector(_worldPositionOffset, seconds);
}

void FlightRecorder::hookMouseJoystick(RecordedMouseJoystick& state)
{
    constexpr unsigned int joystickVersion = 2;
    addOptionalDataRef(state.x, false, joystickVersion);
    addOptionalDataRef(state.y, false, joystickVersion);
    addOptionalDataRef(state.rollCommand, false, joystickVersion);
    addOptionalDataRef(state.pitchCommand, false, joystickVersion);
    addOptionalDataRef(state.enabled, true, joystickVersion);
    addOptionalDataRef(state.buttonPressed, true, joystickVersion);
    addOptionalDataRef(state.available, true, joystickVersion);
}

double FlightRecorder::interpolateDouble(int offset, double start, double end, double fraction) const
{
    if (offset == _headingOffset)
    {
        if (start < 0)
            start += 360;
        if (end < 0)
            end += 360;
        if (start < 90 && end > 270)
            end -= 360;
        else if (end < 90 && start > 270)
            start -= 360;
    }
    else if (offset == _bankOffset || offset == _pitchOffset)
    {
        if (start < -90 && end > 90)
            end -= 360;
        else if (end < -90 && start > 90)
            start -= 360;
    }

    return DataRecorder::interpolateDouble(offset, start, end, fraction);
}
