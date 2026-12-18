#pragma once

#include "DataRecorder.h"

struct RecordedMouseJoystick
{
    double x = 0.0;
    double y = 0.0;
    float rollCommand = 0.0f;
    float pitchCommand = 0.0f;
    int enabled = 0;
    int buttonPressed = 0;
    int available = 0;
};

class FlightRecorder : public DataRecorder
{
public:
    void hookEuler(const Vector3D& euler);
    void hookMouseJoystick(RecordedMouseJoystick& state);

protected:
    double interpolateDouble(int offset, double start, double end, double fraction) const override;

private:
    int _headingOffset = -1;
    int _bankOffset = -1;
    int _pitchOffset = -1;
};
