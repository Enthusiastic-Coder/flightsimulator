#include "stdafx.h"
#include "FlightRecorder.h"

void FlightRecorder::hookEuler(const Vector3D& euler)
{
    _pitchOffset = addDataRef(euler.x);
    _headingOffset = addDataRef(euler.y);
    _bankOffset = addDataRef(euler.z);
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
