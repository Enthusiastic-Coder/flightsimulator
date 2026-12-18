#pragma once

#include "DataRecorder.h"

class FlightRecorder : public DataRecorder
{
public:
    void hookEuler(const Vector3D& euler);

protected:
    double interpolateDouble(int offset, double start, double end, double fraction) const override;

private:
    int _headingOffset = -1;
    int _bankOffset = -1;
    int _pitchOffset = -1;
};
