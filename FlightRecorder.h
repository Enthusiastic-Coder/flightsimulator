#pragma once

#include "DataRecorder.h"
#include <optional>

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
    void hookWorldPosition(const Vector3D& position);
    std::optional<Vector3D> worldPositionAt(double seconds) const;
    void hookMouseJoystick(RecordedMouseJoystick& state);
    bool seekForVideo(double seconds);
    const std::optional<QuarternionD>& videoOrientation() const { return _videoOrientation; }

protected:
    void interpolateChannels(const unsigned char* start, const unsigned char* end, double fraction) override;
    double interpolateDouble(int offset, double start, double end, double fraction) const override;

private:
    bool _sampleVideoOrientation = false;
    std::optional<QuarternionD> _videoOrientation;
    int _headingOffset = -1;
    int _bankOffset = -1;
    int _pitchOffset = -1;
    int _worldPositionOffset = -1;
};
