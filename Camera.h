#pragma once

#include <deque>
#include <optional>
#include <jibbs/vector/vector3.h>
#include "CameraView.h"

class FlightRecorder;

class Camera
{
public:
    Camera();

    void moveForwards(double units, double diffang = 0.0f);
    void moveUp(float fDist);

    void incrOrientation(float x, float y, float z);
    void incrZoom(float fZoom);

    void setZOrientation(float z);
    void setZoom(float fZoom);

    void onUpdate(double dt, bool handheld = false);
    void sampleHandheldTarget(double seconds, const Vector3D& position);

    void setRemoteViewPtr(CameraView *view);
    CameraView *localView();
    CameraView renderView(bool handheld, double seconds, double presentationSeconds,
                          const FlightRecorder* replay, bool interactive);
    CameraView* remoteView();
    void fastForwardLocalView();

    bool inTraverseMode() const;

private:
    struct HandheldTarget
    {
        double seconds;
        Vector3D position;
    };

    std::optional<Vector3D> liveHandheldTargetAt(double seconds) const;
    CameraView handheldView(double seconds, const FlightRecorder* replay) const;

    CameraView* _remoteView;
    CameraView _localView;

    Vector3F _velocity;
    Vector3F _acceleration;
    bool _bInTraverse = false;
    std::deque<HandheldTarget> _handheldTargets;
    std::optional<CameraView> _lastRenderedView;
    std::optional<CameraView> _handheldEntryView;
    double _handheldEntrySeconds = 0;
    bool _renderedHandheld = false;
};
