#pragma once

#include <algorithm>
#include <initializer_list>
#include <vector>
#include "AeroWheelSpringForceGenerator.h"
#include "WorldSystem.h"
#include "HeightData.h"
#include "TrackerAircraftExterior.h"

struct LandingGearState
{
    double extension = 1.0;
    int commandedDown = 1;

    bool downLocked() const { return commandedDown && extension >= 1.0; }
    bool upLocked() const { return !commandedDown && extension <= 0.0; }
};

class AircraftLandingGear
{
public:
    AircraftLandingGear(std::initializer_list<AeroWheelSpringForceGenerator*> wheels) : _wheels(wheels) {}

    static constexpr double travelSeconds = 7.0;

    LandingGearState state(bool playback) const
    {
        return playback ? _recordedState : LandingGearState{_extension, _down};
    }

    void setRecorderHook(FlightRecorder& recorder)
    {
        recorder.addOptionalDataRef(_recordedState.extension);
        recorder.addOptionalDataRef(_recordedState.commandedDown, true);
    }

    bool toggle(GSRigidBody& body)
    {
        if (_down)
        {
            for (auto* wheel : _wheels)
            {
                HeightData ground;
                const auto contact = body.toNonLocalTranslateFrame(
                    wheel->spring().separatorPosition(wheel->getContactPoint()));
                if (wheel->getWorld() && wheel->getWorld()->getHeightFromPosition(contact, ground) &&
                    ground.Height() <= 0.25f)
                    return false;
            }
        }
        _down = !_down;
        _recordedState = state(false);
        return true;
    }

    void update(double seconds)
    {
        _time += seconds;
        _extension = std::clamp(_extension + (_down ? seconds : -seconds) / travelSeconds, 0.0, 1.0);
        _recordedState = state(false);
        for (auto* wheel : _wheels)
        {
            wheel->setGearDeployment(_extension);
            wheel->setGearContactEnabled(_down && _extension >= 1.0);
        }
    }

    void reset()
    {
        _down = true;
        _extension = 1.0;
        update(0.0);
    }

    AircraftExteriorPose pose(bool playback) const
    {
        AircraftExteriorPose pose;
        pose.gear = state(playback).extension;
        pose.time = _time;
        pose.steering = static_cast<float>(_wheels.front()->spring().getSteeringAngle());
        for (std::size_t index = 0; index < _wheels.size(); ++index)
        {
            auto& spring = _wheels[index]->spring();
            pose.suspension[index] = static_cast<float>(spring.displacementDistance());
            pose.wheelAngle[index] = static_cast<float>(spring.wheelAnglePosition());
        }
        return pose;
    }

private:
    std::vector<AeroWheelSpringForceGenerator*> _wheels;
    double _extension = 1.0;
    double _time = 0.0;
    bool _down = true;
    LandingGearState _recordedState;
};
