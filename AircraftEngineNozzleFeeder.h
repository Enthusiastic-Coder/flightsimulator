#pragma once

#include "AircraftEngineForceGenerator.h"
#include "HarrierReactionControl.h"

class AircraftEngineNozzleBleeder;

class AircraftEngineNozzleFeeder : public AircraftEngineForceGenerator
{
	friend class AircraftEngineNozzleBleeder;
public:
	AircraftEngineNozzleFeeder();
    struct ReactionState
    {
        bool enabled=false;
        Vector3D pilot, rates, damping;
        double airspeed=0, speedFactor=0, nozzleFactor=0, scale=1, budget=0;
    };
    const ReactionState& reactionState() const { return _reactionState; }
    void setReactionJets(const std::array<AircraftEngineNozzleBleeder*,HarrierReactionControl::Count>& jets);
    void setReactionInput(const Vector3F&,bool enabled);

	void attachBleeder(AircraftEngineNozzleBleeder* bleeder);
	float availableThrust();
	bool bleedOn();
	float getEnergy() const;

protected:
	float requestThrust(float fThrust);

	void onApplyForce(Particle *p, double dt) override;

private:
    void prepareReaction(GSRigidBody& body);
	float _fThrustLeft;
	bool _bBleedOn;
	float _fEnergy;
	std::vector<AircraftEngineNozzleBleeder*> _nozzles;
    std::array<AircraftEngineNozzleBleeder*,HarrierReactionControl::Count> _reactionJets{};
    Vector3D _pilot;
    bool _reactionEnabled=false;
    ReactionState _reactionState;
};
