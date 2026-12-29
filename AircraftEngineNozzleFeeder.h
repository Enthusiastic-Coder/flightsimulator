#pragma once

#include "AircraftEngineForceGenerator.h"
#include "HarrierReactionControl.h"
#include "HarrierAssistance.h"
#include "HarrierHover.h"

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
        HarrierAssistance::Output assistance;
        Vector3D requestedMoment, achievableMoment, deliveredMoment, propulsionForce;
        double weight=0, aeroUp=0, propulsionUp=0, normalScale=1;
        bool supportLimited=false, supportSample=false;
    };
    const ReactionState& reactionState() const { return _reactionState; }
    void setReactionJets(const std::array<AircraftEngineNozzleBleeder*,HarrierReactionControl::Count>& jets);
    void setReactionInput(const Vector3F&,bool enabled);
    void resetAssistance() { _controller.reset(); }
    HarrierAssistance::Mode assistanceMode=HarrierAssistance::Mode::Stage5;
    bool manageReactionBudget=false;
    HarrierHover::Settings hoverSettings;
    const HarrierHover::Output& hoverState() const { return _hover.output(); }
    void resetHover() { _hover.reset(); }
    void suspendHover() { _hover.suspend(); }
    void clearAssistanceForReplay();

	void attachBleeder(AircraftEngineNozzleBleeder* bleeder);
	float availableThrust();
	bool bleedOn();
	float getEnergy() const;

protected:
	float requestThrust(float fThrust);

	void onApplyForce(Particle *p, double dt) override;

private:
    void prepareReaction(GSRigidBody& body,double dt);
    void prepareHover(GSRigidBody& body,double dt);
    Vector3D mainDirection();
	float _fThrustLeft;
	bool _bBleedOn;
	float _fEnergy;
	std::vector<AircraftEngineNozzleBleeder*> _nozzles;
    std::array<AircraftEngineNozzleBleeder*,HarrierReactionControl::Count> _reactionJets{};
    Vector3D _pilot;
    bool _reactionEnabled=false;
    ReactionState _reactionState;
    HarrierAssistance::Controller _controller;
    HarrierHover::Controller _hover;
};
