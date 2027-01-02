#include "StdAfx.h"
#include "AtmospherePersistence.h"
#include "JSONRigidBody.h"
#include "StepImpulseAudit.h"
#include "CoupledImpact.h"
#include "ImpactExperiment.h"
#include "MechanicalTravel.h"
#include "IntegratedContact.h"
#include "PhysicsKernel.h"
#include "PresentationPose.h"
#include "SuspensionClock.h"
#include "WheelDynamics.h"
#include "BrakeStudy.h"
#include "StaticSupport.h"
#include "StuntRoad.h"
#include "AerodynamicDiagnostics.h"
#include "AirProperties.h"
#include "GravityForceGenerator.h"
#include "SpringForceGenerator.h"
#include "JsonState.h"
#include <QJsonObject>
#include <QtLogging>
#include <utility>
#include "GSRigidBody.h"
#include "WorldSystem.h"
#include <jibbs/math/MassChannel.h>
#include "RigidBodyMeshManager.h"
#include "OpenGLRenderer.h"

#include "HeightData.h"

JSONRigidBody::JSONRigidBody(std::string sName, JSONRigidBody::Type typeFlags) :	
	_state(STATE::NORMAL), 
    _bShow(true),
    _bDrivingByMouse(false),
    _typeFlags(typeFlags),
    _cameraPositionProvider(ViewPosition::ViewPositionEnd-1)
{
    std::string::size_type pos = sName.find(':');
    if (pos != std::string::npos)
    {
        _sName = sName.substr(0, pos);
        _sID = sName.substr(pos + 1);
    }
    else
    {
        _sName = sName;
        _sID = sName;
    }
}

JSONRigidBody::~JSONRigidBody() = default;

void JSONRigidBody::initialiseGeometry()
{
    if (!getMeshModel())
        setMeshModel(nullptr);
}

void JSONRigidBody::setMeshModel(MeshModel * model)
{
	_massChannel.setMass(getMass());
	_pMeshModel = model;

	if (_pMeshModel != nullptr)
		RigidBodyMeshManager::get().addModel(getName(), _pMeshModel, _massChannel);
	
	_mesh_pivot_vector.clear();

	if (_pMeshModel != nullptr)
	{
		MeshModel& meshModel = *_pMeshModel;
		_mesh_pivot_vector.resize(meshModel.size());

		for (size_t i = 0; i < _mesh_pivot_vector.size(); ++i)
			_mesh_pivot_vector[i] = _pivots[meshModel[i]->getName()];

		setMassProperties(getMass(),_massChannel.CG().toDouble(),_massChannel.MOI().toDouble());
	}
	else
		setInertiaMatrix(Matrix3x3D(getMass(), 0, 0,
			0, getMass(), 0,
			0, 0, getMass()));
}

MeshModel* JSONRigidBody::getMeshModel()
{
	return _pMeshModel;
}

const MeshModel * JSONRigidBody::getMeshModel() const
{
	return _pMeshModel;
}

Matrix3x3F JSONRigidBody::physicalInertia() const
{
    return _massChannel.MOI();
}

void JSONRigidBody::setState(STATE state)
{
    if (state == STATE::PLAYBACK && !_flightRecorder.hasRecording())
        state = STATE::NORMAL;
    const bool playbackChanged = (state == STATE::PLAYBACK) != (_state == STATE::PLAYBACK);
	_state = state;
    if (playbackChanged)
    {
        _published={};
        _legacyComponents.Reset();
        _hasCompletedForceStep=false;
        playbackStateChanged();
    }
    _playbackPaused = false;
    _playbackScrubbing = false;
	
	if( _state == STATE::RECORDING )
    {
		_flightRecorder.reset();
        _unsavedReplay = true;
        _recordingSource.clear();
    }

    if (_state == STATE::PLAYBACK)
        seekPlayback(0.0);
    else
        _recordedMouseJoystick = {};
}

JSONRigidBody::STATE JSONRigidBody::getState() const
{
	return _state;
}

void JSONRigidBody::setShowState(bool bShow)
{
	_bShow = bShow;
}
	
bool JSONRigidBody::getShowState() const
{
	return _bShow;
}

void JSONRigidBody::onPlayRecording(double dt)
{
    const double delta = _playbackPaused || _playbackScrubbing ? 0.0 : dt * _playbackSpeed;
    if (_flightRecorder.moveNext(delta))
        setEuler(_euler.x, _euler.y, _euler.z);
}

bool JSONRigidBody::seekPlayback(double seconds, bool videoSample)
{
    if (_state != STATE::PLAYBACK || !(videoSample ? _flightRecorder.seekForVideo(seconds) : _flightRecorder.seek(seconds)))
        return false;

    if (videoSample && _flightRecorder.videoOrientation())
        setOrientation(getGPSLocation().makeQOrientation() * *_flightRecorder.videoOrientation());
    else
        setEuler(_euler.x, _euler.y, _euler.z);
    return true;
}

void JSONRigidBody::onInitialise(WorldSystem* pWorldSystem)
{
    _atmosphere = &pWorldSystem->atmosphere();
	_windTunnel.onInitialise(pWorldSystem);

	GPSLocation loc = getGPSLocation();
	float fHeight = loc._height;
	loc._height = 0.0f;

	HeightData hd;
	pWorldSystem->getHeightFromPosition(loc, hd);

	loc._height = fHeight - hd.Height();
	setPosition(loc);

	for (auto& it : _setList)
		it.second->onInitialise(pWorldSystem);

	for (auto& it : _endList)
		it->onInitialise(pWorldSystem);

	_flightRecorder.hookEuler(_euler);
	setRecorderHook(_flightRecorder);
    _flightRecorder.hookMouseJoystick(_recordedMouseJoystick);
    hookAdditionalReplayChannels(_flightRecorder);
    constexpr unsigned windVersion = 8;
    _flightRecorder.addOptionalDataRef(_recordedWindWorld.x, false, windVersion);
    _flightRecorder.addOptionalDataRef(_recordedWindWorld.y, false, windVersion);
    _flightRecorder.addOptionalDataRef(_recordedWindWorld.z, false, windVersion);
    _flightRecorder.addOptionalDataRef(_recordedAtmosphereSeconds, false, windVersion);
    _flightRecorder.addOptionalDataRef(_recordedWindAvailable, true, windVersion);
}

void JSONRigidBody::sampleMouseJoystick(double x, double y, bool enabled, bool buttonPressed)
{
    _recordedMouseJoystick = {x, y, 0.0f, 0.0f, enabled, buttonPressed, 1};
}

void JSONRigidBody::readRollPitchCommands(float& roll, float& pitch)
{
    roll = airGetAileron();
    pitch = airGetPitch();
}

void JSONRigidBody::setRecorderHook(FlightRecorder& a)
{
	GSRigidBody::setRecorderHook(a);

	for( auto& it : _setList )
		it.second->setRecorderHook(a);
}

void JSONRigidBody::clear()
{
	_setList.clear();
	buildMapList();
}

void JSONRigidBody::reset()
{
    _hasCompletedForceStep=false;
    _published={};
    _legacyComponents.Reset();

	for( auto& it : _endList )
		it->reset();

	for( auto& it : _setList )
		it.second->reset();
}

void JSONRigidBody::addForceGenerator(std::string sName, GSForceGenerator* pGenerator, int timeresolution)
{
	_force_generator_map[sName] = pGenerator;
    if (dynamic_cast<GravityForceGenerator*>(pGenerator)) _gravitySource=pGenerator;

	if( timeresolution )
		_setList.insert( std::pair<int,GSForceGenerator*>(timeresolution,pGenerator) );
	else
		_endList.push_back(pGenerator);

	buildMapList();
}

ForceGroup JSONRigidBody::aerodynamicGroup(const GSForceGenerator&) const
{
    return ForceGroup::Other;
}

void JSONRigidBody::applyObservedForce(GSForceGenerator& generator, double dt, AerodynamicCapture* capture)
{
    if (&generator==_gravitySource)
        _sampleGravity=-gravity().y*position().Unit();
    auto* audit=StepImpulseAudit::current;
    auto* support=audit ? dynamic_cast<SpringForceGenerator*>(&generator) : nullptr;
    const bool spring=support!=nullptr;
    if(ImpactExperiment::noEngine){
        auto group=aerodynamicGroup(generator);
        if(group==ForceGroup::LeftEngine || group==ForceGroup::RightEngine)return;
    }
    if(ImpactExperiment::wheelsOnly && support && !support->spring().usesAircraftWheelContact()
        && !support->spring().hasWheels())return;
    const bool observe=_observeSources || ForceMeasurement::trace;
    const auto priorForce=observe ? AerodynamicCapture::worldWrench(*this).force : Vector3D{};
    const bool track=audit && StructuralContact::laboratory();
    const auto incoming=track ? AerodynamicCapture::worldWrench(*this).moment : Vector3D{};
    auto tally=[&] {
        if (observe && &generator!=_gravitySource) {
            auto& sources=_integration.active;
            const auto delta=AerodynamicCapture::worldWrench(*this).force-priorForce;
            const auto kind=aerodynamicGroup(generator);
            if (auto* strut=dynamic_cast<SpringForceGenerator*>(&generator)) {
                // AeroWheelSpringForceGenerator adds gear drag even in flight.
                auto& model=strut->spring();
                if (model.usesAircraftWheelContact()) {
                    const bool loaded=model.aircraftContact().normal>0;
                    const auto reaction=loaded ? toNonLocalFrame(model.getBodyForce()) : Vector3D{};
                    sources.support+=reaction;
                    sources.aero+=delta-reaction;
                    sources.contact|=loaded;
                } else {
                    sources.support+=delta;
                    sources.contact|=delta*delta>0;
                }
            } else if (kind==ForceGroup::LeftEngine || kind==ForceGroup::RightEngine)
                sources.propulsion+=delta;
            else if (kind!=ForceGroup::Other && kind!=ForceGroup::Gravity)
                sources.aero+=delta;
        }
        if (!track) return;
        const auto group=aerodynamicGroup(generator);
        int index=group==ForceGroup::LeftEngine || group==ForceGroup::RightEngine ? 1 : 0;
        if (support) index=support->spring().usesAircraftWheelContact() || support->spring().hasWheels() ? 2 : 3;
        else if (group==ForceGroup::Other || group==ForceGroup::Gravity) return;
        audit->torqueWorld[index]+=AerodynamicCapture::worldWrench(*this).moment-incoming;
    };
    const auto initial=spring ? AerodynamicCapture::worldWrench(*this).force : Vector3D{};
    if (!capture)
    {
        generator.onApplyForce(this, dt);
        tally();
        if (spring) audit->springWorld+=AerodynamicCapture::worldWrench(*this).force-initial;
        return;
    }

    const auto before = AerodynamicCapture::worldWrench(*this);
    auto group=aerodynamicGroup(generator);
    if (capture->collectFlow && group==ForceGroup::Other)
    {
        if (dynamic_cast<const GravityForceGenerator*>(&generator)) group=ForceGroup::Gravity;
        if (dynamic_cast<const SpringForceGenerator*>(&generator)) group=ForceGroup::Ground;
    }
    capture->select(group, calibrationEngineIndex(generator));
    // Shared leaf generators can observe only the owning body's serial force pass.
    struct RestoreObserver
    {
        const GSRigidBody*& body;
        AerodynamicCapture*& capture;
        const GSRigidBody* previousBody = body;
        AerodynamicCapture* previousCapture = capture;
        ~RestoreObserver() { body = previousBody; capture = previousCapture; }
    } restore{_aerodynamicCaptureBody, _aerodynamicCapture};
    _aerodynamicCaptureBody = this;
    _aerodynamicCapture = capture;
    generator.onApplyForce(this, dt);
    if (spring) audit->springWorld+=AerodynamicCapture::worldWrench(*this).force-initial;
    const auto wrench=AerodynamicCapture::worldWrench(*this)-before;
    tally();
    capture->finishGenerator(wrench,generator.getContactPoint());
    if (capture->collectFlow && capture->flow.loads.size()<512)
        capture->flow.loads.push_back({static_cast<int>(capture->group()),generator.getContactPoint(),
                                       toLocalFrame(wrench.force),toLocalFrame(wrench.moment)});
}

void JSONRigidBody::onUpdateFinal(double dt, AerodynamicCapture* capture)
{
    if(auto* p=SuspensionStudy::probe){
        ++p->leaves;p->last=dt;p->age=std::max(p->age,p->time-p->outer);p->time+=dt;
    }
	for(auto& it : _endList )
        applyObservedForce(*it, dt, capture);

    if (auto* lab=StaticSupport::active; lab && lab->count) {
        setBodyFrame();
        const auto w=angularVelocity();
        const auto inv=inverseInertia();
        const auto dv=getForce()*(dt/getMass());
        const auto dw=(inv*(ImpactLab::limited(getTorque())-(w^(inertiaMatrix()*w))))*dt;
        for(int i=0;i<lab->count;++i) {
            auto& p=lab->points[i];
            p.free+=dv+(dw^p.arm);
        }
        lab->solve(getMass(),inv,dt);
        for(int i=0;i<lab->count;++i) {
            auto& p=lab->points[i];
            const auto f=p.impulse()/dt;
            applyForce(p.arm,f);
            p.spring->setWheelSpeed(-p.radius*p.spin);
            if(auto* c=p.contact){
                c->omega=p.spin;c->longitudinal=p.x/dt;c->lateral=p.y/dt;
                c->brakeTorque=std::abs(p.b)/dt;
                c->slip=-p.ux/std::max(2.,std::abs(c->speed));
            }
            if(auto* a=StepImpulseAudit::current) {
                a->springWorld+=toNonLocalFrame(f);
                a->torqueWorld[2]+=toNonLocalFrame(p.arm^f);
            }
        }
        lab->count=0;
    }
    if (auto* lab=WheelDynamics::active; lab && lab->count) {
        setBodyFrame();
        const auto w=angularVelocity();
        const auto inv=inverseInertia();
        const auto dv=getForce()*(dt/getMass());
        const auto dw=(inv*(ImpactLab::limited(getTorque())-(w^(inertiaMatrix()*w))))*dt;
        for(int i=0;i<lab->count;++i) {
            auto& p=lab->points[i];
            p.velocity+=dv+(dw^p.arm);
        }
        if(auto* policy=BrakeStudy::active)policy->solve(*lab,getMass(),inv,dt);
        else lab->solve(getMass(),inv,dt);
        for(int i=0;i<lab->count;++i) {
            auto& p=lab->points[i];
            const auto f=(p.t*p.x+p.s*p.y)/dt;
            applyForce(p.arm,f);
            p.spring->setWheelSpeed(-p.radius*p.omega);
            if (auto* a=StepImpulseAudit::current) {
                a->springWorld+=toNonLocalFrame(f);
                a->torqueWorld[2]+=toNonLocalFrame(p.arm^f);
            }
            if(lab->observe) lab->observe(p,dt);
        }
        lab->count=0;
    }
    auto* impacts=ImpactLab::active;
    if(auto* batch=JointLab::active;batch && batch->count){
        bool predicted=false,nearTravel=false;
        const int method=ImpactExperiment::bottom;
        if(method>=0 && !batch->road){
            for(int i=0;i<batch->count;++i){
                auto& p=batch->rows[i];
                nearTravel|=TravelLab::nearStop(p,dt);
                predicted|=p.spring && p.depth-dt*std::min(0.,p.v*p.n)>=p.limit();
            }
            if(method==0 && predicted && !ImpactExperiment::firstBottom && !batch->strike){
                // Freeze the original control without toggling its integration frame.
                auto free=*batch;
                const auto loads=AerodynamicCapture::worldWrench(*this);
                auto force=toLocalFrame(loads.force),moment=toLocalFrame(loads.moment);
                for(int i=0;i<free.count;++i){
                    const auto& p=free.rows[i];
                    force-=p.previous;moment-=p.r^p.previous;
                }
                const auto w=angularVelocity();
                const auto inv=inverseInertia();
                const auto dw=inv*(moment-(w^(inertiaMatrix()*w)))*dt;
                for(int i=0;i<free.count;++i)
                    free.rows[i].v+=force*(dt/getMass())+(dw^free.rows[i].r);
                TravelLab::compare(free,getMass(),inv,dt,w+dw,1);
                ImpactExperiment::firstBottom=true;
            }
        }
        if(batch->road || batch->strike || (method>0 && nearTravel)){
            setBodyFrame();
            const double mass=getMass();
            const auto inv=inverseInertia();
            const auto w=angularVelocity();
            // Remove trial aircraft wheel forces before predicting the
            // shared free state. A non-strike leaf retains the old tyre law.
            for(int i=0;i<batch->count;++i){
                auto& p=batch->rows[i];
                applyForce(p.r,-p.previous);
            }
            auto dv=getForce()*(dt/mass);
            auto moment=ImpactExperiment::unrestricted()?getTorque():ImpactLab::limited(getTorque());
            auto dw=inv*(moment-(w^(inertiaMatrix()*w)))*dt;
            if(ImpactExperiment::coupled()){
                batch->paired=true;
                batch->reverse=ImpactExperiment::reverse;
            }
            for(int i=0;i<batch->count;++i){
                auto& p=batch->rows[i];
                p.v+=dv+(dw^p.r);
            }
            if(method==0 && batch->strike && !ImpactExperiment::firstHull){
                TravelLab::compare(*batch,mass,inv,dt,w+dw,2);
                ImpactExperiment::firstHull=true;
            }
            if(method>0)TravelLab::prepare(*batch,method,dt);
            if(method<0 && ImpactExperiment::coupled() && batch->strike){
                // Clone the complete free manifold before committing any impulses.
                for(int variant=0;variant<4;++variant){
                    auto trial=*batch;
                    trial.reverse=variant==3;
                    for(int i=0;i<trial.count;++i){
                        auto& p=trial.rows[i];
                        if(!p.spring){
                            if(variant==0)p.target=0;
                            if(variant==1){p.k=4*p.stopStiffness;p.c=std::sqrt(p.k*mass);}
                        }
                    }
                    trial.solve(mass,inv,dt,w+dw);
                    for(int i=0;i<trial.count;++i){
                        const auto& p=trial.rows[i];
                        auto j=p.impulse();
                        std::fprintf(stderr,"ROW,%llu,%d,%d,%d",PhysicsMath::counts.steps,variant,i,int(p.spring!=nullptr));
                        const auto& I=inertiaMatrix();
                        const auto q=getOrientation();
                        for(double value:{dt,p.depth,p.target,p.r.x,p.r.y,p.r.z,p.n.x,p.n.y,p.n.z,
                            p.v.x,p.v.y,p.v.z,p.v*p.n,(p.v+trial.delta(p))*p.n,p.initial,p.spin,p.j,j.x,j.y,j.z,
                            trial.angular.x,trial.angular.y,trial.angular.z,double(trial.iterations),
                            trial.error,trial.work,trial.heat,trial.sliding,position().x,position().y,position().z,
                            q.n,q.v.x,q.v.y,q.v.z,w.x,w.y,w.z,I.e11,I.e12,I.e13,I.e22,I.e23,I.e33,
                            getForce().x,getForce().y,getForce().z,moment.x,moment.y,moment.z,
                            p.mu,p.k,p.c,p.radius,p.inertia,p.brake,p.stopStiffness})
                            std::fprintf(stderr,",%.17g",value);
                        std::fputc('\n',stderr);
                    }
                }
            }
            batch->block=ImpactExperiment::block;
            batch->shuffled=ImpactExperiment::shuffle;
            batch->solve(mass,inv,dt,w+dw);
            if(ImpactExperiment::forkMethod || batch->block || ImpactExperiment::bounded){
                bool outside=false;
                const bool fork=ImpactExperiment::forkMethod && ImpactExperiment::parentTime<46.15;
                for(int i=0;i<batch->count;++i){
                    const auto& p=batch->rows[i];
                    const double end=p.depth-dt*((p.v+batch->delta(p))*p.n);
                    if(ImpactExperiment::bounded && p.outside(end,.05))outside=true;
                    if(fork){
                        std::fprintf(stderr,"MANIFOLD,%llu,%d",PhysicsMath::counts.steps,i);
                        for(auto v:{p.r,p.n,p.t,p.side,p.v,p.deck,p.previous,dv,dw,batch->dv,batch->dw,batch->angular})
                            std::fprintf(stderr,",%.17g,%.17g,%.17g",v.x,v.y,v.z);
                        for(double x:{p.depth,end,p.j,p.x,p.y,p.b,p.mu,p.radius,p.initial,p.spin,p.brake,p.inertia,p.k,p.c,p.backing,
                                     double(batch->iterations),batch->error,batch->work})
                            std::fprintf(stderr,",%.17g",x);
                        std::fputc('\n',stderr);
                    }
                }
                if(fork || (!ImpactExperiment::reported && (outside || batch->iterations==128))){
                    std::fprintf(stderr,"SWEEP,%llu,%d,%d",PhysicsMath::counts.steps,int(outside),batch->iterations);
                    for(int i=0;i<batch->iterations;++i)std::fprintf(stderr,",%.17g",batch->history[i]);
                    std::fputc('\n',stderr);
                    ImpactExperiment::reported=true;
                }
                // C1 is a strict domain check. C3 can be run separately
                // without it to retain full out-of-domain sensitivity traces.
                if(outside){
                    TravelLab::trace(*batch,dt,mass,inv,method,0);
                    std::fprintf(stderr,"OUTSIDE,%.17g,%llu,%.17g\n",ImpactExperiment::parentTime,PhysicsMath::counts.steps,dt);
                    std::fflush(stderr);
                    throw std::domain_error("K3A beyond provisional deformation domain");
                }
            }
            if(method>=0)TravelLab::trace(*batch,dt,mass,inv,method,0);
            auto& road=Proving::lab;
            for(int i=0;i<batch->count;++i){
                auto& p=batch->rows[i];
                const auto f=p.impulse()/dt;
                if(ImpactExperiment::unrestricted()){
                    if(!ForceMeasurement::finiteVector(f))throw std::domain_error("invalid impulse");
                }else if(!(f.Magnitude()<=8e8))throw std::runtime_error("joint force guard");
                applyForce(p.r,f);
                setTorque(getTorque()+p.reaction()/dt);
                if(p.force){
                    if(p.stop)*p.force+=f;
                    else *p.force=f;
                }
                if(p.stop)*p.stop=p.j/dt;
                if(p.spring){
                    if(batch->road){
                        auto& tyre=road.wheel[p.corner];
                        tyre.rim=p.spin*p.radius;tyre.load=p.j/dt;
                        p.spring->setWheelSpeed(-tyre.rim);
                    }else p.spring->jointReadback(p.spin,p.j/dt,p.x/dt,p.y/dt,std::abs(p.b)/dt);
                }else if(batch->road)road.structure+=p.j;
                if(auto* a=StepImpulseAudit::current){
                    a->springWorld+=toNonLocalFrame(f-p.previous);
                    a->torqueWorld[p.spring?2:3]+=toNonLocalFrame((p.r^(f-p.previous))+p.reaction()/dt);
                }
            }
            if(batch->road){
                road.tyre-=batch->sliding;road.damping-=batch->loss;
                road.residual=std::max(road.residual,batch->error);
                road.iterations=std::max(road.iterations,batch->iterations);
                road.exhausted+=batch->iterations==128;road.work+=batch->work;
            }else if(impacts){
                // Publish to 4F-A audit and split limiter only. Never apply twice.
                impacts->angular=batch->angular;impacts->count=batch->count;
                impacts->iterations=batch->iterations;impacts->work=batch->work;impacts->residual=batch->error;
            }
        }
        const bool hardRoad=batch->hardRoad;
        const bool road=batch->road;
        const double inertia=batch->roadInertia;
        *batch={};batch->hardRoad=hardRoad;batch->road=road;batch->roadInertia=inertia;
    }else if (impacts && impacts->count) {
        setBodyFrame();
        const auto w=angularVelocity();
        const auto inv=inverseInertia();
        const auto dv=getForce()*(dt/getMass());
        const auto dw=(inv*(ImpactLab::limited(getTorque())-(w^(inertiaMatrix()*w))))*dt;
        for (int i=0;i<impacts->count;++i) {
            auto& c=impacts->points[i];
            c.free+=dv+(dw^c.r);
        }
        impacts->solve(getMass(),inv);
        for (int i=0;i<impacts->count;++i) {
            auto& c=impacts->points[i];
            const auto force=c.impulse()/dt;
            if (!(force.Magnitude()<=8e8)) throw std::runtime_error("impact force guard");
            applyForce(c.r,force);
            *c.force+=force;
            *c.stop=c.lambda/dt;
            if (auto* a=StepImpulseAudit::current) {
                a->springWorld+=toNonLocalFrame(force);
                a->torqueWorld[3]+=toNonLocalFrame(c.r^force);
            }
        }
    }
    if (capture)
    {
        readAerodynamicState(*capture, dt);
        // Resolve using the orientation used to evaluate the loads. Integration
        // updates orientation and may limit the accumulated torque.
        capture->resolveComponents(*this);
        if (capture->collectFlow)
        {
            auto& frame=capture->flow;
            frame.worldCG=position();
            frame.bodyToWorld=getOrientation();
            frame.cg=cg();
            frame.velocity=velocityBody();
            frame.rates=angularVelocity();
            frame.density=AirProperties::Density(Height());
            if (_atmosphere)
            {
                frame.seconds=_atmosphere->seconds();
                frame.atmosphere=_atmosphere->field();
            }
        }
    }
    const auto wrench=AerodynamicCapture::worldWrench(*this);
    _integration.leaf({wrench.force,wrench.moment},getOrientation(),_sampleGravity,getMass(),dt);
    const auto omega=angularVelocity();
    auto* audit=StepImpulseAudit::current;
    if (audit)
    {
        const auto world=wrench.force;
        audit->impulse+=world*dt;
        if (audit->branches<8) audit->branchY[audit->branches]=toLocalFrame(world).y;
        ++audit->branches;
        audit->peak=std::max(audit->peak,world.Magnitude());
    }
    if(Proving::lab.car==this)
    {
        Proving::observe(*this,dt,wrench.force);
        Proving::lab.lastStopJ=Proving::lab.stopJ;
        Proving::lab.stopJ=0;
    }
    update(dt);
    // RigidBody::update left these components in the pre-rotation body basis.
    _legacyComponents=getForce();
    _integration.sample.appliedMoment=getTorque();
    if (audit)
    {
        StepImpulseAudit::Branch b;
        b.dt=dt;
        b.force=wrench.force;
        b.torque=wrench.moment;
        b.spring=audit->springWorld;
        b.applied=getTorque();
        b.angularChange=inertiaMatrix()*(angularVelocity()-omega);
        b.gyro=omega^(inertiaMatrix()*omega);
        b.error=b.angularChange-(b.applied-b.gyro)*dt;
        audit->emitBranch(b,omega,_integration.sample.branchQ);
    }
    if (impacts && impacts->count) *impacts={};
    if (capture)
        capture->finishStep(*this);
	_hydraulics.update(dt);
}

void JSONRigidBody::onUpdateHelper(const std::map<int, std::vector<GSForceGenerator*>>::iterator &it, double dt, AerodynamicCapture* capture )
{
	if( it == _cookedMapList.end() )
	{
		onUpdateFinal(dt, capture);
		return;
	}

	std::map<int, std::vector<GSForceGenerator*>>::iterator currentit = it;
    int divides = std::max(1.0f,ceilf(it->first * dt));
    if(auto* p=SuspensionStudy::probe){
        ++p->groups;
        if(p->mode) divides=1;
        if(p->mode==2 && std::next(it)==_cookedMapList.end())divides=2;
        p->rate=it->first;
    }
    if(ImpactExperiment::leafRate)
        divides=std::next(it)==_cookedMapList.end()?ImpactExperiment::leafRate/60:1;
	dt /= divides;

	for( int i=0; i < divides; i++ )
	{
		push();
        auto* audit=StepImpulseAudit::current;
        const auto parents=audit ? audit->torqueWorld : std::array<Vector3D,4>{};
        const int prefix=audit ? audit->nestedIndex : 0;
        if (audit) audit->nestedIndex=prefix*divides+i;
        const auto parentSources=_integration.active;
        const auto parentSpring=audit ? audit->springWorld : Vector3D{};

        // The solver publishes its last branch, not a sum over every substep.
        auto* finalBranch = i == divides - 1 ? capture : nullptr;
        for( auto& it2 : it->second )
            applyObservedForce(*it2, dt, finalBranch);
	
        ++(currentit = it);

        if( currentit == _cookedMapList.end() )
		{
			onUpdateFinal(dt, finalBranch);
		}
		else
            onUpdateHelper(currentit, dt, finalBranch);

		pop();
        _integration.active=parentSources;
        if (audit) {
            audit->springWorld=parentSpring;
            audit->torqueWorld=parents;
            audit->nestedIndex=prefix;
        }
	}
}

void JSONRigidBody::onUpdate(double dt)
{
    if(!hasInertia() && PhysicsMath::active()!=PhysicsMath::Backend::Legacy)return;
	// Iterate all force constraints to see which are touching the ground

	// Calculate full Torque magnitude require to bring rotation to halt.
	// Obtain rotation Mass = Torque.Magnitude() * dt / ( r ^ (w ^ r ) ).Magnitude() 

	// Go through all contacts for this body and adding to Mass Distributor
	// if contact made

	// For each contact compare Rotational Mass with distribute Mass 
	// _restingMass = MAX( Mr, Md )
	// Set float ConstraintForceGenerator::_restingMass
	
    if (auto* audit=StepImpulseAudit::current) {
        double interval=dt;
        for (const auto& group:_cookedMapList) {
            int n=std::max(1.f,ceilf(group.first*interval));
            if(SuspensionStudy::probe && SuspensionStudy::probe->mode){
                // The audit predicts leaves independently of the observed count.
                n=SuspensionStudy::probe->mode==2 && &group==&*_cookedMapList.rbegin()?2:1;
            }
            if(ImpactExperiment::leafRate)
                n=&group==&*_cookedMapList.rbegin()?ImpactExperiment::leafRate/60:1;
            audit->expected*=n;
            interval/=n;
        }
    }
    _integration.begin(_published,velocity(),getOrientation(),getMass(),dt);
    _sampleGravity.Reset();
    setTorque(Vector3D());
    setForce(Vector3D());
    auto* capture = takeAerodynamicCapture();
    const bool publishNormal=capture!=nullptr;
    const bool flowRequested=std::exchange(_flowRequested,false);
    if (flowRequested && !capture)
    {
        if (!_flowCapture) _flowCapture=std::make_unique<AerodynamicCapture>();
        capture=_flowCapture.get();
    }
    std::chrono::steady_clock::time_point started;
    if (capture)
    {
        capture->begin();
        capture->collectFlow=flowRequested;
        if (flowRequested)
        {
            capture->flowControls=flowControlIdentifiers();
            capture->flow.panels.clear();
            capture->flow.loads.clear();
            started=std::chrono::steady_clock::now();
        }
    }
	onUpdateHelper( _cookedMapList.begin(), dt, capture );
    if (flowRequested && capture)
    {
        auto& frame=capture->flow;
        frame.totalForce=capture->snapshot.beforeIntegration.force;
        frame.totalMoment=capture->snapshot.beforeIntegration.moment;
        for (auto group : {ForceGroup::LeftWing,ForceGroup::RightWing,ForceGroup::LeftTail,ForceGroup::RightTail,
                           ForceGroup::Fin,ForceGroup::GearDrag,ForceGroup::Parasite})
        {
            const auto& load=capture->snapshot.components[static_cast<std::size_t>(group)].wrench;
            frame.aerodynamicForce+=load.force;
            frame.aerodynamicMoment+=load.moment;
        }
        auto forceResidual=frame.totalForce;
        auto momentResidual=frame.totalMoment;
        for (const auto& load : frame.loads)
            if (!load.resolvedNozzle)
            {
                forceResidual-=load.force;
                momentResidual-=load.moment;
            }
        frame.forceResidual=forceResidual;
        frame.momentResidual=momentResidual;
        frame.rejected=capture->snapshot.integrationAdjustment.moment.Magnitude()>1;
        frame.sampleMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
        _flowFrame=std::make_shared<const AeroFlow::Frame>(std::move(frame));
        capture->flow={};
        capture->collectFlow=false;
    }
    _published=_integration.finish(velocity(),getOrientation(),getMass());
    setWorldFrame();
    setForce(_published.branch.force);
    setTorque(QVRotate(_published.branchQ,_published.appliedMoment));
    _hasCompletedForceStep=true;
	if( _state == STATE::RECORDING )
	{
		_euler = getEuler();
        if (_recordedMouseJoystick.available)
            readRollPitchCommands(_recordedMouseJoystick.rollCommand, _recordedMouseJoystick.pitchCommand);
        captureAmbientWind();
		_flightRecorder.record( dt );
        _recordedMouseJoystick = {};
	}
    if (publishNormal)
        publishAerodynamicCapture();
}

void JSONRigidBody::onAfterUpdate(double dt)
{
	onForceGeneratorAction( &GSForceGenerator::onAfterUpdate, dt );
}

void JSONRigidBody::recordCalibrationPose(double dt)
{
    _euler = getEuler();
    captureAmbientWind();
    _flightRecorder.record(dt);
}

void JSONRigidBody::onBeforeUpdate(double dt)
{
	_lastGPSPosition = getGPSLocation();
	onForceGeneratorAction( &GSForceGenerator::onBeforeUpdate, dt );
}

void JSONRigidBody::onForceGeneratorAction( void (GSForceGenerator::*pActor)(Particle*,double), double dt )
{
	for( auto& it : _setList )
		(it.second->*pActor)( this, dt );
}

void JSONRigidBody::onForceGeneratorCheckActive()
{
	bool bBuildRequired = false;

	for( auto& it : _setList )
	{
		bool bIsActive = it.second->onCheckActive(this);

		if( it.second->isActive(this) != bIsActive )
		{
			bBuildRequired = true;
			it.second->setIsActive(bIsActive);
		}
	}

	if( bBuildRequired )
		buildMapList();
}

JSONRigidBody::Type JSONRigidBody::typeFlags() const
{
	return _typeFlags;
}

void JSONRigidBody::buildMapList()
{
	_cookedMapList.clear();

	for( auto& it : _setList )
	{
		if( it.second->isActive(this) )
			_cookedMapList[it.first].push_back(it.second);
	}
    for (auto& group : _cookedMapList)
        orderForceGroup(group.second);
}

void JSONRigidBody::push()
{
	// Push Force, Torque;
	setWorldFrame();
	_stkForceTorque.push( std::make_pair(getForce(), getTorque() ) );
}

void JSONRigidBody::pop()
{
	// Pop Force, Torque;
    std::pair<Vector3D,Vector3D>& forceTorquePair = _stkForceTorque.top();
	setWorldFrame();
	setForce( forceTorquePair.first );
	setTorque( forceTorquePair.second );
	_stkForceTorque.pop();
}

std::optional<BoundingBox> JSONRigidBody::renderBounds() const
{
    if (const auto* mesh = getMeshModel())
        return mesh->getBoundingBox();
    return std::nullopt;
}

void JSONRigidBody::Render(Renderer *r, bool bReflection, unsigned int shadowMapCount)
{
    const auto bounds = renderBounds();
    const auto& poses=SimulationTiming::presentation;
    auto location=getGPSLocation();
    if(SimulationTiming::draws(this))location=PhysicsMath::sdk(poses.vehicle.sample(SimulationTiming::live.alpha).x);
#ifdef WIN32
	if (!bounds)
	{
        QOpenGLShaderProgram& progID = r->progId();
        r->releaseProgram();
        OpenGLPipeline& mat = OpenGLPipeline::Get(r->camID);
		mat.Push();
        mat.GetModel().TranslateLocation(location);
		if (bReflection)
			mat.GetModel().Scale(1, -1, 1);
        applyModelMatrix(mat.GetModel());
        mat.bindLegacyMatrices();
        renderMesh(r, shadowMapCount);//Imediate mode
		mat.Pop();
        r->useProgram(progID);
        return;
	}
#endif
    if (!bounds)
        return;

    OpenGLPipeline& mat = OpenGLPipeline::Get(r->camID);
	mat.Push();
    mat.GetModel().TranslateLocation(location);
	if(bReflection)
		mat.GetModel().Scale(1, -1, 1);
	applyModelMatrix(mat.GetModel());
    mat.bindMatrices(r->progId());

	if (bounds->InFrustum(mat.GetFrustum()))
	{
        for (unsigned int shadowID = r->camID + 1; shadowID <= r->camID + shadowMapCount; ++shadowID)
		{
			OpenGLPipeline::Get(shadowID).Push();
            OpenGLPipeline::Get(shadowID).GetModel().TranslateLocation(location);
			applyModelMatrix(OpenGLPipeline::Get(shadowID).GetModel());
            OpenGLPipeline::Get(shadowID).ApplyLightBPMV(r->progId());
		}
		
		if (global_fg_debug)
            glEnable(GL_BLEND);

        renderMesh(r, shadowMapCount);
		
		if (global_fg_debug)
            glDisable(GL_BLEND);

        for (unsigned int shadowID = r->camID + 1; shadowID <= r->camID + shadowMapCount; ++shadowID)
		{
			OpenGLPipeline::Get(shadowID).Pop();
            OpenGLPipeline::Get(shadowID).ApplyLightBPMV(r->progId());
		}
	}
	
	mat.Pop();
}

void JSONRigidBody::renderForceGenerators(Renderer* r)
{
    const auto bounds = renderBounds();
    if (!bounds)
        return;

    OpenGLPipeline& mat = OpenGLPipeline::Get(r->camID);
	mat.Push();
    mat.GetModel().TranslateLocation(getGPSLocation());
	applyModelMatrix(mat.GetModel());
    mat.bindMatrices(r->progId());

	if (bounds->InFrustum(mat.GetFrustum()))
	{
		if (global_force_lines_debug == __global_force_lines_debug::force_lines_aero_force_and_wind_tunnel
			|| global_force_lines_debug == __global_force_lines_debug::force_lines_aero_wind_tunnel)
            drawWindTunnel(r);

		if (global_force_lines_debug == __global_force_lines_debug::force_lines_aero_force ||
			global_force_lines_debug == __global_force_lines_debug::force_lines_aero_force_and_wind_tunnel)
		{
            glDisable(GL_DEPTH_TEST);

            for (const std::pair<int,GSForceGenerator*>& it : _setList)
                it.second->drawForceGenerator(this, r);

			glEnable(GL_DEPTH_TEST);
		}
	}

	mat.Pop();
}

void JSONRigidBody::renderMesh(Renderer* r, unsigned int shadowMapCount)
{
    MeshModel* pModel = getMeshModel();
    if(pModel == 0)
		return;

    OpenGLPipeline& mat = OpenGLPipeline::Get(r->camID);

	for( size_t i = 0; i < _mesh_pivot_vector.size(); ++i )
	{
        GSForceGenerator::PivotObject* pPO = _mesh_pivot_vector[i];
		
		if( pPO )
		{
			mat.Push();
            pPO->applyTransform(r->camID);

            for (unsigned int shadowID = r->camID + 1; shadowID <= r->camID + shadowMapCount; ++shadowID)
			{
                OpenGLPipeline::Get(shadowID).Push();
				pPO->applyTransform(shadowID);
                OpenGLPipeline::Get(shadowID).ApplyLightBPMV(r->progId());
			}

            mat.bindMatrices(r->progId());
		}

        pModel->RenderIndex(r, i);

		if (pPO)
		{
            for (unsigned int shadowID = r->camID + 1; shadowID <= r->camID + shadowMapCount; ++shadowID)
			{
				OpenGLPipeline::Get(shadowID).Pop();
                OpenGLPipeline::Get(shadowID).ApplyLightBPMV(r->progId());
			}

			mat.Pop();
            mat.bindMatrices(r->progId());
		}
	}
}

void JSONRigidBody::applyModelMatrix(OpenGLMatrixStack& mv)
{
	mv.Translate(cg());
    if(SimulationTiming::draws(this)){
        const auto p=SimulationTiming::presentation.vehicle.sample(SimulationTiming::live.alpha);
        const GPSLocation gps=PhysicsMath::sdk(p.x);
        mv.Rotate(-MathSupport<double>::MakeEuler(~gps.makeQOrientation()*PhysicsMath::sdk(p.q)));
    }else mv.Rotate(getEuler());
	mv.Translate(-cg());
}

bool JSONRigidBody::loadRecorder(std::string sfilename)
{
	if (!_flightRecorder.load(sfilename))
        return false;
    markRecorderSaved(std::move(sfilename));
    return true;
}

bool JSONRigidBody::onSyncKeyPress()
{
    return false;
}

bool JSONRigidBody::onMouseMove( int x, int y)
{
	return false;
}

bool JSONRigidBody::onMouseWheel(int wheelDelta)
{
    return false;
}

bool JSONRigidBody::nextView()
{
    return _cameraPositionProvider.nextView();
}

bool JSONRigidBody::prevView()
{
    return _cameraPositionProvider.prevView();
}

int JSONRigidBody::curViewIdx() const
{
    return _cameraPositionProvider.curViewIdx();
}

void JSONRigidBody::updateCameraView()
{
    CameraView* view = getCameraProvider()->getCameraView();
    view->setFixedTrackingMode(false);
    view->setSmoothMode(false);

    switch((ViewPosition)getCameraProvider()->curViewIdx())
    {
    case CockpitForwards:
        view->setPosition(toNonLocalTranslateFrame(Vector3D(0, 0, 0)));
        view->setOrientation(getEuler().toFloat());
        view->setDescription("Cockpit");
        break;
    case PassengerLeftMiddle:
        view->setPosition(toNonLocalTranslateFrame(Vector3D(1.7, 4.0, 3.35)));
        view->setOrientation(getEuler().toFloat());
        view->setDescription("LeftSeat");
        break;
    case RightGearWheel:
        view->setPosition(toNonLocalTranslateFrame(Vector3D(0, 0, 10)));
        view->setOrientation(getEuler().toFloat());
        view->setDescription("RightGear");
        break;
    default:
        return;
    }

    view->setDescription( getID() + ":" +  getCameraProvider()->getCameraDescription());
}

CameraView *JSONRigidBody::getCameraView()
{
    return _cameraPositionProvider.getCameraView();
}

std::string JSONRigidBody::getCameraDescription() const
{
    return _cameraPositionProvider.getCameraDescription();
}

void JSONRigidBody::airResetPos()
{

}

void JSONRigidBody::airSpoilerToggle(bool bLeft)
{

}

void JSONRigidBody::airFlapIncr(int incr)
{

}

float JSONRigidBody::airGetAileron() const
{
	return 0.0f;
}

float JSONRigidBody::airGetPitch() const
{
	return 0.0f;
}

void JSONRigidBody::applyBrakes(bool bApply)
{

}

void JSONRigidBody::startRecording()
{
    setState( JSONRigidBody::STATE::RECORDING );
    _recordingAtmosphere = _atmosphere ? QJsonObject{
        {"settingsAtStart",Atmosphere::settingsJson(_atmosphere->field().settings())},
        {"startSimulationSeconds",_atmosphere->seconds()},
        {"sampledWind","CG total ECEF metres per second in BIN v8"},
        {"fullFieldReplay",false}} : QJsonObject{};
    captureAmbientWind();
    _flightRecorder.recordInitialSample();
}

std::optional<Vector3D> JSONRigidBody::instrumentWindWorld() const
{
    if (_state == STATE::PLAYBACK)
        return _recordedWindAvailable ? std::optional<Vector3D>(_recordedWindWorld) : std::nullopt;
    return _atmosphere ? std::optional<Vector3D>(_atmosphere->windVelocityWorld(position())) : std::nullopt;
}

void JSONRigidBody::captureAmbientWind()
{
    _recordedWindWorld = _atmosphere ? _atmosphere->windVelocityWorld(position()) : Vector3D{};
    _recordedAtmosphereSeconds = _atmosphere ? _atmosphere->seconds() : 0.;
    _recordedWindAvailable = _atmosphere != nullptr;
}

void JSONRigidBody::markRecorderSaved(std::string path)
{
    _unsavedReplay = false;
    _recordingSource = std::move(path);
}

bool JSONRigidBody::getHeightFromPosition(const GPSLocation &position, HeightData &heightData) const
{
    return false;
}

void JSONRigidBody::persistReadState(FILE* fPersistFile)
{
    fread( (void*)&position(), sizeof(position()), 1, fPersistFile );
	fread( (void*)&velocity(), sizeof(velocity()), 1, fPersistFile );

	fread((void*) &getOrientation(), sizeof(getOrientation()), 1, fPersistFile );
	fread( (void*)&angularVelocity(), sizeof(angularVelocity()), 1, fPersistFile );
}

void JSONRigidBody::persistWriteState(FILE* fPersistFile)
{
	fwrite( (void*)&position(), sizeof(position()), 1, fPersistFile );
	fwrite((void*) &velocity(), sizeof(velocity()), 1, fPersistFile );

	fwrite( (void*)&getOrientation(), sizeof(getOrientation()), 1, fPersistFile );
    fwrite((void*) &angularVelocity(), sizeof(angularVelocity()), 1, fPersistFile );
}

void JSONRigidBody::persistReadState(const QJsonObject& doc)
{
    const auto body = doc.value(QString::fromStdString(getID())).toObject();
    const int state = body.value(QStringLiteral("State")).toInt(-1);
    // Recording is a UI-owned session and cannot resume from a saved pose.
    if (state == static_cast<int>(STATE::RECORDING))
        setState(STATE::NORMAL);
    else if (state == static_cast<int>(STATE::NORMAL) || state == static_cast<int>(STATE::PLAYBACK))
        setState(static_cast<STATE>(state));
    if (const auto location = readJsonVector<double>(body.value(QStringLiteral("GPSLocation"))))
        setPosition(GPSLocation(location->x, location->y, location->z));
    if (const auto euler = readJsonVector<double>(body.value(QStringLiteral("Euler"))))
        setEuler(*euler);
    if (const auto velocity = readJsonVector<double>(body.value(QStringLiteral("Velocity"))))
        setVelocity(*velocity);
    if (const auto angularVelocity = readJsonVector<double>(body.value(QStringLiteral("AngularVelocity"))))
        setAngularVelocity(*angularVelocity);
}

void JSONRigidBody::persistWriteState(QJsonObject& doc)
{
    doc.insert(QString::fromStdString(getID()), QJsonObject{
        {QStringLiteral("State"), static_cast<int>(getState() == STATE::PLAYBACK ? STATE::PLAYBACK : STATE::NORMAL)},
        {QStringLiteral("GPSLocation"), QString::fromStdString(getGPSLocation().toString())},
        {QStringLiteral("Euler"), QString::fromStdString(getEuler().toString())},
        {QStringLiteral("Velocity"), QString::fromStdString(velocity().toString())},
        {QStringLiteral("AngularVelocity"), QString::fromStdString(angularVelocity().toString())}
    });
}

bool JSONRigidBody::typeMask(Type t)
{
	return ((int)typeFlags() & (int)t) != 0;
}

std::string JSONRigidBody::getID()
{
	if (_sID.length() == 0)
		return getName();
	else
		return _sID;
}

std::string JSONRigidBody::getName()
{
    return _sName;
}

std::string JSONRigidBody::getPath()
{
    std::string path = "Models/";
    path.append(getName());
    path.append("/");
    return path;
}

Hydraulics& JSONRigidBody::hydraulics()
{
	return _hydraulics;
}

PivotObjects& JSONRigidBody::pivots()
{
	return _pivots;
}

GSForceGenerator* JSONRigidBody::forceGenerator(const std::string& sName)
{
	return _force_generator_map[sName];
}

std::map<std::string, GSForceGenerator*>& JSONRigidBody::forceGeneratorMap()
{
	return _force_generator_map;
}

bool JSONRigidBody::isUsingMouse()
{
    return _bDrivingByMouse;
}

void JSONRigidBody::setUsingMouse(bool value)
{
    _bDrivingByMouse = value;
}

float JSONRigidBody::getPower(int engine)
{
	return 0.0f;
}

float JSONRigidBody::getPowerOutput(int engine)
{
    return 0.0f;
}

void JSONRigidBody::setPower(float value)
{
    value;
}

GPSLocation JSONRigidBody::getLastPosition()
{
	return _lastGPSPosition;
}

CameraViewProvider* JSONRigidBody::getCameraProvider()
{
    return &_cameraPositionProvider;
}

FlightRecorder & JSONRigidBody::getFlightRecorder()
{
	return _flightRecorder;
}

void JSONRigidBody::drawWindTunnel(Renderer* args)
{
    _windTunnel.drawForceGenerator(this, args);
}

bool JSONRigidBody::onAsyncKeyPress(IScreenMouseInfo *scrn, float dt)
{
    return false;
}
