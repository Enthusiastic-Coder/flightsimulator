#pragma once

#include "Weather.h"

#include <array>
#include <optional>
#include <vector>

namespace AeroFlow
{
enum class Aircraft { A320, A380, SR22, Harrier };
enum class Mode { Off, Live, Tunnel };
enum class Quality { Low, Medium, High };
enum class Colour { Speed, Ambient, Vertical, Turbulence, AoA, Pressure, LiftCoefficient, DragCoefficient, Force, LiftPerSpan };
enum Layer : unsigned {
    Streams=1u, Particles=2u, LocalVectors=4u, Panels=8u, Lift=16u, Drag=32u, Side=64u,
    Resultant=128u, Moments=256u, Wake=512u, Thrust=1024u, Gravity=2048u, Total=4096u,
    Axes=8192u, Normals=16384u, AeroTotal=32768u, ProfileDrag=65536u,
    NozzleResultant=131072u, NozzleComponents=262144u, NozzleMoments=524288u, ReactionThrust=1048576u
};
enum Seed : unsigned {
    Frontal=1u, Vertical=2u, Horizontal=4u, LeftWing=8u, RightWing=16u,
    Roots=32u, Tips=64u, Tail=128u, Fin=256u, Downstream=512u, Custom=1024u
};

struct Panel
{
    unsigned id=0;
    int group=0;
    int surface=-1;
    std::array<Vector3D,4> corners;
    Vector3D position, chord, normal, pointVelocity, ambient, relative, downwash, slipstream;
    Vector3D lift, drag, profileDrag, intrinsic, armMoment;
    double area=0, span=0, aoa=0, beta=0, q=0, cl=0, cd=0, cm=0;
    double deflection=0;
    bool moving=false;
    double spoilerLiftLoss=0, spoilerPressureDrag=0;
};
struct Load
{
    int group=0;
    Vector3D position, force, moment;
    bool resolvedNozzle=false;
};
struct Frame
{
    Vector3D worldCG, cg, velocity, rates;
    QuarternionD bodyToWorld;
    Atmosphere::Field atmosphere;
    Vector3D recordedAmbient;
    double seconds=0;
    bool recorded=false, ambientAvailable=true, rejected=false;
    std::vector<Panel> panels;
    std::vector<Load> loads;
    std::array<Load,5> reactionLoads{};
    bool hasReactionLoads=false;
    Vector3D totalForce,totalMoment,forceResidual,momentResidual, aerodynamicForce, aerodynamicMoment;
    double density=0, sampleMs=0;
};

struct Condition
{
    int aeroStudy=0;
    bool balance=false;
    Aircraft aircraft=Aircraft::A320;
    double wingOffset=0, tailOffset=0, pathDeg=0;
    double speed=95, height=1000, alpha=4, beta=0, mass=0, heading=0;
    Vector3D rates;
    int configuration=0, cgPreset=0;
    bool gearDown=false;
    double throttle=25, elevator=0, trim=0, aileron=0, rudder=0, spoilerLeft=0, spoilerRight=0, nozzle=0;
    bool independentAilerons=false, overrideSurfaces=false, harrierReaction=false;
    std::array<double,6> ailerons{};
    double flap=0, slat=0;
    double wind=0, from=0, vertical=0, turbulence=0, gust=0, gustDuration=8, gustPropagation=0, seconds=0;
};

struct Options
{
    Quality quality=Quality::Medium;
    Colour colour=Colour::Speed;
    unsigned layers=Streams|LocalVectors|Axes;
    unsigned seeds=Frontal;
    int density=5, particleLimit=220;
    double length=2.2, spacing=1, integrationStep=.9, vertical=0, longitudinal=0, opacity=.7, lineWidth=1;
    double lifetime=4, particleSpeed=1, arrowScale=1;
    bool automaticScale=true, aggregate=false, estimated=false, animateTunnel=false, grid=true;
    unsigned momentAxes=7;
    int meshMode=0;
    double meshOpacity=.35;
    bool orthographic=false;
};

struct Statistics
{
    unsigned streamlines=0, particles=0, vertices=0, queries=0;
    double integrationMs=0, refreshHz=0;
    bool reduced=false;
};

struct FieldSample
{
    Vector3D incoming, ambient, turbulence;
    bool valid=false;
};
struct References { double area,span,chord,length; };
References references(Aircraft);
std::optional<std::array<double,7>> coefficients(const Frame&,const Condition&);
double updateRate(Quality quality);
FieldSample sample(const Frame&,const Vector3D& bodyPosition,double seconds);
Vector3D midpoint(const Vector3D& point,const Vector3D& a,const Vector3D& b,double step,bool streamline);
bool finite(const Vector3D&);
}
