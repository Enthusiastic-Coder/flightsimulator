#include "stdafx.h"
#include "TrackerAircraftExterior.h"
#include "A380AileronSchedule.h"
#include "AirbusSpoilerAerodynamics.h"
#include "AircraftObjMesh.h"
#include "OpenGLRenderer.h"
#include "OpenGLPipeline.h"
#include <QOpenGLShaderProgram>

#include <QDir>
#include <QFileInfo>
#include <QtLogging>
#include <QtEnvironmentVariables>
#include <array>
#include <chrono>
#include <cmath>
#include <future>
#include <string_view>
#include <vector>

namespace
{
using AircraftType = TrackerAircraftExterior::Type;
struct AircraftAsset
{
    const char* directory;
    const char* stem;
    std::vector<std::string> liveries;
    Vector3F alignment;
    float diameter;
    float visualScale = 1;
};

const AircraftAsset a320Asset{"TrackerA320", "a320", {"ba", "airfrance"}, {0, 0.05f, 0.72f}, 37.5f};
const AircraftAsset a380Asset{"TrackerA380", "a380", {"ba", "emirates"}, {0, 0.05f, -0.83f}, 81.75f};
const AircraftAsset sr22Asset{
    "SR22", "sr22", {
        "neutral", "ais_flightschool", "atp_flightschoolone", "atp_flightschooltwo",
        "belgian_airforce", "blackshape", "blue_bird", "cirrus_kadet",
        "dhl_feeder", "fedex_feeder", "flyingdoctor", "fokker_four",
        "french_airforce", "green_bigsmurf", "green_calimero", "grob_prefect",
        "grob_tutor", "klm_phmlv", "klm_phmlz", "klm_vliegschool",
        "kustwacht", "logoblue_dark", "logogrey_light", "logoocher_light",
        "logopurple_dark", "logored_ferrari", "logoyellow_dark", "martinair_vliegschool",
        "pilatus_italy", "pilatus_military", "pollution_control", "raytheon_texan",
        "red_white", "red_whitestripes", "short_tucano", "transavia_school",
        "upside_bluedark", "upside_browndark", "upside_purple", "upside_redferrari",
        "upside_yellow", "yellow_question"
    }, {0, 0, 0}, 11.67f
};
// Register the Tracker mesh to the simulator AV-8B envelope instead of rescaling
// the physics. The 0.936 uniform scale matches the legacy overall length and
// wingspan within 0.1 m. Anchor the nose tyre height and longitudinal centre.
const AircraftAsset harrierAsset{"Harrier/Tracker", "av8", {"neutral"}, {0, 2.08f, .086f}, 13.46f, .936f};

const AircraftAsset& assetFor(AircraftType type)
{
    switch (type)
    {
    case AircraftType::A380: return a380Asset;
    case AircraftType::SR22: return sr22Asset;
    case AircraftType::Harrier: return harrierAsset;
    default: return a320Asset;
    }
}

QDir assetRoot(const AircraftAsset& asset)
{
    const QDir models(QDir::current().absoluteFilePath(QStringLiteral("Models")));
    const QDir installed(models.absoluteFilePath(QString::fromLatin1(asset.directory)));
    if (&asset != &harrierAsset)
        return installed;

    const auto custom = qEnvironmentVariable("FLIGHTSIM_HARRIER_ASSETS");
    if (!custom.isEmpty())
        return QDir(custom);
    if (installed.exists(QStringLiteral("av8.obj")))
        return installed;
    // Use the local Tracker checkout in place, including its neutral texture directory.
    auto directory = QDir::current();
    do
    {
        const QDir tracker(directory.absoluteFilePath(QStringLiteral("qml-qtatcx/adsbmodels/av8")));
        if (tracker.exists(QStringLiteral("av8.obj")))
            return tracker;
    } while (directory.cdUp());
    return installed;
}

constexpr std::array<double, 5> lodBoundaries{360, 240, 150, 85, 42};
constexpr int lodCount = static_cast<int>(lodBoundaries.size()) + 1;

int aircraftShadowMode()
{
    static const int mode = [] {
        const auto value = qgetenv("FLIGHTSIM_AIRCRAFT_SHADOWS");
        if (value == "off")
            return 2;
        if (value == "legacy")
            return 0;
        return 1;
    }();
    return mode;
}

QString resolveTexture(const QDir& root, const QString& livery, const QString& name)
{
    const auto file = QFileInfo(name).fileName();
    const auto stem = QFileInfo(file).completeBaseName();
    for (const auto& folder : {livery, QStringLiteral("."), QStringLiteral("../TrackerA320/shared")})
    {
        for (const auto& candidate : {file, stem + QStringLiteral(".png"), stem + QStringLiteral(".bmp")})
        {
            const auto path = root.filePath(folder + QLatin1Char('/') + candidate);
            if (QFileInfo(path).isFile())
                return QDir::cleanPath(path);
        }
    }
    return {};
}

using AircraftObj::Geometry;
using AircraftObj::Model;
using AircraftObj::Part;
using AircraftObj::Textures;

std::unique_ptr<Geometry> importLod(const QDir& root, const AircraftAsset& asset, int livery, int lod)
{
    const auto stem = QString::fromLatin1(asset.stem);
    const auto filename = stem + (lod == 0 ? QStringLiteral(".obj") : QStringLiteral("_%1.obj").arg(lod));
    const auto resolve = [&](const QString& name) {
        return resolveTexture(root, QString::fromStdString(asset.liveries[livery]), name);
    };
    auto geometry = AircraftObj::import(root.filePath(filename), asset.alignment, resolve, true);
    if (geometry && asset.visualScale != 1)
    {
        for (auto& coordinate : geometry->vertices)
            coordinate *= asset.visualScale;
    }
    return geometry;
}

struct LodKey
{
    int livery;
    int lod;
};

struct CacheEntry
{
    std::unique_ptr<Model> model;
    bool failed = false;
};

struct ChildHinge
{
    Vector3F center;
    Vector3F axis;
    float angle = 0;
};

struct PartMotion
{
    Vector3F hinge;
    Vector3F rotation;
    Vector3F hingeAxis;
    float hingeAngle = 0;
    Vector3F slide;
    ChildHinge child;
    Vector3F wheelCenter;
    Vector3F wheelRotation;
    float suspension = 0;
    bool hidden = false;

    bool moving() const
    {
        return hingeAngle != 0 || child.angle != 0 || !(rotation == Vector3F::Null()) ||
            !(wheelRotation == Vector3F::Null()) || suspension != 0;
    }

    bool sameTransform(const PartMotion& other) const
    {
        if (!moving() && !other.moving())
            return true;
        return hinge == other.hinge && rotation == other.rotation && hingeAxis == other.hingeAxis &&
            hingeAngle == other.hingeAngle && slide == other.slide &&
            child.center == other.child.center && child.axis == other.child.axis && child.angle == other.child.angle &&
            wheelCenter == other.wheelCenter && wheelRotation == other.wheelRotation && suspension == other.suspension;
    }
};

float smoothUnit(double value)
{
    const float t = static_cast<float>(std::clamp(value, 0.0, 1.0));
    return t * t * (3 - 2 * t);
}

struct A380Hinge
{
    std::string_view prefix;
    Vector3F root;
    Vector3F tip;
};

// Right-side hinge lines from the clean OBJ edges, in unaligned mesh metres.
// Use the same lines for all six LODs: the simplified meshes trim some ends.
// The aileron hinge uses the midpoints between the upper and lower leading
// edge vertices at the inboard and outboard ends of the LOD 0 part.
const A380Hinge a380AileronHinge{
    "aileron_", {26.554f, 6.567f, 4.928f}, {35.913f, 7.795f, 9.301f}
};
const A380Hinge a380FlapHinges[] = {
    {"flap_in_",  { 4.39f, 3.58f, -4.09f}, {11.75f, 4.51f, -1.80f}},
    {"flap_out_", {11.83f, 4.69f, -1.85f}, {26.30f, 6.62f,  4.11f}},
};
const A380Hinge a380SlatHinges[] = {
    {"LEflap_inb_", { 5.19f, 4.58f, -17.29f}, {13.25f, 5.51f, -10.59f}},
    {"LEflap_mid_", {15.97f, 5.84f,  -8.49f}, {24.56f, 6.85f,  -2.44f}},
    {"LEflap_out_", {27.10f, 7.15f,  -0.60f}, {36.13f, 8.18f,   5.61f}},
};
// Inboard and outboard mid-thickness points along the forward mesh edges.
const A380Hinge a380SpoilerHinges[] = {
    {"", {7.2860f,4.7173f,-3.7993f}, {11.7036f,5.2096f,-2.8248f}},
    {"", {11.8432f,5.2413f,-2.7634f}, {17.0860f,5.8850f,-.5554f}},
    {"", {17.1751f,5.8793f,-.4863f}, {21.0335f,6.3691f,1.1511f}},
    {"", {21.1146f,6.3775f,1.1581f}, {24.9732f,6.8738f,2.8021f}},
};

void setA380Hinge(PartMotion& motion, const A380Hinge& hinge, bool right, float angle,float meshCentreX=.0275f)
{
    motion.hinge = hinge.root;
    auto axis = hinge.tip - hinge.root;
    if (!right)
    {
        motion.hinge.x = 2 * meshCentreX - motion.hinge.x;
        axis.x = -axis.x;
    }
    // Both directed axes point towards +X. Mirroring does not reverse deflection.
    motion.hingeAxis = axis.Unit() * (right ? 1.0f : -1.0f);
    motion.hingeAngle = angle;
}

// LOD 0 tyre centres measured in the original OBJ, before exterior alignment.
// Each row is one suspension channel and each point is the centre of a tyre pair.
const Vector3F a380Axles[5][3] = {
    {{ 0.0024f, 0.6753f, -30.2288f}},
    {{-5.8222f, 0.6753f,  -5.0230f}, {-5.8222f, 0.6753f, -3.4591f}},
    {{ 5.7905f, 0.6753f,  -5.0230f}, { 5.7905f, 0.6753f, -3.4591f}},
    {{-2.2112f, 0.6753f,  -1.1235f}, {-2.2112f, 0.6753f,  0.4355f}, {-2.2112f, 0.6753f, 2.0948f}},
    {{ 2.2259f, 0.6753f,  -1.1235f}, { 2.2259f, 0.6753f,  0.4355f}, { 2.2259f, 0.6753f, 2.0948f}},
};

// Bogie pin on each lower strut centreline, at the neutral truck beam height.
// Unaligned OBJ coordinates, ordered left/right wing then left/right body.
const Vector3F a380BogieHinges[] = {
    {-5.8227f, 0.6769f, -4.2436f}, {5.7910f, 0.6769f, -4.2436f},
    {-2.2170f, 0.6753f,  0.4248f}, {2.2318f, 0.6753f,  0.4248f},
};

// Split the existing gear cycle into door opening, leg travel and door closing.
// A single curve in recorded extension also supports a mid-cycle reversal.
constexpr double a380LegStarts = 0.20;
constexpr double a380LegEnds = 0.80;

float a380LegTravel(double extension)
{
    return smoothUnit((extension - a380LegStarts) / (a380LegEnds - a380LegStarts));
}

float a380BayDoorTravel(double extension)
{
    return smoothUnit(extension / a380LegStarts) *
           smoothUnit((1.0 - extension) / (1.0 - a380LegEnds));
}

Vector3F a380WingGearHinge(float side)
{
    return {side * 5.81f, 4.04f, -4.03f};
}

struct A380DoorHinge
{
    std::string_view prefix;
    Vector3F forward;
    Vector3F aft;
    float centreX;
    float rightAngle;
};

// Hinge lines follow the LOD 0 panel edges in unaligned mesh coordinates.
// The lower LODs use the same pivots, even when a mesh omits part of an edge.
const A380DoorHinge a380BodyOuterDoor{
    "body_door_out_", {3.45f, 1.77f, -2.55f}, {3.57f, 2.12f, 2.63f}, 0.001f, -99.0f
};
const A380DoorHinge a380BayDoors[] = {
    {"nose_door_fwd_", {0.98f, 3.76f, -34.87f}, {1.27f, 3.36f, -32.78f},  0.003f, -62.0f},
    {"wing_door_inb_", {1.47f, 1.80f,  -6.04f}, {1.50f, 1.87f,  -3.07f}, -0.031f,  79.0f},
    {"body_door_inb_", {0.95f, 1.93f,  -2.54f}, {0.95f, 2.10f,   2.64f},  0.001f,  94.0f},
    a380BodyOuterDoor,
};
const A380DoorHinge a380LinkedDoors[] = {
    {"nose_door_aft_",       {0.72f, 2.90f, -32.63f}, {0.77f, 2.68f, -30.32f}, 0.004f, -69.2f},
    {"wing_door_out_up_",    {6.59f, 3.32f,  -4.48f}, {6.36f, 3.36f,  -3.26f}, 0.028f, -35.0f},
};
const A380DoorHinge a380BodyCentreDoor{
    "body_door_outinner_", {2.72f, 1.84f, -0.66f}, {2.72f, 1.94f, 2.52f}, 0.001f, -72.0f
};

ChildHinge a380DoorRotation(const A380DoorHinge& door, bool right, float travel)
{
    auto forward = door.forward;
    auto aft = door.aft;
    if (!right)
    {
        forward.x = 2 * door.centreX - forward.x;
        aft.x = 2 * door.centreX - aft.x;
    }
    return {forward, (aft - forward).Unit(), (right ? 1.0f : -1.0f) * door.rightAngle * travel};
}

PartMotion a380DoorMotion(std::string_view name, const AircraftExteriorPose& pose)
{
    PartMotion motion{};
    const bool right = name.find("_rh") != name.npos;
    const float leg = a380LegTravel(pose.gear);
    const float bay = a380BayDoorTravel(pose.gear);
    if (name.find("wing_door_out_lw_") == 0)
    {
        // This fairing is authored in the stowed position and follows the wing strut.
        const float side = right ? 1.0f : -1.0f;
        motion.hinge = a380WingGearHinge(side);
        motion.rotation.z = -side * 90 * leg;
        return motion;
    }
    for (const auto& door : a380LinkedDoors)
        if (name.find(door.prefix) == 0)
        {
            motion.child = a380DoorRotation(door, right, leg);
            return motion;
        }
    if (name.find(a380BodyCentreDoor.prefix) == 0)
    {
        // The inset panel shares the outer door's motion and hinges clear of
        // the deployed leg when that outer door returns flush.
        const auto outer = a380DoorRotation(a380BodyOuterDoor, right, bay);
        motion.hinge = outer.center;
        motion.hingeAxis = outer.axis;
        motion.hingeAngle = outer.angle;
        motion.child = a380DoorRotation(a380BodyCentreDoor, right, leg);
        return motion;
    }
    for (const auto& door : a380BayDoors)
        if (name.find(door.prefix) == 0)
        {
            motion.child = a380DoorRotation(door, right, bay);
            break;
        }
    return motion;
}

PartMotion a380GearMotion(std::string_view name, const AircraftExteriorPose& pose)
{
    const bool nose = name.find("WHEEL_nose_") == 0;
    const bool body = name.find("WHEEL_body_") == 0;
    const bool right = name.find("_rh") != name.npos;
    const float side = right ? 1.0f : -1.0f;
    const int gear = nose ? 0 : (body ? 3 : 1) + static_cast<int>(right);
    const float fold = 1 - a380LegTravel(pose.gear);
    PartMotion motion{};
    motion.hidden = pose.gear <= a380LegStarts;
    // The nose retracts forwards, the body gears aft and the wing gears inboard.
    if (nose)
        motion.hinge = {0, 3.03f, -30.04f};
    else if (body)
        motion.hinge = {side * 2.22f, 2.87f, 0.68f};
    else
        motion.hinge = a380WingGearHinge(side);
    motion.rotation = nose ? Vector3F(-90 * fold, 0, 0)
        : body ? Vector3F(90 * fold, 0, 0) : Vector3F(0, 0, side * 90 * fold);

    const bool truck = name.find("_LG_") != name.npos || name.find("WHEEL_nose_wheels") == 0;
    const bool fork = name.find("WHEEL_nose_fork") == 0;
    if (truck || fork)
        motion.suspension = -pose.suspension[gear] * (1 - fold);
    if (nose && (truck || fork))
    {
        // Steer around the sliding nose strut centreline, above the spin joint.
        motion.child = {{-0.0088f, 0.6753f, -30.2155f}, {0, 1, 0}, pose.steering};
    }
    else if (truck)
    {
        const auto& surface = pose.mainBogieSurfaces[gear - 1];
        const float deployment = smoothUnit((pose.gear - 0.45) / 0.55);
        // Visual estimates. Negative model pitch hangs the rear axle lower.
        const float droop = body ? -6.0f : -10.0f;
        // Match the existing spring contact threshold, fading in over the last 20 cm.
        const float ground = 1.0f - smoothUnit((surface.clearanceMetres - 0.10) / 0.20);
        const float angle = droop + ground * (surface.levelAngleDegrees - droop);
        motion.child = {a380BogieHinges[gear - 1], {1, 0, 0}, deployment * angle};
    }
    const auto axleMarker = name.find("_axle_");
    if (axleMarker != name.npos && axleMarker + 6 < name.size())
    {
        const int axle = name[axleMarker + 6] - '0';
        const int axleCount = nose ? 1 : body ? 3 : 2;
        if (axle >= 0 && axle < axleCount)
        {
            motion.wheelCenter = a380Axles[gear][axle];
            // Physics/replay provide one wheel phase per strut. Reuse it on
            // each pair's own axis without spinning the bogie or brakes.
            motion.wheelRotation.x = -pose.wheelAngle[gear];
        }
    }
    return motion;
}

PartMotion harrierMotion(std::string_view name, const AircraftExteriorPose& pose)
{
    PartMotion motion{};
    if (name == "NozzleFL" || name == "NozzleFR" || name == "NozzleRL" || name == "NozzleRR")
    {
        // LOD 0 mounting rings (constant-X vertices), shared by all six LODs.
        // The neutral outlet faces aft.
        // Retain a common transverse axle and actuator for all four nozzles.
        const float side = name.back() == 'R' ? 1.0f : -1.0f;
        const bool front = name[6] == 'F';
        motion.hinge = front ? Vector3F{side * .600f, -.2115f, -1.0437f}
                             : Vector3F{side * .560f, -.2718f, .9732f};
        motion.rotation.x = -pose.nozzleAngle;
    }
    else if (name == "AileronLef" || name == "AileronRig" || name == "FlapLeft" || name == "FlapRight")
    {
        const bool flap = name.substr(0, 4) == "Flap";
        const bool left = name == "AileronLef" || name == "FlapLeft";
        const float side = left ? -1.0f : 1.0f;
        motion.hinge = flap ? Vector3F{side * .848f, .3796f, 1.362f}
                            : Vector3F{side * 2.796f, -.0441f, 2.0324f};
        const auto tip = flap ? Vector3F{side * 2.5206f, .0152f, 1.9135f}
                              : Vector3F{side * 4.2757f, -.3523f, 2.4154f};
        motion.hingeAxis = (tip - motion.hinge).Unit() * side;
        motion.hingeAngle = flap ? -(left ? pose.flapLeft : pose.flapRight)
                                 : -(left ? pose.aileronLeft : pose.aileronRight);
    }
    else if (name.substr(0, 8) == "Elevator")
    {
        // The root fairing and stabilator move together, around the same shaft.
        motion.hinge = {0, .569f, 5.844f};
        motion.rotation.x = -(name.substr(0, 9) == "ElevatorL" ? pose.elevatorLeft : pose.elevatorRight);
    }
    else if (name == "Rudder")
    {
        motion.hinge = {0, .6912f, 6.1852f};
        motion.hingeAxis = Vector3F(0, 1.5466f, .3288f).Unit();
        motion.hingeAngle = -pose.rudder;
    }
    else if (name == "WHEELWheelFron1" || name == "WHEELGearFrontA" || name == "WHEELWheelFron0")
    {
        motion.wheelCenter = {0, -1.74924f, -2.01807f};
        motion.wheelRotation = {name == "WHEELWheelFron1" ? -pose.wheelAngle[0] : 0, pose.steering, 0};
        motion.suspension = -pose.suspension[0];
    }
    else if (name == "WHEELWheelRearL" || name == "WHEELWheelRearR" ||
             name == "WHEELWheelRearP" || name == "WHEELGearRearAr")
    {
        const bool tire = name == "WHEELWheelRearL" || name == "WHEELWheelRearR";
        motion.wheelCenter = {0, -1.3788f, 1.47419f};
        motion.wheelRotation.x = tire ? -pose.wheelAngle[3] : 0;
        motion.suspension = -pose.suspension[3];
    }
    else if (name == "WHEELWheelRigL1" || name == "WHEELWheelRigR1" ||
             name == "WHEELWheelRigPi" || name == "WHEELWheelRigP0" ||
             name == "WHEELWheelRigAr" || name == "WHEELWheelRigA0")
    {
        const bool left = name == "WHEELWheelRigL1" || name == "WHEELWheelRigPi" || name == "WHEELWheelRigAr";
        const int wheel = left ? 1 : 2;
        const bool tire = name == "WHEELWheelRigL1" || name == "WHEELWheelRigR1";
        motion.wheelCenter = {left ? -2.64f : 2.64f, -1.4408f, 2.038f};
        motion.wheelRotation.x = tire ? -pose.wheelAngle[wheel] : 0;
        motion.suspension = -pose.suspension[wheel];
    }
    return motion;
}

PartMotion motionFor(const Part& part, AircraftType type, const AircraftExteriorPose& pose)
{
    const std::string_view name = part.name;
    const auto begins = [name](std::string_view prefix) { return name.substr(0, prefix.size()) == prefix; };
    const Vector3F center = (part.low + part.high) * 0.5f;
    const bool large = type == AircraftType::A380;
    const bool right = center.x > 0;
    const float side = right ? 1.0f : -1.0f;
    PartMotion motion{};
    if (type == AircraftType::Harrier)
        return harrierMotion(name, pose);
    if (type == AircraftType::SR22)
    {
        if (name == "SR22_Propeller")
        {
            motion.hinge = {0.000895f, 1.15336f, -3.58f};
            motion.rotation.z = pose.propellerAngle;
        }
        else if (begins("Wheel"))
        {
            const int wheel = name == "WheelF" ? 0 : name == "WheelL" ? 1 : 2;
            const Vector3F centres[] = {{0.00051f, 0.11294f, -3.10483f},
                                        {-1.5415f, 0.19547f, -1.0627f}, {1.5408f, 0.19547f, -1.0627f}};
            motion.wheelCenter = centres[wheel];
            motion.wheelRotation = {-pose.wheelAngle[wheel], wheel == 0 ? pose.steering : 0, 0};
            motion.suspension = -pose.suspension[wheel];
        }
        else if (begins("Ailero") || begins("Flap") || begins("Elev") || name == "Rudder")
        {
            const bool left = name.back() == 'L';
            const float side = left ? -1.0f : 1.0f;
            Vector3F end;
            if (begins("Ailero"))
            {
                motion.hinge = {side * 3.59f, 1.063f, -0.734f};
                end = {side * 5.034f, 1.169f, -0.807f};
                motion.hingeAngle = left ? pose.aileronLeft : pose.aileronRight;
            }
            else if (begins("Flap"))
            {
                motion.hinge = {side * 0.927f, 0.86f, -0.593f};
                end = {side * 3.584f, 1.063f, -0.734f};
                motion.hingeAngle = left ? -pose.flapLeft : -pose.flapRight;
            }
            else if (begins("Elev"))
            {
                motion.hinge = {side * 0.145f, 1.339f, 2.965f};
                end = {side * 1.799f, 1.359f, 2.965f};
                motion.hingeAngle = left ? pose.elevatorLeft : pose.elevatorRight;
            }
            else
            {
                motion.hinge = {0, 1.35f, 3.32f};
                end = {0, 2.64f, 3.5f};
                motion.hingeAngle = pose.rudder;
            }
            motion.hingeAxis = (end - motion.hinge).Unit() * side;
        }
        return motion;
    }
    if (large && begins("WHEEL_"))
        return a380GearMotion(name, pose);

    if (type == AircraftType::A320 && (name == "A320AileronLeft" || name == "A320AileronRight"))
    {
        // Forward edge of the LOD 0 aileron skins, in unaligned OBJ metres.
        // LOD 5 simplifies the outline but uses the same hinge.
        motion.hinge = {side * 13.55470f, 3.83084f, 2.71408f};
        const Vector3F tip{side * 16.21028f, 4.02393f, 3.80474f};
        // Both aerodynamic hinge axes point towards +X. rotateAboutAxis
        // negates its input, so pass the opposite of the actuator angle.
        motion.hingeAxis = (tip - motion.hinge).Unit() * side;
        motion.hingeAngle = -(right ? pose.aileronRight : pose.aileronLeft);
        return motion;
    }

    if (type == AircraftType::A320 && (begins("LeftStabilizer") || begins("RightStabilizer")))
    {
        const bool rightTail = begins("RightStabilizer");
        const float tailSide = rightTail ? 1.0f : -1.0f;
        // The tailplane incidence axis passes through the two body pivots at Y=4.83,
        // Z=17.0. Express the shared X-axis in the original, unaligned OBJ frame.
        motion.hinge = {0, 4.78f, 16.28f};
        motion.hingeAxis = {1, 0, 0};
        // Positive aerodynamic deflection is a right-handed turn about the
        // directed axis. The model rotation convention uses the opposite sign.
        motion.hingeAngle = -(rightTail ? pose.stabiliserRight : pose.stabiliserLeft);
        if (name.find("_Elevator") != name.npos)
        {
            const Vector3F root(tailSide * 0.90955f, 4.63879f, 16.57519f);
            const Vector3F tip(tailSide * 6.26188f, 5.19509f, 18.51003f);
            // The hinge endpoints mirror, and both directed axes point towards +X.
            motion.child = {root, (tip - root).Unit() * tailSide,
                            -(rightTail ? pose.elevatorRight : pose.elevatorLeft)};
        }
        return motion;
    }

    if (begins("WHEEL"))
    {
        const bool nose = begins("WHEELFront") || begins("WHEELN");
        const bool tyre = name.find("Tire") != name.npos;
        const auto wheel = nose ? 0 : 1 + static_cast<int>(right);
        const float fold = 1 - smoothUnit((pose.gear - 0.14) / 0.86);
        motion.hidden = pose.gear <= 0.14;
        // Hinge points and fold directions from Tracker View3D::gearLayout.
        if (nose)
            motion.hinge = Vector3F(0, 1.92f, -13.0f);
        else
            motion.hinge = Vector3F(side * 3.68f, 3.03f, -0.39f);
        motion.rotation = nose ? Vector3F(-90 * fold, 0, 0) : Vector3F(0, 0, side * 90 * fold);
        if (tyre)
        {
            motion.wheelCenter = center;
            motion.wheelRotation = Vector3F(-pose.wheelAngle[wheel], nose ? pose.steering : 0, 0);
            motion.suspension = -pose.suspension[wheel] * (1 - fold);
        }
    }
    else if (large && name.find("_door_") != name.npos)
        return a380DoorMotion(name, pose);
    else
    {
        if (large)
        {
            if (begins("spoiler_"))
            {
                for (std::size_t group=0;group<AirbusSpoilers::a380Groups.size();++group)
                {
                    const int meshNumber=right ? 5+static_cast<int>(group) : 4-static_cast<int>(group);
                    if (name.size()>9 && name[8]==char('0'+meshNumber) && name[9]=='_')
                    {
                        setA380Hinge(motion,a380SpoilerHinges[group],right,
                            pose.spoiler[(right ? AirbusSpoilers::a380Groups.size() : 0)+group],AirbusSpoilers::a380MeshCentreX);
                        break;
                    }
                }
                return motion;
            }
            if (begins("stabilizer_") || begins("elevator_"))
            {
                // The OBJ has no trim pivot. Use a common spanwise axis through
                // the middle of the inboard tailplane section at Z = 26.50 m.
                motion.hinge = {0, 7.45f, 26.50f};
                motion.hingeAxis = {1, 0, 0};
                motion.hingeAngle = -(right ? pose.stabiliserRight : pose.stabiliserLeft);
                if (begins("elevator_"))
                {
                    // Mid-thickness points on each LOD 0 elevator's leading edge.
                    // Both axes point towards +X, matching the aerodynamic convention.
                    const Vector3F root = right ? Vector3F(1.582f, 7.617f, 28.592f)
                                                : Vector3F(-1.538f, 7.614f, 28.698f);
                    const Vector3F tip = right ? Vector3F(13.783f, 8.974f, 34.238f)
                                               : Vector3F(-13.741f, 8.972f, 34.150f);
                    motion.child = {root, (tip - root).Unit() * side,
                                    -(right ? pose.elevatorRight : pose.elevatorLeft)};
                }
                return motion;
            }
            if (begins(a380AileronHinge.prefix))
            {
                const std::array<std::string_view,3> names{"inboard","middle","outboard"};
                for (std::size_t i=0;i<names.size();++i)
                    if (name.find(names[i])!=name.npos)
                    {
                        const auto span=a380AileronHinge.tip-a380AileronHinge.root;
                        const A380Hinge hinge{"",a380AileronHinge.root+span*float(A380Ailerons::hingeFraction[i]),
                            a380AileronHinge.root+span*float(A380Ailerons::hingeFraction[i+1])};
                        setA380Hinge(motion,hinge,right,-pose.a380Ailerons[(right ? 3 : 0)+i]);
                        return motion;
                    }
                // External asset overrides can still supply the original single piece.
                setA380Hinge(motion,a380AileronHinge,right,-(right ? pose.aileronRight : pose.aileronLeft));
                return motion;
            }
            for (const auto& hinge : a380FlapHinges)
                if (begins(hinge.prefix))
                {
                    const float angle = right ? pose.flapRight : pose.flapLeft;
                    setA380Hinge(motion, hinge, right, -angle);
                    // Approximate Fowler track travel in the mesh's aft direction.
                    // Use common travel to avoid pulling adjacent panels apart along the track.
                    constexpr float fullTravelMetres = 0.75f;
                    motion.slide.z = fullTravelMetres * smoothUnit(angle / 33.0);
                    return motion;
                }
            for (const auto& hinge : a380SlatHinges)
                if (begins(hinge.prefix))
                {
                    setA380Hinge(motion, hinge, right, right ? pose.slatRight : pose.slatLeft);
                    return motion;
                }
        }
        motion.hinge = Vector3F(center.x, center.y, part.low.z);
        if (begins("rudder") || begins("Rudder"))
        {
            motion.hinge.x = 0;
            motion.rotation.y = pose.rudder;
        }
        else if (begins("flap_in_") || begins("flap_out_"))
            motion.rotation.x = -(right ? pose.flapRight : pose.flapLeft);
        else if (type == AircraftType::A320 && begins("slat_"))
            motion.rotation.x = right ? pose.slatRight : pose.slatLeft;
    }
    return motion;
}

void rotateAboutAxis(OpenGLMatrixStack& stack, const Vector3F& axis, float degrees)
{
    const double half = DegreesToRadians(-static_cast<double>(degrees)) / 2;
    const auto vector = axis.toDouble() * std::sin(half);
    const QuarternionD rotation(std::cos(half), vector.x, vector.y, vector.z);
    const auto x = QVRotate(rotation, Vector3D(1, 0, 0));
    const auto y = QVRotate(rotation, Vector3D(0, 1, 0));
    const auto z = QVRotate(rotation, Vector3D(0, 0, 1));
    Matrix4x4D transform;
    transform.LoadIdentity();
    transform.m11 = x.x; transform.m12 = y.x; transform.m13 = z.x;
    transform.m21 = x.y; transform.m22 = y.y; transform.m23 = z.y;
    transform.m31 = x.z; transform.m32 = y.z; transform.m33 = z.z;
    stack.Top() *= transform;
}

void applyMotion(OpenGLMatrixStack& stack, const PartMotion& motion, const AircraftAsset& asset)
{
    const auto hinge = (motion.hinge + asset.alignment) * asset.visualScale;
    if (!(motion.slide == Vector3F::Null()))
        stack.Translate(motion.slide);
    stack.Translate(hinge);
    if (motion.hingeAngle != 0)
        rotateAboutAxis(stack, motion.hingeAxis, motion.hingeAngle);
    else
        stack.Top().RotateModel(motion.rotation);
    stack.Translate(-hinge);

    // Apply child rotations in the deployed, suspension-shifted parent frame.
    // Wheel spin is innermost so steering and bogie tilt carry the axle with them.
    if (motion.suspension != 0)
        stack.Translate(0, motion.suspension, 0);
    if (motion.child.angle != 0)
    {
        const auto center = (motion.child.center + asset.alignment) * asset.visualScale;
        stack.Translate(center);
        rotateAboutAxis(stack, motion.child.axis, motion.child.angle);
        stack.Translate(-center);
    }
    if (!(motion.wheelRotation == Vector3F::Null()))
    {
        const auto center = (motion.wheelCenter + asset.alignment) * asset.visualScale;
        stack.Translate(center);
        stack.Top().RotateModel(motion.wheelRotation);
        stack.Translate(-center);
    }
}
}

struct TrackerAircraftExterior::State
{
    explicit State(AircraftType type)
        : type(type), asset(assetFor(type)), root(assetRoot(asset)),
          available(type != AircraftType::Harrier ||
              (qEnvironmentVariable("FLIGHTSIM_HARRIER_ASSETS") != QStringLiteral("legacy") &&
               root.exists(QStringLiteral("av8.obj")))),
          cache(asset.liveries.size()) {}
    AircraftType type;
    const AircraftAsset& asset;
    QDir root;
    bool available;
    Textures textures;
    std::vector<std::array<CacheEntry, lodCount>> cache;
    std::future<std::unique_ptr<Geometry>> pending;
    LodKey pendingKey{};
    LodKey activeKey{};
    Model* active = nullptr;
    int selection = 0;
    int automaticLod = -1;
    int forcedLod = -1;
    bool diagnostics = false;
};

TrackerAircraftExterior::TrackerAircraftExterior(Type type) : _state(std::make_unique<State>(type)) {}
TrackerAircraftExterior::~TrackerAircraftExterior() = default;

void TrackerAircraftExterior::cycleLivery()
{
    auto& state = *_state;
    state.selection = (state.selection + 1) % static_cast<int>(state.asset.liveries.size());
    for (auto& entry : state.cache[state.selection])
        entry.failed = false;
}

void TrackerAircraftExterior::cycleForcedLod()
{
    auto& state = *_state;
    state.diagnostics = true;
    state.forcedLod = state.forcedLod == lodCount - 1 ? -1 : state.forcedLod + 1;
    if (state.forcedLod >= 0)
        state.cache[state.selection][state.forcedLod].failed = false;
}

void TrackerAircraftExterior::prepare(double projectedPixels)
{
    auto& state = *_state;
    if (!state.available)
        return;
    if (state.automaticLod < 0)
    {
        state.automaticLod = 0;
        while (state.automaticLod < lodCount - 1 && projectedPixels < lodBoundaries[state.automaticLod])
            ++state.automaticLod;
    }
    else
    {
        while (state.automaticLod < lodCount - 1 && projectedPixels < lodBoundaries[state.automaticLod] * 0.85)
            ++state.automaticLod;
        while (state.automaticLod > 0 && projectedPixels > lodBoundaries[state.automaticLod - 1] * 1.15)
            --state.automaticLod;
    }

    if (state.pending.valid() && state.pending.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
    {
        const auto [livery, lod] = state.pendingKey;
        auto& entry = state.cache[livery][lod];
        try
        {
            auto geometry = state.pending.get();
            if (geometry)
            {
                auto model = std::make_unique<Model>();
                if (model->upload(*geometry, state.textures))
                {
                    qInfo("Tracker %s %s LOD %d ready: %zu triangles", state.asset.stem, state.asset.liveries[livery].c_str(), lod,
                          geometry->vertices.size() / 9);
                    entry.model = std::move(model);
                    if (!state.active)
                    {
                        state.active = entry.model.get();
                        state.activeKey = {livery, lod};
                    }
                }
            }
        }
        catch (const std::exception& error)
        {
            qWarning("Tracker %s LOD %d load failed: %s", state.asset.stem, lod, error.what());
        }
        entry.failed = !entry.model;
    }

    const int requestedLod = state.forcedLod >= 0 ? state.forcedLod : state.automaticLod;
    auto& livery = state.cache[state.selection];
    // If the first mesh cannot load, try a different LOD of the same exterior.
    const int lod = !state.active && livery[requestedLod].failed
        ? (requestedLod == lodCount - 1 ? 0 : lodCount - 1) : requestedLod;
    auto& desired = livery[lod];
    if (desired.model)
    {
        state.active = desired.model.get();
        state.activeKey = {state.selection, lod};
    }
    else if (!desired.failed && !state.pending.valid())
    {
        state.pendingKey = {state.selection, lod};
        try
        {
            state.pending = std::async(std::launch::async, importLod, state.root, std::cref(state.asset), state.selection, lod);
        }
        catch (const std::exception& error)
        {
            desired.failed = true;
            qWarning("Tracker %s LOD %d worker failed: %s", state.asset.stem, lod, error.what());
        }
    }
}

bool TrackerAircraftExterior::render(Renderer& renderer, const AircraftExteriorPose& pose, unsigned int shadowMaps)
{
    auto* model = _state->active;
    if (!model)
        return false;

    model->bind(renderer);
    auto& shader = renderer.progId();
    const int shadowMode = shadowMaps > 0 ? shader.uniformLocation("aircraftShadowMode") : -1;
    if (shadowMode >= 0)
        shader.setUniformValue(shadowMode, aircraftShadowMode());
    const auto drawRun = [&](std::size_t first, std::size_t end, const PartMotion& motion)
    {
        if (motion.hidden || first == end)
            return;
        if (motion.moving())
            model->draw(renderer, first, end, shadowMaps, [&](unsigned int cam) {
                applyMotion(OpenGLPipeline::Get(cam).GetModel(), motion, _state->asset);
            });
        else
            model->draw(renderer, first, end, shadowMaps);
    };
    std::size_t first = 0;
    PartMotion current;
    for (std::size_t i = 0; i < model->parts.size(); ++i)
    {
        const auto next = motionFor(model->parts[i], _state->type, pose);
        if (i == 0 || next.hidden != current.hidden || !current.sameTransform(next))
        {
            drawRun(first, i, current);
            first = i;
            current = next;
        }
    }
    drawRun(first, model->parts.size(), current);
    if (shadowMode >= 0)
        shader.setUniformValue(shadowMode, 0);
    model->release(renderer);
    return true;
}

bool TrackerAircraftExterior::isLoading() const
{
    return _state->pending.valid();
}

bool TrackerAircraftExterior::loading() const
{
    return _state->pending.valid();
}

bool TrackerAircraftExterior::hasModel() const
{
    return _state->active != nullptr;
}

std::string TrackerAircraftExterior::diagnosticLabel(bool includeWhenHidden) const
{
    const auto& state = *_state;
    if (!state.diagnostics && !includeWhenHidden)
        return {};

    std::string label = state.active
        ? std::string(state.asset.stem) + " " + state.asset.liveries[state.activeKey.livery] + " LOD " + std::to_string(state.activeKey.lod)
        : std::string(state.asset.stem);
    if (state.type == AircraftType::Harrier && !state.available)
        return "Harrier  LEGACY";
    if (state.type == AircraftType::Harrier && !state.active)
        label = "Harrier  LEGACY";
    const int lod = state.forcedLod >= 0 ? state.forcedLod : state.automaticLod;
    label += state.forcedLod >= 0 ? "  FORCED" : "  AUTO";
    if (lod >= 0 && (!state.active || state.activeKey.livery != state.selection || state.activeKey.lod != lod))
    {
        const bool failed = state.cache[state.selection][lod].failed;
        label += std::string(failed ? "  UNAVAILABLE " : "  LOADING ") + state.asset.liveries[state.selection] +
            " LOD " + std::to_string(lod);
    }
    return label;
}

double TrackerAircraftExterior::projectionDiameter() const
{
    return _state->asset.diameter;
}

std::optional<std::array<AircraftSpotlight, 2>> TrackerAircraftExterior::landingSpotlights() const
{
    if (_state->type != AircraftType::A320)
        return std::nullopt;

    // Tracker wing-root mounts with the same alignment baked into every OBJ LOD.
    const Vector3F alignment = _state->asset.alignment;
    const Vector3F downAndForward(0, -0.14f, -1);
    const AircraftSpotlight left{Vector3F(-2.45f, 2.98f, -5.15f) + alignment,
                                downAndForward.Unit(), 7, 15, 5.5f, 1050, 155};
    auto right = left;
    right.position.x = 2.45f + alignment.x;
    return std::array<AircraftSpotlight, 2>{left, right};
}

void TrackerAircraftExterior::renderLights(Renderer& renderer, QOpenGLShaderProgram& shader,
    const AircraftExteriorPose& pose, int width, int height, float daylight,
    double heightAboveGround, const Vector3D& groundUp, bool landingLightsOn) const
{
    if (!_state->active)
        return;

    // Canonical anchors from Tracker LOD 0 and the staged SR22 geometry.
    const bool cirrus = _state->type == AircraftType::SR22;
    const bool large = _state->type == AircraftType::A380;
    const Vector3F left = cirrus ? Vector3F(-5.891f, 1.238f, -1.003f)
        : large ? Vector3F(-40.004f, 8.431f, 8.398f) : Vector3F(-16.715f, 3.855f, 2.991f);
    const Vector3F right = cirrus ? Vector3F(5.906f, 1.238f, -1.003f)
        : large ? Vector3F(40.028f, 8.568f, 8.398f) : Vector3F(16.719f, 3.855f, 2.991f);
    const Vector3F beacon = cirrus ? Vector3F(0, 2, -0.995f)
        : large ? Vector3F(0.004f, 11.053f, -17.002f) : Vector3F(0, 5.741f, -6.269f);
    const Vector3F red(1, 0.04f, 0.02f), green(0.08f, 1, 0.20f), white(1, 1, 1);
    const Vector3F warm(1, 0.96f, 0.86f);

    auto& pipeline = OpenGLPipeline::Get(renderer.camID);
    const auto mvp = pipeline.GetMVP();
    const auto eye = pipeline.GetModelView().Inverse() * Vector4D(0, 0, 0, 1);
    const Vector3D eyePosition(eye.x, eye.y, eye.z);
    const float distance = static_cast<float>(eyePosition.Magnitude());
    if (distance >= 40 * 1852.0f)
        return;

    std::vector<Vector4F> positions, colors;
    std::vector<float> uv;
    constexpr int corners[][2] = {{-1,-1}, {1,-1}, {1,1}, {-1,-1}, {1,1}, {-1,1}};
    const auto project = [&](const Vector3D& point) {
        return mvp * Vector4D(point.x, point.y, point.z, 1);
    };
    const auto addBodyGlow = [&](const Vector3F& position, const Vector3F& tint, float strength,
                                 float radius, bool core) {
        const auto center = project(position.toDouble());
        if (strength <= 0 || center.w <= 0 || std::abs(center.z) > center.w)
            return;
        radius *= core ? 1.0f : (daylight > 0.5f ? 0.8f : 1.5f);
        const double dx = 2 * radius * center.w / width, dy = 2 * radius * center.w / height;
        if (std::abs(center.x) > center.w + dx || std::abs(center.y) > center.w + dy)
            return;
        for (const auto& corner : corners)
        {
            positions.emplace_back(center.x + dx * corner[0], center.y + dy * corner[1], center.z, center.w);
            colors.emplace_back(tint.x, tint.y, tint.z, strength);
            uv.insert(uv.end(), {float(corner[0]), float(corner[1]) - (core ? 3.0f : 0.0f)});
        }
    };
    const auto addGlow = [&](const Vector3F& position, const Vector3F& tint, float strength,
                             float radius, bool core = false) {
        addBodyGlow(position + _state->asset.alignment, tint, strength, radius, core);
    };

    const float night = 1.0f - daylight;
    const float visibility = std::clamp(1.0f - distance / (40 * 1852.0f), 0.0f, 1.0f);
    if (!cirrus)
    {
        addGlow(left + Vector3F(-0.22f, 0, 0), red, visibility * (0.45f + 0.35f * night), 2.4f, true);
        addGlow(right + Vector3F(0.22f, 0, 0), green, visibility * (0.45f + 0.35f * night), 2.4f, true);
        addGlow(large ? Vector3F(0, 9.4f, 35.9f) : Vector3F(0, 4.6f, 18.9f), white,
                visibility * (0.4f + 0.32f * night), 2.2f, true);
    }

    const float period = large ? 1.62f : 1.45f;
    const float phase = static_cast<float>(std::fmod(pose.time + (large ? 0.23 : 0.0), period));
    const float wingPhase = std::fmod(phase + 0.5f, period); // Tracker STROBEWO offset.
    const auto pulse = [](float age) { return age >= 0 && age < 0.15f ? 1 - age / 0.15f : 0.0f; };
    const float flash = std::max(pulse(wingPhase), pulse(wingPhase - 0.22f));
    const float ground = heightAboveGround >= 0 && heightAboveGround < 0.35 ? 0.55f : 1.0f;
    const float radius = std::clamp(16.0f - distance / 2500.0f, 7.0f, 16.0f) *
        (distance >= 20 * 1852.0f ? 0.5f : 1.0f);
    addGlow(left, white, flash * ground * visibility, radius);
    addGlow(right, white, flash * ground * visibility, radius);
    const float redFlash = pulse(phase - 0.65f) * ground * visibility;
    addGlow(beacon, red, redFlash, radius * 0.75f);
    if (!large && !cirrus)
        addGlow(Vector3F(0.08f, 1.55f, -1.356f), red, redFlash, radius * 0.75f);

    const float fadeStart = (daylight > 0.5f ? 2.0f : 3.0f) * 1852;
    const float fadeEnd = (daylight > 0.5f ? 5.0f : 7.0f) * 1852;
    const float landing = smoothUnit((fadeEnd - distance) / (fadeEnd - fadeStart));
    if (landingLightsOn && landing > 0)
    {
        if (const auto lamps = landingSpotlights())
        {
            for (const auto& lamp : *lamps)
            {
                const auto toEye = (eyePosition - lamp.position.toDouble()).Unit();
                const auto facing = smoothUnit(static_cast<float>((toEye * lamp.direction.toDouble()) / 0.65));
                addBodyGlow(lamp.position, white, landing * facing, 3.0f, true);
                addBodyGlow(lamp.position, white, landing * facing * (0.55f + 0.25f * night), 9.0f, false);
            }
        }
    }

    // Retain the existing A380 lighting; the A320 pools are evaluated by the surface shaders.
    const Vector3D beam(0, -0.16 / 1.5, -1);
    const Vector3F mount(5.20f, 4.20f, -17.85f);
    const float lampForward = std::clamp(static_cast<float>(_state->asset.diameter * 0.02), 0.4f, 1.2f);
    if (large && pose.gear >= 0.98 && landing > 0)
    {
        for (float side : {-1.0f, 1.0f})
        {
            const Vector3F lamp(side * mount.x, mount.y, mount.z - lampForward);
            const auto origin = (lamp + _state->asset.alignment).toDouble();
            const auto toEye = eyePosition - origin;
            const float facing = std::clamp(float(-toEye.z / std::max(toEye.Magnitude(), 0.001) / 0.55), 0.0f, 1.0f);
            addGlow(lamp + Vector3F(0, 0, -0.25f), white, landing * facing, 2.1f, true);
            addGlow(lamp, warm, 0.55f * landing * facing, 6.0f);

            const double drop = -(beam * groundUp);
            const double sourceHeight = heightAboveGround + origin * groundUp;
            if (heightAboveGround < 0 || drop < 0.015 || sourceHeight <= 0)
                continue;
            const double range = sourceHeight / drop;
            if (range >= 1600)
                continue;
            const auto center = origin + beam * range + groundUp * 0.18;
            const auto along = (beam + groundUp * drop).Unit();
            const auto across = (along ^ groundUp).Unit();
            const double spread = std::clamp(range * 0.12, 5.0, 65.0);
            const double reach = std::clamp(range * 0.45, 12.0, 250.0);
            const float strength = 0.52f * landing * smoothUnit(1 - range / 1600) * (0.6f + 0.4f * night);
            for (const auto& corner : corners)
            {
                const auto clip = project(center + across * (spread * corner[0]) + along * (reach * corner[1]));
                positions.emplace_back(clip.x, clip.y, clip.z, clip.w);
                colors.emplace_back(warm.x, warm.y, warm.z, strength);
                uv.insert(uv.end(), {float(corner[0]), 5.0f + corner[1]});
            }
        }
    }

    if (positions.empty())
        return;
    renderer.useProgram(shader);
    renderer.bindVertex(Renderer::Vertex, 4, &positions.front().x);
    renderer.bindVertex(Renderer::Color, 4, &colors.front().x);
    renderer.bindVertex(Renderer::TexCoord, 2, uv.data());
    renderer.setUseIndex(false);
    renderer.setPrimitiveType(GL_TRIANGLES);
    renderer.setVertexCountOffset(static_cast<int>(positions.size()));
    renderer.Render();
    renderer.unBindBuffers();
}

void TrackerAircraftExterior::release()
{
    auto& state = *_state;
    state.active = nullptr;
    state.cache.clear();
    state.cache.resize(state.asset.liveries.size());
    state.textures.clear();
    state.pending = {};
}
