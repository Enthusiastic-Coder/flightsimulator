#include "stdafx.h"
#include "interfaces.h"
#include "FlightRecorder.h"
#include "ForceGenerator.h"
#include "JSONRigidBodyCollection.h"
#include "JSONRigidBody.h"
#include "WorldSystem.h"
#include "AircraftWheelStaticSupport.h"
#include "CircularRunwayRigidBody.h"
#include "CircularSurface.h"
#include "GroundExperiment.h"
#include "AirportParking.h"
#include "AudiA8RigidBody.h"
#include "BA320RigidBody.h"
#include "BA380RigidBody.h"
#include "GibraltarLayout.h"
#include "HarrierRigidBody.h"
#include "SR22RigidBody.h"

#include "MipMapTerrainMeshModelCollection.h"
#include "HeightData.h"

#include "OpenGLRenderer.h"
#include "FramePerformance.h"
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QtLogging>
#include <algorithm>
#include <cmath>
#include <limits>

#define TOWTRUCK_MASS_PROP	 7000, \
	Matrix3x3D(78523.6,      1708.93,         -28344.3, \
				1708.93,      96271.1,         3334.25, \
				-28344.3,     3334.25,         21440.1 )

#define TOWBAR_MASS_PROP	 1000, \
	Matrix3x3D(3000,      0,         0, \
	0,      3000,         0, \
	0,     0,         500)

#define HARRIER_MASS_PROP	 1000, \
	Matrix3x3D(3000,      0,         0, \
	0,      3000,         0, \
	0,     0,         500)



////////////////////////////////////////////////////////


namespace
{
constexpr double nauticalMile = 1852.0;
constexpr double ilsGlideSlopeDegrees = 3.0;

std::optional<AirportParking::Vehicle> parkingType(const JSONRigidBody& body)
{
    using Vehicle = AirportParking::Vehicle;
    if (dynamic_cast<const BAAirbus320JSONRigidBody*>(&body)) return Vehicle::A320;
    if (dynamic_cast<const BAAirbus380JSONRigidBody*>(&body)) return Vehicle::A380;
    if (dynamic_cast<const SR22RigidBody*>(&body)) return Vehicle::SR22;
    if (dynamic_cast<const HarrierJSONRigidBody*>(&body)) return Vehicle::Harrier;
    if (dynamic_cast<const AudiA8RigidBody*>(&body)) return Vehicle::AudiA8;
    return std::nullopt;
}
}

WorldSystem::WorldSystem() :
    _fLightingFraction(0.85f),
    _fLightYTanAngle(0.0f),
    _sceneryManager(this),
    _cameraProvider(ViewPosition::ViewPositionEnd-1)
{
   _cameraProvider.getCameraView(FreeLooking)->setDescription("World:FreeLooking");
   _cameraProvider.getCameraView(FreeLooking)->setFixedTrackingMode(true);

   _cameraProvider.getCameraView(Free)->setDescription("World:Free");
   _cameraProvider.getCameraView(Free)->setFixedTrackingMode(false);
   _chaseViews[0].setDescription("World:Chase");
   _chaseViews[1].setDescription("World:ChaseRotate");
   _handheldView.setDescription("World:Handheld");
   _handheldView.setFixedTrackingMode(true);

}

void WorldSystem::update( double dt )
{
    // Check key presses here?
    // -----------------------
    if( fabs(dt) <= std::numeric_limits<float>::epsilon())
        return;

    auto* focus = focusedRigidBody();
    if (!focus || focus->getState() != JSONRigidBody::STATE::PLAYBACK)
        _weather.advance(dt);
    _joystick.joyUpdate();
    _rigidBodyCollection.update( dt );

    updateCameraView();
}

bool WorldSystem::onAsyncKeyPress(IScreenMouseInfo *scrn, float dt)
{
    return _rigidBodyCollection.onAsyncKeyPress(scrn, dt);
}

bool WorldSystem::onInitialise(Airport airport)
{
    // Stage terrain before retiring the current scene so a missing tile leaves it usable.
    MipMapTerrainMeshModelCollection terrain;
    const bool loaded = airport == Airport::LXGB
        ? terrain.load("n36w006", 1024, 5) && terrain.load("n35w006", 1024, 5)
        : terrain.load("n51w001", 256, 3);
    if (!loaded)
        return false;

    unloadAirportScene();
    _TerrainCollection.swap(terrain);
    loadAirportScenery(airport);
    _rigidBodyCollection.onInitialise();
    if (!_joystickInitialised)
    {
        _joystick.joyInit(nullptr);
        _joystickInitialised = true;
    }
    return true;
}

void WorldSystem::unloadAirportScene()
{
    for (auto& runway : _runwayLights)
        runway.release();
    _runwayLights.clear();
    _runwayEndpoints.clear();
    _ilsApproaches = {};
    _TerrainCollection.clear();
    _airportSurfaceMeshes.clear();
    _runwayList.clear();
    _rigidBodyCollection.onUnInitialise();
}

void WorldSystem::resetAirportCamera()
{
    const auto* aircraft = _rigidBodyCollection.activeRigidBody();
    if (!aircraft)
        return;

    const auto position = aircraft->getGPSLocation() + Vector3F(0, 10, 100);
    for (const auto mode : {Free, FreeLooking})
    {
        auto* view = _cameraProvider.getCameraView(mode);
        view->setPosition(position);
        view->setOrientation(MathSupport<float>::MakeEulerFromLookAt(position.offSetTo(aircraft->getGPSLocation())));
        view->setZoom(1.0);
    }
    _handheldPlaced = false;
    updateCameraView();
}

WorldSystem::GroundSpawn WorldSystem::groundSpawn(const JSONRigidBody& body, Airport airport) const
{
    using Status = GroundSpawn::Status;
    const auto vehicle = parkingType(body);
    if (!vehicle)
        return {};

    const auto stand = std::find_if(AirportParking::stands.begin(), AirportParking::stands.end(),
        [&](const auto& entry) { return entry.airport == airport && entry.vehicle == *vehicle; });
    if (stand == AirportParking::stands.end())
        return {Status::Unavailable};

    GroundSpawn spawn{Status::Unavailable, AirportParking::location(*stand)};
    const auto& layout = AirportParking::layout(airport);
    spawn.attitude.y = std::fmod(layout.runwayHeading + stand->headingOffset + 360.0, 360.0);
    HeightData surface;
    if (!_TerrainCollection.getHeightFromPosition(spawn.position, surface))
        return spawn;
    spawn.position._height -= surface.Height();

    const auto footprint = AirportParking::footprints[static_cast<std::size_t>(*vehicle)];
    const auto occupiesStand = [&](const JSONRigidBody* other) {
        if (other == &body)
            return false;
        const auto offset = spawn.position.offSetTo(other->getGPSLocation());
        double radius = 4.0, low = -2.0, high = 4.0;
        if (const auto type = parkingType(*other))
        {
            const auto bounds = AirportParking::footprints[static_cast<std::size_t>(*type)];
            radius = bounds.radius();
            low = -3.0;
            high = bounds.height;
        }
        else if (const auto bounds = other->renderBounds())
        {
            const auto minimum = bounds->getMin();
            const auto maximum = bounds->getMax();
            if (*vehicle==AirportParking::Vehicle::Harrier && dynamic_cast<const CircularRunwayRigidBody*>(other))
            {
                // A circle enclosing the entire runway's box reaches well
                // beyond its mesh. Reject that false overlap before testing
                // terrain support. Keep the real runway envelope reserved.
                const auto point=other->toLocalFrame(spawn.position.position()-other->position());
                const double margin=footprint.radius()+5.;
                if (point.x<minimum.x-margin || point.x>maximum.x+margin ||
                    point.z<minimum.z-margin || point.z>maximum.z+margin)
                    return false;
            }
            radius = std::hypot(std::max(std::abs(minimum.x), std::abs(maximum.x)),
                                std::max(std::abs(minimum.z), std::abs(maximum.z)));
            low = minimum.y;
            high = maximum.y;
        }
        constexpr double standClearance = 5.0;
        return offset.MagnitudeXZ() < footprint.radius() + radius + standClearance &&
            offset.y + low < footprint.height + standClearance && offset.y + high > -standClearance;
    };
    const auto& vehicles = _rigidBodyCollection.replayVehicles();
    const auto& structures = _rigidBodyCollection.staticBodies();
    const auto vehicleBlocker=std::find_if(vehicles.begin(),vehicles.end(),occupiesStand);
    const auto sceneryBlocker=std::find_if(structures.begin(),structures.end(),occupiesStand);
    if (vehicleBlocker!=vehicles.end() || sceneryBlocker!=structures.end())
    {
        spawn.status = Status::Occupied;
        spawn.blockingObject=(vehicleBlocker!=vehicles.end()?*vehicleBlocker:*sceneryBlocker)->getID();
        return spawn;
    }

    std::vector<WheelSpringForceGenerator*> wheels;
    for (const auto& entry : body._force_generator_map)
        if (auto* wheel = dynamic_cast<WheelSpringForceGenerator*>(entry.second))
            wheels.push_back(wheel);
    const auto mode = *vehicle == AirportParking::Vehicle::Harrier
        ? AircraftWheel::StaticSupportMode::UnilateralGeometry
        : dynamic_cast<const BAAirbus380JSONRigidBody*>(&body)
            ? AircraftWheel::StaticSupportMode::AuthoredGeometry : AircraftWheel::StaticSupportMode::NominalTravel;
    const auto support = AircraftWheel::staticSupport(wheels, body.cg(), body.getMass() * 9.80665, mode);
    const bool calibrated = !wheels.empty() && wheels.front()->spring().usesAircraftWheelContact();
    std::vector<Vector3D> wheelContacts;
    for (std::size_t i = 0; i < wheels.size(); ++i)
        wheelContacts.push_back(support.empty()
            ? wheels[i]->spring().equilibriumContactPosition(wheels[i]->getContactPoint()) : support[i].point);
    if (wheelContacts.size() < 3)
        return spawn;

    // Fit the existing gear to the terrain in the parking heading frame. X and
    // Z are horizontal wheel positions and Y is the required vertical correction.
    const auto heading = MathSupport<double>::MakeQHeading(spawn.attitude.y);
    std::vector<Vector3D> samples(wheelContacts.size());
    constexpr int fitIterations = 4;
    for (int iteration = 0; iteration <= fitIterations; ++iteration)
    {
        const auto rotation = MathSupport<double>::MakeQOrientation(spawn.attitude);
        const auto gpsRotation = spawn.position.makeQOrientation();
        Vector3D mean;
        double highestCorrection = -std::numeric_limits<double>::infinity();
        double lowestCorrection = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < wheelContacts.size(); ++i)
        {
            const auto offset = QVRotate(rotation, wheelContacts[i] - body.cg()) + body.cg();
            const GPSLocation contact(spawn.position.position() + QVRotate(gpsRotation, offset));
            if (!_TerrainCollection.getHeightFromPosition(contact, surface) || !std::isfinite(surface.Height()))
                return spawn;
            const auto local = QVRotate(~heading, offset);
            samples[i] = Vector3D(local.x, -surface.Height() -
                (calibrated ? AircraftWheel::legacyHeightBias : 0), local.z);
            highestCorrection = std::max(highestCorrection, samples[i].y);
            lowestCorrection = std::min(lowestCorrection, samples[i].y);
            mean += samples[i];
        }
        if (iteration == fitIterations)
        {
            // Let the existing suspension settle the small residual after the
            // fit. Refuse steps or slopes that cannot support this parked pose.
            if (highestCorrection - lowestCorrection > 0.15 ||
                std::abs(spawn.attitude.x) > 12.0 || std::abs(spawn.attitude.z) > 12.0)
                return spawn;
            spawn.position._height += static_cast<float>(
                calibrated ? 0.5 * (highestCorrection + lowestCorrection) : highestCorrection);
            spawn.status = Status::Ready;
            return spawn;
        }

        mean /= static_cast<double>(samples.size());
        double xx = 0, zz = 0, xz = 0, xy = 0, zy = 0;
        for (const auto& sample : samples)
        {
            const auto d = sample - mean;
            xx += d.x * d.x;
            zz += d.z * d.z;
            xz += d.x * d.z;
            xy += d.x * d.y;
            zy += d.z * d.y;
        }
        const double determinant = xx * zz - xz * xz;
        if (determinant <= 1e-8)
            return spawn;
        const auto roll = std::atan((xy * zz - zy * xz) / determinant);
        const auto pitch = std::atan((zy * xx - xy * xz) / determinant);
        spawn.attitude.z -= RadiansToDegrees(roll);
        spawn.attitude.x += RadiansToDegrees(pitch);
        spawn.position._height += static_cast<float>(mean.y);
    }
    return spawn;
}

void WorldSystem::applyGroundSpawn(JSONRigidBody& body, const GroundSpawn& spawn)
{
    if (spawn.status != GroundSpawn::Status::Ready)
        return;
    body.reset();
    body.setPower(0.0f);
    body.setWorldFrame();
    body.setForce({});
    body.setTorque({});
    body.setPosition(spawn.position);
    body.setEuler(spawn.attitude);
    body.setVelocity(0, 0, 0);
    body.setAngularVelocity(0, 0, 0);
    body.GSRigidBody::update(0.0);
}

void WorldSystem::spawnAirportVehicles(Airport airport)
{
    for (auto* body : _rigidBodyCollection.replayVehicles())
    {
        const auto spawn = groundSpawn(*body, airport);
        if (spawn.status == GroundSpawn::Status::Ready)
            applyGroundSpawn(*body, spawn);
        else if (spawn.status != GroundSpawn::Status::Unsupported)
        {
            qWarning("Could not place %s at its airport stand", body->getID().c_str());
            body->setShowState(false);
        }
    }
}

bool WorldSystem::onSyncKeyPress()
{
    return _rigidBodyCollection.onSyncKeyPress();
}

bool WorldSystem::rigidBodyToggleUsingMouse()
{
    return _rigidBodyCollection.toggleUsingMouse();
}

bool WorldSystem::onMouseMove( int x, int y)
{
    return _rigidBodyCollection.onMouseMove( x, y );
}

bool WorldSystem::onMouseWheel( int wheelDelta)
{
    return _rigidBodyCollection.onMouseWheel( wheelDelta );
}

WorldSystem::ReplayCameraState WorldSystem::captureReplayCamera(JSONRigidBody& body) const
{
    return {_cameraMode, _cameraProvider, _chaseViews, _handheldView, _handheldPlaced, *body.getCameraProvider()};
}

void WorldSystem::restoreReplayCamera(JSONRigidBody& body, const ReplayCameraState& snapshot)
{
    _cameraMode = snapshot.mode;
    _cameraProvider = snapshot.worldViews;
    _chaseViews = snapshot.chaseViews;
    _handheldView = snapshot.handheld;
    _handheldPlaced = snapshot.handheldPlaced;
    *body.getCameraProvider() = snapshot.attachments;
}

void WorldSystem::selectCamera(CameraMode mode)
{
    _cameraMode = mode;
    updateCameraView();
}

bool WorldSystem::nextView()
{
    _cameraMode = static_cast<CameraMode>((curViewIdx() + 1) % static_cast<int>(CameraMode::Count));
    updateCameraView();
    return true;
}

bool WorldSystem::prevView()
{
    const int count = static_cast<int>(CameraMode::Count);
    _cameraMode = static_cast<CameraMode>((curViewIdx() + count - 1) % count);
    updateCameraView();
    return true;
}

int WorldSystem::curViewIdx() const
{
    return static_cast<int>(_cameraMode);
}

bool WorldSystem::isCockpitCamera() const
{
    const auto* body = focusedRigidBody();
    return body && isCockpitCamera(_cameraMode, *body);
}

bool WorldSystem::isCockpitCamera(CameraMode mode, const JSONRigidBody& body)
{
    return mode == CameraMode::Cockpit ||
        (mode == CameraMode::Passenger && dynamic_cast<const BAAirbus320JSONRigidBody*>(&body));
}

WorldSystem::CameraMode WorldSystem::cameraModeFromSettings(int saved, CameraMode fallback)
{
    // ID 8 was the additional split cockpit. ID 2 is now the same panel layout.
    if (saved == 8)
        return CameraMode::Cockpit;
    return saved >= 0 && saved < static_cast<int>(CameraMode::Count) ? static_cast<CameraMode>(saved) : fallback;
}

bool WorldSystem::isHandheldCamera() const
{
    return _cameraMode == CameraMode::Handheld;
}

bool WorldSystem::isChaseCamera() const
{
    return _cameraMode == CameraMode::Chase || _cameraMode == CameraMode::ChaseRotate;
}

void WorldSystem::incrChaseAngle(float diff)
{
    if (isChaseCamera())
        _chaseAngle = std::remainder(_chaseAngle + diff, 360.0);
}

void WorldSystem::incrChaseDistance(float diff)
{
    if (isChaseCamera())
        _chaseDistance = std::max(1.0, _chaseDistance + diff);
}

void WorldSystem::incrChaseHeight(float diff)
{
    if (isChaseCamera())
        _chaseHeight += diff;
}

void WorldSystem::updateCameraView()
{
    auto* body = focusedRigidBody();
    if (body && _cameraMode >= CameraMode::Cockpit && _cameraMode <= CameraMode::Gear)
    {
        const int offset = curViewIdx() - static_cast<int>(CameraMode::Cockpit);
        body->selectCameraAttachment(static_cast<JSONRigidBody::ViewPosition>(JSONRigidBody::CockpitForwards + offset));
        body->updateCameraView();
        return;
    }

    if (isHandheldCamera() && !_handheldPlaced)
    {
        const auto* station = _cameraProvider.getCameraView(FreeLooking);
        _handheldView.setPosition(station->getPosition());
        _handheldView.setOrientation(station->getOrientation());
        _handheldView.setZoom(station->getZoom());
        _handheldPlaced = true;
    }

    auto* view = getCameraView();
    if (body && isChaseCamera())
    {
        const double heading = (_cameraMode == CameraMode::Chase ? body->getEuler().y : 0.0) - _chaseAngle;
        const auto offset = QVRotate(MathSupport<double>::MakeQOrientation(0, heading, 0),
                                     Vector3D(0, _chaseHeight, _chaseDistance));
        view->setPosition(body->getGPSLocation() + offset);
        view->setYOrientation(static_cast<float>(heading));
        view->setSmoothMode(false);
        return;
    }

    view->setSmoothMode(true);
    if (body && (_cameraMode == CameraMode::FreeLooking || isHandheldCamera()))
    {
        const auto lookAt = view->getPosition().offSetTo(body->getGPSLocation());
        if (lookAt.MagnitudeXZ() > 0.1f)
            view->setOrientation(MathSupport<float>::MakeEulerFromLookAt(lookAt));
        else if (std::abs(lookAt.y) > 0.1f)
            view->setOrientation(Vector3F(lookAt.y > 0 ? -90.0f : 90.0f, view->getOrientation().y, 0));

        if (_cameraMode == CameraMode::FreeLooking)
            _cameraProvider.getCameraView(Free)->setPosition(view->getPosition());
    }
    else if (_cameraMode == CameraMode::Free)
        _cameraProvider.getCameraView(FreeLooking)->setPosition(view->getPosition());
}

CameraView* WorldSystem::getCameraView()
{
    if (auto* body = focusedRigidBody())
    {
        if (_cameraMode >= CameraMode::Cockpit && _cameraMode <= CameraMode::Gear)
            return body->getCameraView();
        if (isChaseCamera())
            return &_chaseViews[_cameraMode == CameraMode::ChaseRotate];
    }
    if (isHandheldCamera())
        return &_handheldView;
    return _cameraProvider.getCameraView(_cameraMode == CameraMode::FreeLooking ? FreeLooking : Free);
}

std::string WorldSystem::getCameraDescription() const
{
    return const_cast<WorldSystem*>(this)->getCameraView()->getDescription();
}

void WorldSystem::setLightDirection(float pitch, float hdg)
{
    QuarternionF qF = MathSupport<float>::MakeQOrientation(Vector3F(pitch, hdg, 0));
    setLightDirection(QVRotate(qF, Vector3F(0, 0, -1)));
}

void WorldSystem::setLightDirection(const Vector3F& direction)
{
    _fLightDirection = direction;
    _eyeLightDirection = OpenGLPipeline::Get(0).GetNormal() * _fLightDirection;
    _fLightYTanAngle = sqrt(_eyeLightDirection.x *_eyeLightDirection.x +
                            _eyeLightDirection.z * _eyeLightDirection.z) / std::max(1e-5f, std::abs(_eyeLightDirection.y));
}

Vector3F WorldSystem::getLightDirection()
{
    return _fLightDirection;
}

Vector3F WorldSystem::getEyeLightDirection()
{
    return _eyeLightDirection;
}

void WorldSystem::loadHeathrowSurfaces(const GPSLocation& origin, float heading)
{
    QFile file(QStringLiteral("Scenery/Heathrow.json"));
    if (!file.open(QIODevice::ReadOnly))
    {
        qWarning("Could not open Heathrow scenery layout");
        return;
    }

    const auto layout = QJsonDocument::fromJson(file.readAll()).object();
    const auto bounds = layout.value(QStringLiteral("bounds")).toArray();
    if (bounds.size() != 4 || std::any_of(bounds.begin(), bounds.end(),
        [](const QJsonValue& value) { return !value.isDouble(); }))
    {
        qWarning("Invalid Heathrow scenery bounds");
        return;
    }

    const float westMin = bounds[0].toDouble();
    const float southMin = bounds[1].toDouble();
    const float length = bounds[2].toDouble() - westMin;
    const float width = bounds[3].toDouble() - southMin;
    if (length <= 0 || length > 5000 || width <= 0 || width > 3000)
    {
        qWarning("Invalid Heathrow scenery dimensions");
        return;
    }

    const auto rotation = MathSupport<float>::MakeQHeading(heading);
    const auto point = [&](float west, float south)
    {
        return QVRotate(rotation, Vector3F(-south, 0, -west));
    };
    const GPSLocation groundOrigin = origin + point(westMin, southMin + width);
    _TerrainCollection[0]->setGroundDetail("Textures/heathrow_ground.png", groundOrigin,
        origin + point(westMin, southMin), origin + point(westMin + length, southMin + width));

    auto taxiways = std::make_unique<TaxiwayMeshModel>();
    const auto routes = layout.value(QStringLiteral("routes")).toArray();
    for (const auto& route : routes)
    {
        std::vector<Vector3F> waypoints;
        for (const auto& entry : route.toArray())
        {
            const auto position = entry.toArray();
            if (position.size() != 2 || !position[0].isDouble() || !position[1].isDouble())
                continue;
            const float west = position[0].toDouble();
            const float south = position[1].toDouble();
            if (west < westMin || west > westMin + length || south < southMin || south > southMin + width)
                continue;
            const auto waypoint = point(west, south);
            if (waypoints.empty() || (waypoint - waypoints.back()).MagnitudeXZ() > 1.0f)
                waypoints.push_back(waypoint);
        }
        if (waypoints.size() < 2)
            continue;

        std::vector<Vector3F> centreline{waypoints.front()};
        const auto addStraight = [&](const Vector3F& end)
        {
            const auto start = centreline.back();
            const auto delta = end - start;
            const int steps = static_cast<int>(std::ceil(delta.MagnitudeXZ() / 12.0f));
            for (int step = 1; step <= steps; ++step)
                centreline.push_back(start + delta * (static_cast<float>(step) / steps));
        };
        for (std::size_t i = 1; i + 1 < waypoints.size(); ++i)
        {
            const auto& corner = waypoints[i];
            const auto incoming = waypoints[i - 1] - corner;
            const auto outgoing = waypoints[i + 1] - corner;
            const float cutback = std::min({55.0f, 0.35f * incoming.MagnitudeXZ(), 0.35f * outgoing.MagnitudeXZ()});
            const auto entry = corner + incoming.Unit() * cutback;
            const auto exit = corner + outgoing.Unit() * cutback;
            addStraight(entry);
            for (int step = 1; step <= 10; ++step)
            {
                const float t = step / 10.0f;
                const float u = 1.0f - t;
                centreline.push_back(entry * (u * u) + corner * (2 * u * t) + exit * (t * t));
            }
        }
        addStraight(waypoints.back());
        taxiways->addRoute(centreline, 28.0f);
    }
    if (taxiways->size() > 0)
    {
        _TerrainCollection[0]->attachModel(*taxiways, origin, 0.075f);
        _airportSurfaceMeshes.push_back(std::move(taxiways));
    }
}

void WorldSystem::loadAirportScenery(Airport airport)
{
    if (airport == Airport::EGLL)
    {
        constexpr float fRunwayMaxDiff = 20.0f;
        // Runway dimensions and eastern threshold positions from UK AIP EGLL AD 2.12.
        constexpr float runwayWidth = 50.0f;
        const auto addHeathrowRunway = [&](GPSLocation eastThreshold, float heading, float length,
                                          float westThresholdDisplacement, const char* texture,
                                          IlsRunway westbound, IlsRunway eastbound,
                                          double westboundDatum, double eastboundDatum)
        {
            auto obj = std::make_unique<RunwayMeshObject>();
            const auto rotation = MathSupport<float>::MakeQHeading(heading);
            obj->location = eastThreshold + QVRotate(rotation, Vector3F(-runwayWidth / 2, 0, 0));
            obj->meshModel.setTextureName(texture, GL_LINEAR_MIPMAP_LINEAR);
            obj->meshModel.Build(heading, runwayWidth, length, fRunwayMaxDiff, true);
            _runwayList.push_back(std::move(obj));
            _runwayLights.emplace_back(*_TerrainCollection[0], eastThreshold, heading, length, westThresholdDisplacement,
                                       ilsGlideSlopeDegrees, westboundDatum, eastboundDatum);
            const auto westEnd = eastThreshold + QVRotate(rotation, Vector3F(0, 0, -length));
            const auto westThreshold = eastThreshold +
                QVRotate(rotation, Vector3F(0, 0, -(length - westThresholdDisplacement)));
            _runwayEndpoints.emplace_back(eastThreshold, westEnd);
            const auto atSurface = [&](const GPSLocation& threshold) {
                return threshold + _TerrainCollection[0]->surfaceElevation(threshold);
            };
            _ilsApproaches[static_cast<int>(westbound)] = IlsApproach{atSurface(eastThreshold), westEnd, westboundDatum, ilsGlideSlopeDegrees};
            _ilsApproaches[static_cast<int>(eastbound)] = IlsApproach{atSurface(westThreshold), eastThreshold, eastboundDatum, ilsGlideSlopeDegrees};
        };

        const GPSLocation northThreshold(AirportParking::heathrow.latitude, AirportParking::heathrow.longitude);
        const GPSLocation southThreshold(51.464950, -0.434100);
        // ILS reference datum heights in metres from the NATS Heathrow precision approach terrain charts.
        addHeathrowRunway(northThreshold, AirportParking::heathrow.runwayHeading, 3901, 309, "heathrow_09l_27r.png",
                          IlsRunway::R27R, IlsRunway::R09L, 18.3, 15.5);
        addHeathrowRunway(southThreshold, -90.28f, 3658, 308, "heathrow_09r_27l.png",
                          IlsRunway::R27L, IlsRunway::R09R, 17.1, 15.8);
        loadHeathrowSurfaces(northThreshold, AirportParking::heathrow.runwayHeading);

        // Simplified terminal-side parallels and exits, measured from each eastern threshold.
        const auto addHeathrowTaxiways = [&](GPSLocation threshold, float heading, float length, float offset)
        {
            constexpr float taxiwayWidth = 29.0f;
            const auto rotation = MathSupport<float>::MakeQHeading(heading);
            const auto point = [&](float lateral, float along)
            {
                return QVRotate(rotation, Vector3F(lateral, 0, -along));
            };
            const auto attach = [&](std::unique_ptr<TaxiwayMeshModel> mesh, float terrainOffset)
            {
                _TerrainCollection[0]->attachModel(*mesh, threshold, terrainOffset);
                _airportSurfaceMeshes.push_back(std::move(mesh));
            };

            auto parallel = std::make_unique<TaxiwayMeshModel>();
            std::vector<Vector3F> centreline;
            for (float along = 20.0f; along < length - 20.0f; along += 15.0f)
                centreline.push_back(point(offset, along));
            centreline.push_back(point(offset, length - 20.0f));
            parallel->addRoute(centreline, taxiwayWidth);
            attach(std::move(parallel), 0.08f);

            auto exits = std::make_unique<TaxiwayMeshModel>();
            const float side = offset < 0 ? -1.0f : 1.0f;
            const auto addExit = [&](float along, float sweep)
            {
                const auto start = point(side * (runwayWidth / 2 - 3.0f), along);
                const auto firstControl = point(side * 67.0f, along + sweep * 0.28f);
                const auto secondControl = point(offset, along + sweep * 0.65f);
                const auto end = point(offset, along + sweep);
                std::vector<Vector3F> curve;
                for (int i = 0; i <= 20; ++i)
                {
                    const float t = i / 20.0f;
                    const float u = 1.0f - t;
                    curve.push_back(start * (u * u * u) + firstControl * (3 * u * u * t) +
                                    secondControl * (3 * u * t * t) + end * (t * t * t));
                }
                exits->addRoute(curve, taxiwayWidth);
            };

            addExit(75, 70);
            addExit(length * 0.25f, 125);
            addExit(length * 0.49f, -125);
            addExit(length * 0.72f, 125);
            addExit(length - 75.0f, -70);
            attach(std::move(exits), 0.06f);
        };

        addHeathrowTaxiways(northThreshold, AirportParking::heathrow.runwayHeading, 3901, -142.0f);
        addHeathrowTaxiways(southThreshold, -90.28f, 3658, 125.0f);

    }
    else
    {
        using namespace GibraltarLayout;
        const GPSLocation origin(eastLat, eastLon);
        const auto rotation = MathSupport<float>::MakeQHeading(heading);
        const auto point = [&](float lateral, float along) {
            return QVRotate(rotation, Vector3F(lateral, 0, -along));
        };
        auto runway = std::make_unique<RunwayMeshObject>();
        runway->location = origin + point(-width / 2, 0);
        runway->meshModel.setTextureName("gibraltar_09_27.png", GL_LINEAR_MIPMAP_LINEAR);
        runway->meshModel.Build(heading, width, length, 10.f, true);
        _runwayList.push_back(std::move(runway));
        _runwayEndpoints.emplace_back(origin, origin + point(0, length));
        _runwayLights.emplace_back(*_TerrainCollection[0], origin);

        const auto apron = [&](float x, float along, float w, float l) {
            auto mesh = std::make_unique<SimpleRunwayMeshModel>();
            mesh->setTextureName("gibraltar_apron.png", GL_LINEAR_MIPMAP_LINEAR);
            mesh->setTextureMag(w / 12.f, l / 12.f);
            mesh->Build(heading, w, l, 10.f, true);
            _TerrainCollection[0]->attachModel(*mesh, origin + point(x, along), .04f);
            _airportSurfaceMeshes.push_back(std::move(mesh));
        };
        // Provisional apron footprints pending aerial/terrain check.
        apron(75, 300, 55, 380); // north/civil
        apron(-115, 765, 48, 220); // south
        auto taxi = std::make_unique<TaxiwayMeshModel>();
        for (const auto& route : routes) {
            std::vector<Vector3F> centreline;
            centreline.push_back(point(route.points.front().lateral, route.points.front().along));
            for (std::size_t i = 1; i < route.points.size(); ++i) {
                const auto a = route.points[i-1], b = route.points[i];
                const auto dx = b.lateral-a.lateral, ds = b.along-a.along;
                const int steps = std::max(1, static_cast<int>(std::ceil(std::hypot(dx, ds) / 10.f)));
                for (int j = 1; j <= steps; ++j) {
                    const float f = static_cast<float>(j) / steps;
                    centreline.push_back(point(a.lateral + f*dx, a.along + f*ds));
                }
            }
            taxi->addRoute(centreline, 19.f);
        }
        _TerrainCollection[0]->attachModel(*taxi, origin, .07f);
        _airportSurfaceMeshes.push_back(std::move(taxi));
        // Synthetic simulator-only ILS, using the same thresholds and PAPI
        // geometry as Gibraltar's existing scenery (not a published ILS).
        const auto east = origin + point(0, eastThreshold);
        const auto west = origin + point(0, westThreshold);
        _ilsApproaches[static_cast<int>(IlsRunway::R27)] = IlsApproach{
            east + _TerrainCollection[0]->surfaceElevation(east),
            origin + point(0, length), meht, glideSlope};
        _ilsApproaches[static_cast<int>(IlsRunway::R09)] = IlsApproach{
            west + _TerrainCollection[0]->surfaceElevation(west),
            origin, meht, glideSlope};
    }

    for (auto& it : _runwayList)
		_TerrainCollection[0]->attachModel(it->meshModel, it->location, 0.1f);

	_TerrainCollection.BuildVertexBuffers();
}

double WorldSystem::GetGravityFromPosition(const GPSLocation& location)
{
	return GetGravityFromPosition(location.position());
}

double WorldSystem::GetGravityFromPosition(const Vector3D& location)
{
	return 9.80665;
}

bool WorldSystem::groundEffectSurface(const GPSLocation& position, HeightData& data) const
{
    // Terrain only. The general height query also supplies a sea-level
    // fallback and moving scenery. Neither establishes a calibrated surface.
    return _TerrainCollection.getHeightFromPosition(position,data) && std::isfinite(data.Height()) &&
        position._height-data.Height()-AircraftWheel::legacyHeightBias>.5;
}

bool WorldSystem::getHeightFromPosition(const GPSLocation& position, HeightData& heightData) const
{
    if (auto* probe=GroundExperiment::driver; probe && probe->plane) {
        auto p=CircularSurface::local(position)-CircularSurface::start(6);
        const auto n=Vector3D(-probe->dx,1,-probe->dz).Unit();
        const auto local=QVRotate(~position.makeQOrientation(),QVRotate(CircularSurface::origin().makeQOrientation(),n));
        heightData.setData(float(p*n),CircularSurface::contactFrame(local));
        return true;
    }
	std::vector<HeightData> planes;

	if (_TerrainCollection.getHeightFromPosition(position, heightData))
		planes.push_back(heightData);

	if (_rigidBodyCollection.getHeightFromPosition(position, heightData))
		planes.push_back(heightData);

	if (_sceneryManager.getHeightFromPosition(position, heightData))
		planes.push_back(heightData);

	size_t idx = GetHeightIndexFromPlanes(planes);

	if (idx == -1)
		heightData.setData(position._height);
	else
		heightData = planes[idx];

	return true;
}

void WorldSystem::loadBodyRecorderedData()
{
	_rigidBodyCollection.loadBodyRecorderedData();
}

void WorldSystem::persistReadState(FILE* fPersistFile)
{
	fread(&_fLightingFraction, sizeof(_fLightingFraction), 1, fPersistFile);
	_rigidBodyCollection.persistReadState(fPersistFile);
    _cameraProvider.persistReadState(fPersistFile);
}

void WorldSystem::persistWriteState(FILE* fPersistFile)
{
	fwrite(&_fLightingFraction, sizeof(_fLightingFraction), 1, fPersistFile);
	_rigidBodyCollection.persistWriteState(fPersistFile);
    _cameraProvider.persistWriteState(fPersistFile);
}

void WorldSystem::persistReadState(const QJsonObject& doc)
{
    _fLightingFraction = doc.value(QStringLiteral("LightingFraction")).toDouble(_fLightingFraction);
    _rigidBodyCollection.persistReadState(doc);
    _cameraProvider.persistReadState(doc);
    for (auto& view : _chaseViews)
        view.persistReadState(doc);
    _handheldPlaced = doc.value(QStringLiteral("cameraView")).toObject().contains(QStringLiteral("World:Handheld"));
    if (_handheldPlaced)
        _handheldView.persistReadState(doc);
    const auto camera = doc.value(QStringLiteral("ActiveCamera")).toObject();
    _cameraMode = cameraModeFromSettings(camera.value(QStringLiteral("Mode")).toInt(curViewIdx()), _cameraMode);
    _chaseAngle = camera.value(QStringLiteral("ChaseAngle")).toDouble(_chaseAngle);
    _chaseHeight = camera.value(QStringLiteral("ChaseHeight")).toDouble(_chaseHeight);
    _chaseDistance = std::max(1.0, camera.value(QStringLiteral("ChaseDistance")).toDouble(_chaseDistance));
}

void WorldSystem::persistWriteState(QJsonObject& doc)
{
    doc.insert(QStringLiteral("LightingFraction"), _fLightingFraction);
    _rigidBodyCollection.persistWriteState(doc);
    _cameraProvider.persistWriteState(doc);
    for (auto& view : _chaseViews)
        view.persistWriteState(doc);
    if (_handheldPlaced)
        _handheldView.persistWriteState(doc);
    doc.insert(QStringLiteral("ActiveCamera"), QJsonObject{
        {QStringLiteral("Mode"), curViewIdx()},
        {QStringLiteral("ChaseAngle"), _chaseAngle},
        {QStringLiteral("ChaseHeight"), _chaseHeight},
        {QStringLiteral("ChaseDistance"), _chaseDistance}
    });
}

JSONRigidBody *WorldSystem::focusedRigidBody()
{
    return _rigidBodyCollection.focusedRigidBody();
}

void WorldSystem::prevFocusedRigidBody()
{
    _rigidBodyCollection.prevFocusedRigidBody();
    updateCameraView();
}

void WorldSystem::nextFocusedRigidBody()
{
    _rigidBodyCollection.nextFocusedRigidBody();
    updateCameraView();
}

void WorldSystem::setLightFraction(float f)
{
    _fLightingFraction = f;
}

void WorldSystem::incrLightFraction(float incr)
{
    _fLightingFraction += incr;

    if( _fLightingFraction < 0.05f )
        _fLightingFraction = 0.05f;

    if( _fLightingFraction > 0.99f )
        _fLightingFraction = 0.99f;
}

float WorldSystem::getLightFraction()
{
	return _fLightingFraction;
}

float WorldSystem::getLightTanAngle()
{
	return _fLightYTanAngle;
}

bool WorldSystem::isUsingMouse()
{
	if (focusedRigidBody() == nullptr)
		return false;

	return focusedRigidBody()->isUsingMouse();
}

void WorldSystem::RenderTerrain(Renderer* r, bool bLand, bool bReflection, unsigned int shadowMapCount, GPSLocation cameraPos)
{
    {
        FramePerformance::Scope timing(r->performance(), bLand ? FramePerformance::Terrain : FramePerformance::Ocean);
        _TerrainCollection.Render(r, bLand, bReflection, shadowMapCount, cameraPos);
    }

	if(bLand)	
    {
        FramePerformance::Scope timing(r->performance(), FramePerformance::Pavement);
        glEnable(GL_BLEND);
        _TerrainCollection.RenderChildren(r, shadowMapCount, cameraPos);
        glDisable(GL_BLEND);
    }
}

void WorldSystem::RenderModels(Renderer* r, bool bReflection, unsigned int shadowMapCount, double dt,
                              const JSONRigidBody* cockpitAircraft, bool profileMainPass)
{
    r->fLightingFraction = _fLightingFraction;

    _rigidBodyCollection.Render(r, bReflection, shadowMapCount, dt, cockpitAircraft, profileMainPass);
}

void WorldSystem::RenderModelForceGenerators(Renderer* r)
{
    _rigidBodyCollection.RenderForceGenerators( r);
}

void WorldSystem::renderRunwayLights(Renderer& renderer, const GPSLocation& camera, std::int64_t elapsedMs, float daylight) const
{
    for (const auto& lights : _runwayLights)
        lights.render(renderer, camera, elapsedMs, daylight);
}

const std::vector<std::pair<GPSLocation, GPSLocation>>& WorldSystem::runwayEndpoints() const
{
    return _runwayEndpoints;
}

IlsGuidance WorldSystem::ilsGuidance(IlsRunway runway, const GPSLocation& aircraft,
                                    const Vector3D& groundVelocity) const
{
    IlsGuidance guidance;
    guidance.runway = runway;
    if (!hasIlsApproach(runway))
        return guidance;
    const auto& approach = _ilsApproaches[static_cast<int>(runway)];

    const double thresholdDistance = approach->threshold.distanceTo(aircraft);
    if (!std::isfinite(thresholdDistance))
        return guidance;
    guidance.thresholdDistanceTenthsNm = static_cast<int>(std::lround(thresholdDistance * 10.0 / nauticalMile));

    const auto runwayAxis = approach->threshold.offSetTo(approach->farEnd);
    const auto offset = approach->threshold.offSetTo(aircraft);
    const double runwayLength = std::hypot(runwayAxis.x, runwayAxis.z);
    const double distance = -(runwayAxis.x * offset.x + runwayAxis.z * offset.z) / runwayLength;
    const double right = (-runwayAxis.z * offset.x + runwayAxis.x * offset.z) / runwayLength;
    const double localizerRange = distance + runwayLength;
    if (thresholdDistance <= 18.0 * nauticalMile && localizerRange > 0.0 &&
        RadiansToDegrees(std::atan2(std::abs(right), localizerRange)) <= 35.0)
    {
        // Standard 700 ft total threshold course width, with two dots to full deflection.
        constexpr double halfCourseWidthMetres = 350.0 * 0.3048;
        const double fullScaleAngle = std::atan2(halfCourseWidthMetres, runwayLength);
        const double localizerAngle = std::atan2(-right, localizerRange);
        guidance.localizerDots = 2.0 * localizerAngle / fullScaleAngle;
    }

    // Project the beam through the runway's reference datum over the threshold.
    constexpr double glideSlopeDegreesPerDot = 0.35; // Two dots span 0.7 degrees on either side.
    const double slope = std::tan(DegreesToRadians(approach->glideSlopeDegrees));
    const double originOffset = approach->referenceDatumMetres / slope;
    const double glideSlopeRange = distance + originOffset;
    if (std::hypot(glideSlopeRange, right) <= 10.0 * nauticalMile && glideSlopeRange > 0.0 &&
        RadiansToDegrees(std::atan2(std::abs(right), glideSlopeRange)) <= 8.0 && std::isfinite(offset.y))
    {
        const double elevationAngle = RadiansToDegrees(std::atan2(offset.y, glideSlopeRange));
        guidance.glideSlopeDots = (approach->glideSlopeDegrees - elevationAngle) / glideSlopeDegreesPerDot;
    }

    // Guide the aircraft's ground track and descent rate toward the beam.
    // Leave raw deviations available even when the aircraft is stationary or outbound.
    const double east = runwayAxis.x / runwayLength;
    const double north = -runwayAxis.z / runwayLength;
    const double alongSpeed = east * groundVelocity.x - north * groundVelocity.z;
    const double rightSpeed = north * groundVelocity.x + east * groundVelocity.z;
    const double groundSpeed = std::hypot(alongSpeed, rightSpeed);
    if (!(alongSpeed > 0.0 && groundSpeed >= 25.0 && distance > 0.0))
        return guidance;

    if (guidance.localizerDots)
    {
        constexpr double lateralLookaheadSeconds = 18.0;
        const double intercept = std::clamp(RadiansToDegrees(std::atan2(-right, groundSpeed * lateralLookaheadSeconds)),
                                            -25.0, 25.0);
        const double trackError = RadiansToDegrees(std::atan2(rightSpeed, alongSpeed));
        guidance.targetBankDegrees = std::clamp(0.9 * (intercept - trackError), -25.0, 25.0);
    }
    if (guidance.glideSlopeDots && std::isfinite(groundVelocity.y))
    {
        constexpr double verticalLookaheadSeconds = 12.0;
        const double heightError = glideSlopeRange * slope - offset.y;
        const double targetClimbRate = -alongSpeed * slope + heightError / verticalLookaheadSeconds;
        const double targetPath = std::clamp(RadiansToDegrees(std::atan2(targetClimbRate, groundSpeed)), -6.0, 2.0);
        const double actualPath = RadiansToDegrees(std::atan2(groundVelocity.y, groundSpeed));
        guidance.pitchCorrectionDegrees = targetPath - actualPath;
    }
    return guidance;
}

bool WorldSystem::hasIlsApproach(IlsRunway runway) const
{
    const int index = static_cast<int>(runway);
    return index > 0 && index < static_cast<int>(IlsRunway::Count) &&
        _ilsApproaches[index].has_value();
}

std::optional<std::pair<GPSLocation, GPSLocation>> WorldSystem::ilsApproachExtension(IlsRunway runway) const
{
    if (!hasIlsApproach(runway))
        return std::nullopt;
    const auto& approach = _ilsApproaches[static_cast<int>(runway)];
    const auto rotation = MathSupport<double>::MakeQHeading(approach->threshold.bearingTo(approach->farEnd));
    return std::make_pair(approach->threshold,
        approach->threshold + QVRotate(rotation, Vector3D(0, 0, 10.0 * nauticalMile)));
}

GPSLocation WorldSystem::positionOnIls(const IlsApproach& approach, double distanceMetres)
{
    const double heading = approach.threshold.bearingTo(approach.farEnd);
    const auto rotation = MathSupport<double>::MakeQHeading(heading);
    const double height = approach.referenceDatumMetres + distanceMetres * std::tan(DegreesToRadians(approach.glideSlopeDegrees));
    return approach.threshold + QVRotate(rotation, Vector3D(0, height, distanceMetres));
}

std::optional<WorldSystem::ApproachStart> WorldSystem::ilsApproachStart(IlsRunway runway, double distanceNm) const
{
    if (!hasIlsApproach(runway) || !std::isfinite(distanceNm) ||
        distanceNm < minimumApproachDistanceNm || distanceNm > maximumApproachDistanceNm)
        return std::nullopt;
    const auto& approach = *_ilsApproaches[static_cast<int>(runway)];
    const auto start = positionOnIls(approach, distanceNm * nauticalMile);
    return ApproachStart{start, start.bearingTo(approach.threshold), -approach.glideSlopeDegrees};
}

std::optional<std::pair<GPSLocation, float>> WorldSystem::ilsApproachAtAltitude(IlsRunway runway,
                                                                              double altitudeM) const
{
    if (!hasIlsApproach(runway) || !std::isfinite(altitudeM))
        return std::nullopt;
    const auto& approach = *_ilsApproaches[static_cast<int>(runway)];
    const auto onBeam = [&](double distance) { return positionOnIls(approach, distance); };
    double low = minimumApproachDistanceNm * nauticalMile;
    double high = maximumApproachDistanceNm * nauticalMile;
    if (altitudeM < onBeam(low)._height || altitudeM > onBeam(high)._height)
        return std::nullopt;
    for (int i = 0; i < 24; ++i)
    {
        const double middle = (low + high) * 0.5;
        if (onBeam(middle)._height < altitudeM)
            low = middle;
        else
            high = middle;
    }
    auto start = onBeam((low + high) * 0.5);
    start._height = static_cast<float>(altitudeM);
    return std::make_pair(start, start.bearingTo(approach.threshold));
}

void WorldSystem::attachModel(int idx, MeshModel & m, const GPSLocation & loc)
{
	_TerrainCollection[idx]->attachModel(m, loc, 0.1f);
}

void WorldSystem::addJSONBody(JSONRigidBody * pRigidBody)
{
    _rigidBodyCollection.addJSONBody(this, pRigidBody);
}

void WorldSystem::addStaticJSONBody(JSONRigidBody * pRigidBody, MeshModel* m)
{
    _rigidBodyCollection.addStaticJSONBody(this, pRigidBody, m);
}

ISceneryEnvironment *  WorldSystem::getEnv()
{
	return &_sceneryManager;
}

IWeather *  WorldSystem::getWeather()
{
	return &_weather;
}

IJoystick *  WorldSystem::getJoystick()
{
    return &_joystick;
}
