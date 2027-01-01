#pragma once

#include "SceneryManager.h"
#include "Airport.h"
#include "Win32JoystickSystem.h"
#include "JSONRigidBodyCollection.h"
#include "Interfaces.h"
#include "Camera.h"
#include "Weather.h"
#include "ProceduralMeshModels.h"
#include "MipMapTerrainMeshModelCollection.h"
#include "CameraViewProvider.h"
#include "RunwayLights.h"
#include "IlsGuidance.h"

#include <array>

struct RunwayMeshObject
{
	GPSLocation location;
	SimpleRunwayMeshModel meshModel;
};


class WorldSystem :
        public IFilePersist,
        public IJsonPersist,
        public IInputHandlerReceiver,
        public ISceneryEnvironment,
        public ICameraViewProvider,
        public ICameraChaseable
{
public:

    enum ViewPosition
    {
        View_Delegate,
        Free,
        FreeLooking,
        ViewPositionEnd,
    };

    WorldSystem();
    enum class CameraMode { Free, FreeLooking, Cockpit, Passenger, Gear, Chase, ChaseRotate, Handheld, Count };
    struct ReplayCameraState
    {
        CameraMode mode;
        CameraViewProvider worldViews;
        std::array<CameraView, 2> chaseViews;
        CameraView handheld;
        bool handheldPlaced;
        CameraViewProvider attachments;
    };
    ReplayCameraState captureReplayCamera(JSONRigidBody& body) const;
    void restoreReplayCamera(JSONRigidBody& body, const ReplayCameraState& snapshot);
    void selectCamera(CameraMode mode);
    bool isCockpitCamera() const;
    static bool isCockpitCamera(CameraMode mode, const JSONRigidBody& body);
    static CameraMode cameraModeFromSettings(int saved, CameraMode fallback);
    bool isHandheldCamera() const;

	bool onInitialise(Airport airport = Airport::EGLL);
    void resetAirportCamera();

    struct GroundSpawn
    {
        enum class Status { Unsupported, Unavailable, Occupied, Ready };
        Status status = Status::Unsupported;
        GPSLocation position;
        Vector3D attitude;
        std::string blockingObject;
    };
    GroundSpawn groundSpawn(const JSONRigidBody& body, Airport airport) const;
    virtual bool groundEffectSurface(const GPSLocation& position, HeightData& data) const;
    void applyGroundSpawn(JSONRigidBody& body, const GroundSpawn& spawn);
    void spawnAirportVehicles(Airport airport);
	void unloadAirportScene();

	double GetGravityFromPosition(const GPSLocation& location);
    double GetGravityFromPosition(const Vector3D& location);

    void update( double dt );

	ISceneryEnvironment * getEnv();
	IWeather * getWeather();
    Weather& atmosphere() { return _weather; }
    const Weather& atmosphere() const { return _weather; }
	IJoystick * getJoystick();
	
	void loadBodyRecorderedData();
    JSONRigidBody* focusedRigidBody();
    const JSONRigidBody* focusedRigidBody() const { return _rigidBodyCollection.focusedRigidBody(); }
    const std::list<JSONRigidBody*>& replayVehicles() const { return _rigidBodyCollection.replayVehicles(); }
    CameraView& freeView() { return *_cameraProvider.getCameraView(Free); }
    bool focusReplayVehicle(JSONRigidBody* body) { return _rigidBodyCollection.focusReplayVehicle(body); }

    void prevFocusedRigidBody();
    void nextFocusedRigidBody();

	void setLightFraction(float f);
    void incrLightFraction(float incr);

	float getLightFraction();
	float getLightTanAngle();

    void setLightDirection(float pitch, float hdg);
    void setLightDirection(const Vector3F& direction);
    Vector3F getLightDirection();
    Vector3F getEyeLightDirection();

    bool rigidBodyToggleUsingMouse();
    bool isUsingMouse();

    void RenderTerrain(Renderer *r, bool bLand, bool bReflection, unsigned int shadowMapCount, GPSLocation cameraPos);
    void RenderModels(Renderer *r, bool bReflection, unsigned int shadowMapCount, double dt,
                      const JSONRigidBody* cockpitAircraft = nullptr, bool profileMainPass = false);
    void RenderModelForceGenerators(Renderer *r);
    void renderRunwayLights(Renderer& renderer, const GPSLocation& camera, std::int64_t elapsedMs, float daylight) const;
    const std::vector<std::pair<GPSLocation, GPSLocation>>& runwayEndpoints() const;
    IlsGuidance ilsGuidance(IlsRunway runway, const GPSLocation& aircraft,
                           const Vector3D& groundVelocity) const;
    bool hasIlsApproach(IlsRunway runway) const;
    std::optional<std::pair<GPSLocation, GPSLocation>> ilsApproachExtension(IlsRunway runway) const;
    static constexpr double defaultApproachDistanceNm = 3.5;
    static constexpr double minimumApproachDistanceNm = 0.5;
    static constexpr double maximumApproachDistanceNm = 9.5;
    struct ApproachStart
    {
        GPSLocation position;
        double heading;
        double flightPathDeg;
    };
    std::optional<ApproachStart> ilsApproachStart(IlsRunway runway, double distanceNm = defaultApproachDistanceNm) const;
    std::optional<std::pair<GPSLocation, float>> ilsApproachAtAltitude(IlsRunway runway, double altitudeM) const;

	MipMapTerrainMeshModelCollection _TerrainCollection;

	void attachModel(int idx, MeshModel& m, const GPSLocation& loc);

	void addJSONBody(JSONRigidBody* pRigidBody);
	void addStaticJSONBody(JSONRigidBody* pRigidBody, MeshModel* model=nullptr);

// IFilePersist
    void persistReadState(FILE* fPersistFile) override;
    void persistWriteState(FILE* fPersistFile) override;

// IJsonPersist
    void persistReadState(const QJsonObject& doc) override;
    void persistWriteState(QJsonObject& doc) override;

// ISceneryEnvironment
    bool getHeightFromPosition(const GPSLocation& position, HeightData& heightData) const override;

// IInputHandlerReceiver
    bool onAsyncKeyPress(IScreenMouseInfo* scrn, float dt) override;
    bool onSyncKeyPress() override;
    bool onMouseMove( int x, int y) override;
    bool onMouseWheel(int wheelDelta) override;

// ICameraPositionProvider
    bool nextView() override;
    bool prevView() override;
    int curViewIdx() const override;
    void updateCameraView() override;
    CameraView* getCameraView() override;
    std::string getCameraDescription() const override;

// ICameraChaseable
    void incrChaseAngle(float fDiff) override;
    void incrChaseDistance(float fDiff) override;
    void incrChaseHeight(float fDiff) override;

private:
    struct IlsApproach
    {
        GPSLocation threshold;
        GPSLocation farEnd;
        double referenceDatumMetres;
        double glideSlopeDegrees;
    };
    static GPSLocation positionOnIls(const IlsApproach& approach, double distanceMetres);

    void loadAirportScenery(Airport airport);
    void loadHeathrowSurfaces(const GPSLocation& origin, float heading);
	float _fLightingFraction;
    Vector3F _fLightDirection;
    Vector3F _eyeLightDirection;
	float _fLightYTanAngle;
	SceneryManager _sceneryManager;
	JSONRigidBodyCollection _rigidBodyCollection;
	Weather _weather;
    Win32JoystickSystem _joystick;
    bool _joystickInitialised = false;

    std::vector<std::unique_ptr<RunwayMeshObject>> _runwayList;
    std::vector<RunwayLights> _runwayLights;
    std::vector<std::pair<GPSLocation, GPSLocation>> _runwayEndpoints;
    std::array<std::optional<IlsApproach>, static_cast<int>(IlsRunway::Count)> _ilsApproaches;
    std::vector<std::unique_ptr<MeshModel>> _airportSurfaceMeshes;
	GPSLocation _simplePlaneLocation;

    bool isChaseCamera() const;
    CameraMode _cameraMode = CameraMode::Free;
    CameraViewProvider _cameraProvider;
    std::array<CameraView, 2> _chaseViews;
    CameraView _handheldView;
    bool _handheldPlaced = false;
    double _chaseAngle = 0.0;
    double _chaseHeight = 0.0;
    double _chaseDistance = 30.0;
};
