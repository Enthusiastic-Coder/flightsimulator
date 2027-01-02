#pragma once

namespace AeroFlow { struct Frame; }

#include <QJsonObject>

#include "GSRigidBody.h"
#include "ForceMeasurement.h"
#include "PivotObjects.h"
#include "Hydraulics.h"
#include "Camera.h"
#include "interfaces.h"
#include <jibbs/math/MassChannel.h>
#include "OpenGLRenderer.h"
#include "OpenGLPipeline.h"
#include "CameraViewProvider.h"
#include "WindTunnelForceGenerator.h"

#include <set>
#include <cstddef>
#include <map>
#include <vector>
#include <optional>
#include <jibbs/boundary/BoundingBox.h>

class MeshModel;
class Weather;
enum class ForceGroup : std::size_t;

class JSONRigidBody :
	public GSRigidBody, 
    public IInputHandlerReceiver,
    public ISceneryEnvironment,
    public IMeshModel,
    public ICameraViewProvider,
    public IFilePersist,
    public IJsonPersist
{
public:
	enum class Type : int
	{
		NORMAL,
		PLANE = 1,
		HAS_NO_SHADOW = 2,
	};

    enum ViewPosition
    {
        View_Delegate,
        CockpitForwards,
        PassengerLeftMiddle,
        RightGearWheel,
        Chase,
        ChaseRotate,
        ViewPositionEnd,
    };
	
	JSONRigidBody(std::string sName, JSONRigidBody::Type typeFlags = JSONRigidBody::Type::NORMAL );

	virtual ~JSONRigidBody();

	bool typeMask(Type t);
	std::string getID();
	std::string getName();
    std::string getPath();

    virtual void initialiseGeometry();
    virtual void releaseGraphics() {}
	void setMeshModel(MeshModel* model);
	MeshModel* getMeshModel();
	const MeshModel* getMeshModel() const;
    virtual Matrix3x3F physicalInertia() const;

	void clear();
	void addForceGenerator(std::string sName, GSForceGenerator* pGenerator, int timeresolution = 0);

	Hydraulics& hydraulics();
	PivotObjects& pivots();

	GSForceGenerator* forceGenerator(const std::string& sName);
	std::map<std::string, GSForceGenerator*>& forceGeneratorMap();

	enum class STATE : short
	{
		NORMAL,
		RECORDING,
		PLAYBACK
	} _state;

    const ForceMeasurement::Sample& forceSample() const { return _published; }
    // Compatibility only. The historical controller treated body components
    // as world numbers. Do not use for displays or new control paths.
    Vector3D legacyControllerForce() const { return toLocalFrame(_legacyComponents); }
    void reset() override;

	void setState(STATE state);
	STATE getState() const;
    virtual void playbackStateChanged() {}

	void setShowState(bool bShow);
	bool getShowState() const;

	bool loadRecorder(std::string sfilename);

	JSONRigidBody::Type typeFlags() const;
	
	void setRecorderHook(FlightRecorder& a) override;

	FlightRecorder& getFlightRecorder();
    const RecordedMouseJoystick& recordedMouseJoystick() const { return _recordedMouseJoystick; }
    void sampleMouseJoystick(double x, double y, bool enabled, bool buttonPressed);
	void onPlayRecording(double dt);
    bool seekPlayback(double seconds, bool videoSample = false);
    bool playbackPaused() const { return _playbackPaused; }
    void setPlaybackPaused(bool paused) { _playbackPaused = paused; }
    void setPlaybackScrubbing(bool scrubbing) { _playbackScrubbing = scrubbing; }
    double playbackSpeed() const { return _playbackSpeed; }
    void setPlaybackSpeed(double speed) { _playbackSpeed = speed; }
	void onForceGeneratorCheckActive();
	virtual void onBeforeUpdate(double dt);
	void onUpdate(double dt);
	void onAfterUpdate(double dt);

    void renderForceGenerators(Renderer *r);

    void Render(Renderer *r, bool bReflection, unsigned int shadowMapCount);
    void drawWindTunnel(Renderer *args);

    virtual void onInitialise(WorldSystem *pWorldSystem);
	virtual bool isUsingMouse();
    virtual float getPower(int engine);
    virtual float getPowerOutput(int engine);
    virtual void setPower(float value);

    void setUsingMouse(bool value);
    virtual void clearMouseFlightCommands() {}
	GPSLocation getLastPosition();

/// ISceneryEnvironment
    bool getHeightFromPosition( const GPSLocation& position, HeightData & heightData ) const override;

/// IInputHandlerReceiver
    bool onAsyncKeyPress(IScreenMouseInfo* scrn, float dt) override;
    bool onSyncKeyPress() override;
    bool onMouseMove( int x, int y) override;
    bool onMouseWheel(int wheelDelta) override;

/// ICameraPositionProvider
    bool nextView() override;
    bool prevView() override;
    int curViewIdx() const override;
    void selectCameraAttachment(ViewPosition mode) { _cameraPositionProvider.selectView(mode); }
    CameraView* getCameraView() override;
    void updateCameraView() override;
    std::string getCameraDescription() const override;

    virtual void airResetPos();
    virtual void airSpoilerToggle(bool bLeft);
    virtual void airFlapIncr(int incr);
    virtual float airGetAileron() const;
    virtual float airGetPitch() const;
    virtual void applyBrakes(bool bApply);

    void startRecording();
    std::optional<Vector3D> instrumentWindWorld() const;
    double recordedAtmosphereSeconds() const { return _recordedAtmosphereSeconds; }
    const QJsonObject& recordingAtmosphere() const { return _recordingAtmosphere; }
    virtual std::optional<FlightControlDeflections> flightControlDeflections() { return std::nullopt; }
    bool hasUnsavedReplay() const { return _unsavedReplay && _flightRecorder.hasRecording(); }
    const std::string& recordingSource() const { return _recordingSource; }
    void markRecorderSaved(std::string path);

// ICameraChaseable

// IFilePersist
    void persistReadState(FILE* fPersistFile ) override;
    void persistWriteState(FILE* fPersistFile ) override;

// IJsonPersist
    void persistReadState(const QJsonObject& doc) override;
    void persistWriteState(QJsonObject& doc) override;

protected:
    friend class WorldSystem;
public:
    // Requested and consumed on the simulator owner thread. Published data owns
    // all its values and survives an aircraft or scenery change.
    void requestFlowFrame() { _flowRequested=true; }
    const std::shared_ptr<const AeroFlow::Frame>& flowFrame() const { return _flowFrame; }
    void clearFlowFrame() { _flowRequested=false; _flowFrame.reset(); }
private:
    bool _flowRequested=false;
    std::unique_ptr<AerodynamicCapture> _flowCapture;
    std::shared_ptr<const AeroFlow::Frame> _flowFrame;
protected:
    virtual std::array<const AeroControlSurface*,6> flowControlIdentifiers() const { return {}; }
    virtual AerodynamicCapture* takeAerodynamicCapture() { return nullptr; }
    virtual ForceGroup aerodynamicGroup(const GSForceGenerator&) const;
    virtual int calibrationEngineIndex(const GSForceGenerator&) const { return -1; }
    void recordCalibrationPose(double dt);
    bool hasCompletedForceStep() const { return _hasCompletedForceStep; }
    virtual void readAerodynamicState(AerodynamicCapture&, double) {}
    virtual void publishAerodynamicCapture() {}
    virtual void hookAdditionalReplayChannels(FlightRecorder&) {}
    virtual void orderForceGroup(std::vector<GSForceGenerator*>&) {}
    virtual void readRollPitchCommands(float& roll, float& pitch);
/// IMeshModel
    void renderMesh(Renderer *r, unsigned int shadowMapCount) override;
    virtual std::optional<BoundingBox> renderBounds() const;

	void onUpdateFinal(double dt, AerodynamicCapture* capture);
    void applyObservedForce(GSForceGenerator& generator, double dt, AerodynamicCapture* capture);
	void onForceGeneratorAction( void (GSForceGenerator::*pActor)(Particle*,double), double dt );
    void onUpdateHelper(const std::map<int, std::vector<GSForceGenerator*>>::iterator &it, double dt, AerodynamicCapture* capture );
	void applyModelMatrix(OpenGLMatrixStack& mv);
	
	void buildMapList();
	void push();
	void pop();

    CameraViewProvider *getCameraProvider();

private:
    void captureAmbientWind();
    const Weather* _atmosphere = nullptr;
    QJsonObject _recordingAtmosphere;
    Vector3D _recordedWindWorld;
    double _recordedAtmosphereSeconds = 0;
    int _recordedWindAvailable = 0;
    MeshModel* _pMeshModel = nullptr;
	MassChannel _massChannel;
	std::string _sName;
	std::string _sID;
	Hydraulics _hydraulics;
	PivotObjects _pivots;    
    WindTunnelForceGenerator _windTunnel;
	bool _bShow;
    bool _bDrivingByMouse;
	Type _typeFlags;
    bool _hasCompletedForceStep=false;
    protected:
    bool _observeSources=false;
private:
    ForceMeasurement::Interval _integration;
    ForceMeasurement::Sample _published;
    Vector3D _legacyComponents{},_sampleGravity{};
    const GSForceGenerator* _gravitySource=nullptr;
	std::vector<GSForceGenerator::PivotObject*> _mesh_pivot_vector;
	std::map<std::string,GSForceGenerator*>  _force_generator_map;
	std::vector<GSForceGenerator*> _endList;
	std::set<std::pair<int,GSForceGenerator*>> _setList;
	std::map<int, std::vector<GSForceGenerator*>> _cookedMapList;
    std::stack<std::pair<Vector3D,Vector3D>> _stkForceTorque;
	FlightRecorder _flightRecorder;
    bool _unsavedReplay = false;
    std::string _recordingSource;
    bool _playbackPaused = false;
    bool _playbackScrubbing = false;
    double _playbackSpeed = 1.0;
    RecordedMouseJoystick _recordedMouseJoystick;
    Vector3D _euler;
	GPSLocation _lastGPSPosition;
    CameraViewProvider _cameraPositionProvider;

};

