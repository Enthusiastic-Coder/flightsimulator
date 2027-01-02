#ifndef QT_SIMULATOR_WINDOW_H
#define QT_SIMULATOR_WINDOW_H


#include <QtGui/qopengl.h>
#include "QtGameLoop.h"
#include "ReplayVideoExportDialog.h"

#include "WorldSystem.h"
#include "VirtualWindTunnel.h"
#include "AeroFlowDisplay.h"
#include <QOpenGLFramebufferObject>
#include <QOpenGLShaderProgram>
#include <QOpenGLTexture>
#include "OpenGLFrameBuffer.h"
#include "OpenGLRenderBuffer.h"
#include "MeshModel.h"
#include "SimpleSpringModel.h"
#include "PfdRenderer.h"
#include "InstrumentOverlay.h"
#include "AirbusCockpitDisplays.h"
#include "FramePerformance.h"
#include "NavigationDisplayRenderer.h"
#include "ThrottleQuadrantRenderer.h"
#include "SR22CockpitRenderer.h"
#include "EngineDisplayRenderer.h"
#include "EnvironmentControls.h"
#include "EnvironmentSky.h"
#include "EnvironmentClouds.h"
#include "OpenGLRenderer.h"
#include <QImage>
#include <optional>
#include <memory>

#include "OpenGLFontTexture.h"
#include "OpenGLFontRenderer.h"
#include "OpenGLTextureRenderer2D.h"
#include "OpenGLSliderControl.h"

#include <array>
#include <initializer_list>
#include <string>
#include <utility>
#include <vector>

class TrackerAirbusRigidBody;
class AudiA8RigidBody;
class AircraftCarrierJSONRigidBody;
class SR22RigidBody;
class HarrierJSONRigidBody;
class PlaybackPanel;
class QProcess;
namespace ReplayLibrary { struct Entry; }
struct A320TrimCondition;
struct A320TrimPoint;
namespace FlightCalibration { struct Result; }

#define Time_log(msg)
//#define Time_log(msg) \
  //      fprintf(_fTimeLog, msg##" - %.6f\n", timer.ElapsedMilliSeconds());


class AerodynamicDiagnosticsWindow;

class QtSimulatorWindow : public QtGameLoop
{
public:
    void toggleFlightRecording();
    bool provingGround(int preset,int ramp,int reset,double speed,int camera,double offset=0,double yaw=0);
    void provingCamera(int camera);
    JSONRigidBody* stuntScene=nullptr;
    std::optional<CameraView> savedStuntView;
    AeroFlow::Mode flowMode() const { return _flowMode; }
    void setFlowMode(AeroFlow::Mode mode);
    void setFlowOptions(const AeroFlow::Options& options);
    void setTunnelPreview(AeroFlow::Aircraft aircraft,const AeroFlow::TunnelResult& result);
    void flowView(int view) { _flowView.setView(view); update(); }
    bool selectStudyFlight(int aircraft,int profile);
    int consumePanelHit() { int i=_panelHit; _panelHit=-1; return i; }
    void selectFlowPanel(int index) { _flowView.selectPanel(index); update(); }
    const AeroFlow::Statistics& flowStatistics() const { return _flowView.statistics(); }
    std::optional<AeroFlow::Condition> copyFlowCondition();
    std::shared_ptr<const AeroFlow::Frame> displayedFlowFrame() const { return _shownFlow; }
    const Weather& atmosphere() const { return _WorldSystem.atmosphere(); }
    void configureAtmosphere(const Atmosphere::Settings& settings);
    Atmosphere::Settings manualWxWind() const;
    void refreshAtmosphericWeather();

    QtSimulatorWindow();
    ~QtSimulatorWindow();
    bool mouseControlNeutral() const override;
    const MouseJoystickInput& mouseFlightInput() const override { return _mouseFlightInput; }
    std::optional<MouseJoystickProfile> activeMouseJoystickProfile() const;
    MouseJoystickSettings mouseJoystickSettings(MouseJoystickProfile profile) const;
    void setMouseJoystickSettings(MouseJoystickProfile profile, MouseJoystickSettings settings);
    MouseJoystickLayout mouseJoystickLayout(MouseJoystickProfile profile) const;
    void setMouseJoystickLayout(MouseJoystickProfile profile, MouseJoystickLayout layout);
    MouseFlightMode mouseFlightMode(MouseJoystickProfile profile) const;
    void setMouseFlightMode(MouseJoystickProfile profile, MouseFlightMode mode);
    bool relativeMouseIndicatorVisible(MouseJoystickProfile profile) const;
    void setRelativeMouseIndicatorVisible(MouseJoystickProfile profile, bool visible);
    RelativeMouseSettings relativeMouseSettings(MouseJoystickProfile profile) const;
    void setRelativeMouseSettings(MouseJoystickProfile profile, RelativeMouseSettings settings);
    bool mouseJoystickAwaitingCentre() const { return _mouseNeutralBody != nullptr; }
    const FramePerformance::Sample& performanceSample() const { return _performance.sample(); }
    void setGpuPerformanceEnabled(bool enabled) { _performance.setGpuEnabled(enabled); }
    FramePerformance& performanceCapture() { return _performance; }
    QString startPerformanceBenchmark(const QString& directory);
    void cancelPerformanceBenchmark();
    bool benchmarkRunning() const { return bool(_benchmark); }
    bool benchmarkPackaging() const { return _benchmarkZipProcess != nullptr; }
    int benchmarkProgress() const;
    QString benchmarkStatus() const;
    QString benchmarkFolder() const { return _benchmarkFolder; }
    QString benchmarkZip() const { return _benchmarkZip; }
    int instrumentRefreshRate(AirbusCockpitDisplays::Display display) const { return _airbusDisplays.refreshRate(display); }
    AirbusCockpitDisplays::Statistics instrumentStatistics(AirbusCockpitDisplays::Display display) const { return _airbusDisplays.statistics(display); }
    void setInstrumentRefreshRate(AirbusCockpitDisplays::Display display, int hz);
    const std::optional<FlightEnvelope::Reading>& flightEnvelope() const { return _flightEnvelope; }
    std::optional<FlightEnvelope::Aircraft> flightEnvelopeAircraft() const;
    bool alphaAdvisory(FlightEnvelope::Aircraft aircraft) const;
    void setAlphaAdvisory(FlightEnvelope::Aircraft aircraft, bool enabled);
    void resetInstrumentLayout();
    QString applyFlightCalibration(const FlightCalibration::Result& result, bool useIls);
    void cancelPendingApproachResets();
    void GetMousePos(int& x, int& y) const override;
    void GetScreenDims(int& w, int& h) const override;

protected:
    bool onInitialise() override;
    void onUnInitialise() override;
    bool canClose() override;
    void onUpdate() override;
    void updateInterval(double seconds);
    const void* _tickBody=nullptr;
    bool _resetTiming=false;
    void onRender() override;
    void onKeyDown(QKeyEvent* e) override;
    bool handleEscape() override;
    bool nativeEvent(const QByteArray& eventType, void* message, qintptr* result) override;
    void focusOutEvent(QFocusEvent* e) override;
    void mouseMoveEvent(QMouseEvent* e) override;
    void mousePressEvent(QMouseEvent* e) override;
    void mouseReleaseEvent(QMouseEvent* e) override;
    void wheelEvent(QWheelEvent* e) override;
    void onSize(int width, int height) override;

    bool createFrameBufferAndShaders();
    void OnInitPolyMode();
    void RenderScene();
    void updateInstruments(float dt);
    bool renderSceneFrame(int width, int height, int panelHeight, const QDateTime& utc);
    double renderSeconds() const;
    float renderStepSeconds() const;
    void showVideoExport();
    QString beginVideoCapture(const ReplayVideoOptions& options);
    QImage captureVideoFrame(double seconds, WorldSystem::CameraMode camera, QString& error);
    void endVideoCapture();
    void RenderReflection();
    void RenderDepthTextures(int camID, QOpenGLTexture &shadowMap, QOpenGLTexture& colorMap, int offset, int size);
    void paintMouseJoystick(QPainter& painter, QRectF bounds, bool enabled, MouseJoystickAxes axes,
                            bool highlightCentre, std::optional<MouseJoystickAxes> raw = std::nullopt) const;
    PlaybackPanel playbackPanel() const;
    void paintPlaybackControls(QPainter& painter, JSONRigidBody& body) const;
    bool pressPlaybackPanel(QPointF point);
    void seekPlayback(JSONRigidBody& body, double seconds);
    void scrubPlayback(QPointF point);
    void releasePlaybackPanel();
    void RenderTransparentRectangle( int x, int y, int cx, int cy, float R, float G, float B, float A);
    double renderedFps() const;
    void renderAircraftLodDiagnostic();
    void paintFlightInfo(QPainter& painter, JSONRigidBody* focus);
    std::string aircraftLodDiagnostic();
    void RenderTexture(QOpenGLTexture &texID, float U, float V, float heightFraction = 0.75f);
    void renderTextureInRect(QOpenGLTexture& texture, const QRect& bounds, float opacity);
    void renderCockpitPanel(int width, int height, int panelHeight);
    bool instrumentOverlaysAvailable() const;
    QRectF instrumentOverlayArea(QSizeF viewport, bool interactive) const;
    bool mouseOverInstrumentControls(QPointF point) const;
    bool releaseInstrumentOverlays();
    void raiseInstrumentOverlay(int index);
    std::array<bool, 3> visibleInstrumentOverlays() const;
    AirbusCockpitDisplays& cockpitDisplays();
    bool paintInstrumentOverlays(QPainter& painter, QSizeF viewport, qreal pixelRatio, bool interactive,
                                 const std::array<bool, 3>& visible);
    void renderCockpitTextures(std::initializer_list<std::pair<QOpenGLTexture*, QRect>> quads);
    static int driverPanelHeight(int width, int height);
    void paintDriverPanel(QPainter& painter, const QRectF& bounds, AudiA8RigidBody& audi);
    void dragCockpitThrottle(int y);
    void OnRenderSkyBox();
    QSizeF environmentViewport() const;
    QRectF mouseJoystickRect() const;
    void holdSidestickAtNeutral();
    void sampleMouseFlightInput();
    bool relativeMouseSelected() const;
    bool aircraftMouseCanToggleAt(QPointF point) const;
    void setVirtualMouseControl(JSONRigidBody& body, bool enabled);
    std::optional<QRect> relativeMouseScreenClip() const;
    void updateRelativeMouseReference();
    void engageRelativeMouse(JSONRigidBody& body);
    void releaseRelativeMouse();
    void centreRelativeMouse();
    void advanceRelativeMouseSpring();
    void handleSimulatorAction(EnvironmentControls::Action action);
    void resetApproach(JSONRigidBody& body);
    void pollApproachResets();
    void completeApproachReset(IlsRunway runway, const QString& message);
    void showApproachStatus(const QString& message);
    void commandLandingGear();
    QRectF landingGearPanelRect() const;
    void paintLandingGearPanel(QPainter& painter, TrackerAirbusRigidBody& aircraft) const;
    void updateEnvironment(const QDateTime& utc);
    bool updateBenchmarkReplay(double dt);
    void benchmarkFramePresented();
    void startBenchmarkCase();
    void finishBenchmarkCase();
    void finishPerformanceBenchmark();
    QDateTime renderEnvironmentUtc() const;
    WeatherConditions renderWeather() const;
    double runwayLightSeconds() const;
    GPSLocation environmentalReference(const GPSLocation& current) const;
    void ensureCameraAboveGround();
    void refreshActiveCamera(bool snap = false);
    void sendDataToShader(QOpenGLShaderProgram &progID, int slot, int width, int height);
    void sendAircraftSpotlights(QOpenGLShaderProgram& shader);

    void setupCameraOrientation();
    void setupCameraPosition(bool bReflection=false);
    void processInputsForCamera();

    static QJsonObject readSettings();
    void restoreSettings(const QJsonObject& state);
    void saveSettings();
    AerodynamicDiagnosticsWindow& aerodynamicWindow();
    QString applyA320TrimSolution(const A320TrimCondition& condition, const A320TrimPoint& point, bool useIls);
    void finishFlightPlacement(bool pause);
    void stopDiagnosticRecording();
    void toggleMemoryReplay();
    bool loadAirportScene(Airport airport);
    bool initialiseGibraltarGraphics();
    bool switchAirport(Airport airport);
    bool confirmDiscardUnsavedReplays();
    QString loadReplayEntry(const ReplayLibrary::Entry& entry);
    void releaseGraphics();

private:
    friend int runRuntimeFlowSmoke(QtSimulatorWindow&, const QString&, const QStringList&);
    friend int runRuntimeAtmosphereSmoke(QtSimulatorWindow&, const QString&, const QString&, const QStringList&);
    friend int runRuntimeApproachSmoke(QtSimulatorWindow& simulator, const QString& airport);
    struct ApproachResetJob;
    std::vector<std::unique_ptr<ApproachResetJob>> _approachResets;
    double _approachResetDistanceNm = WorldSystem::defaultApproachDistanceNm;

    struct VideoCaptureState
    {
        ReplayVideoOptions options;
        double fixtureDisplayLift = 0.0; // Only set by the flat-plane replay test.
        JSONRigidBody* body = nullptr;
        std::optional<WorldSystem::ReplayCameraState> worldCamera;
        Camera camera;
        CameraView renderCamera;
        PfdParameters pfd;
        std::optional<FlightEnvelope::Reading> flightEnvelope;
        NdParameters nd;
        FlightDirectorIndication flightDirector;
        const JSONRigidBody *pfdBody = nullptr, *directorBody = nullptr;
        qint64 directorMilliseconds = 0;
        bool running = false, cockpit = false;
        QRectF throttleViewport;
        QDateTime utc;
        QElapsedTimer loading;
        EnvironmentClouds::Drift cloudDrift;
        SkyConditions sky;
        WeatherVisibility visibility;
        WeatherConditions weather;
        float cloudOpacity = 1;
        Vector3F lightDirection;
        float lightFraction = 0;
        double savedSeconds = 0, oceanSeconds = 0;
        float waterOffset = 0;
        double seconds = 0, step = 0;
        std::optional<double> previousSeconds;
        int panelHeight = 0, cockpitPanelHeight = 0;
        QImage readback;
        std::unique_ptr<AirbusCockpitDisplays> displays;
        std::unique_ptr<QOpenGLFramebufferObject> scene, multisample, output, blur;
    };
    std::unique_ptr<VideoCaptureState> _videoCapture;
    std::unique_ptr<ReplayVideoExportDialog> _videoDialog;
    QSize _videoViewport;

    void syncFlowRequest(JSONRigidBody*);
    void renderLiveFlow(JSONRigidBody*);
    AeroFlow::Mode _flowMode=AeroFlow::Mode::Off;
    AeroFlow::Options _flowOptions;
    int _panelHit=-1;
    AeroFlow::Display _flowView;
    AeroFlow::TunnelResult _flowPreview;
    AeroFlow::Aircraft _flowAircraft=AeroFlow::Aircraft::A320;
    std::shared_ptr<const AeroFlow::Frame> _shownFlow;
    JSONRigidBody* _flowFocus=nullptr;
    double _flowLastRequest=-1;
    bool _flowWasRunning=false;
    QPointF _flowDrag;
    Airport _airport = Airport::EGLL;
    Airport _tickAirport=Airport::EGLL;
    struct GibraltarGraphics
    {
        std::unique_ptr<QOpenGLShaderProgram> shadowShader, reflectionShader, waterShader, enhancedOceanShader;
        QOpenGLTexture shadowMap2{QOpenGLTexture::Target2D};
        QOpenGLTexture shadowMap3{QOpenGLTexture::Target2D};
        QOpenGLTexture shadowColor2{QOpenGLTexture::Target2D};
        QOpenGLTexture shadowColor3{QOpenGLTexture::Target2D};
        QOpenGLTexture distortionMap{QOpenGLTexture::Target2D};
        QOpenGLTexture normalMap{QOpenGLTexture::Target2D};
        QOpenGLTexture reflectionTexture{QOpenGLTexture::Target2D};
        OpenGLRenderBuffer reflectionDepth;
    };

    std::unique_ptr<GibraltarGraphics> _gibraltarGraphics;
    std::unique_ptr<AerodynamicDiagnosticsWindow> _aerodynamicWindow;
    QString _diagnosticsDirectory;
    int _wheelDelta = 0;
    bool _showCursor;
    //bool _paused;
    std::pair<int, int> _currentDims;
    bool _bUserPolygonLineView;
    std::array<double, FPS_RESOLUTION> _frameIntervals{};
    std::size_t _nextFrameInterval = 0;

    PfdParameters _pfdParameters;
    std::optional<FlightEnvelope::Reading> _flightEnvelope;
    bool _a320AlphaAdvisory = false, _a380AlphaAdvisory = false;
    IlsRunway _ilsRunway = IlsRunway::Off;
    std::array<IlsRunway, 2> _airportIls{};
    FlightDirectorIndication _flightDirector;
    const JSONRigidBody* _flightDirectorBody = nullptr;
    qint64 _flightDirectorFrameMs = 0;
    NdParameters _ndParameters;
    const JSONRigidBody* _pfdBody = nullptr;
    std::optional<PfdParameters> _renderedPfdParameters;
    std::optional<NdParameters> _renderedNdParameters;
    std::optional<SR22CockpitParameters> _renderedPistonInstruments;
    EngineDisplayParameters _renderedEngines;
    std::optional<HighLiftDisplayReading> _renderedHighLift;
    std::optional<ThrottleQuadrantParameters> _renderedThrottle;
    struct FcuTiming {
        qint64 snapshot=0, draw=0, repaint=0;
        bool allocated=false;
    };
    std::vector<FcuTiming> _fcuTimings;
    QRect _fcuRect;
    int _fcuPress=-1, _fcuHover=-1, _fcuWheel=0;
    qreal _fcuY=0;
    QStringList _fcuLast;
    QImage _fcuImage;
    QOpenGLTexture _fcuTexture{QOpenGLTexture::Target2D};
    void renderFcu(const QRect& rect);
    int fcuHit(QPointF point) const;
    QRectF _cockpitThrottleViewport;
    JSONRigidBody* _throttleDragBody = nullptr;
    bool _cockpitView = false;
    std::array<InstrumentOverlay, 3> _instrumentOverlays{{
        {QStringLiteral("PFD"), {0.0, 1.0}, 0.42},
        {QStringLiteral("ND"), {1.0, 1.0}, 0.30},
        {QStringLiteral("EWD"), {1.0, 0.10}, 0.30}
    }};
    std::array<int, 3> _instrumentOverlayOrder{0, 1, 2};
    AirbusCockpitDisplays _airbusDisplays;
    FramePerformance _performance;
    struct PerformanceBenchmark;
    std::shared_ptr<PerformanceBenchmark> _benchmark;
    QProcess* _benchmarkZipProcess = nullptr;
    QString _benchmarkFolder, _benchmarkZip, _benchmarkStatus;
    int _benchmarkProgress = 0;
    std::array<QRect, 3> _cockpitInstrumentViewports{};
    QImage _cockpitPanelImage;
    std::vector<TrackerAirbusRigidBody*> _trackerAircraft;
    SR22RigidBody* _sr22 = nullptr;
    HarrierJSONRigidBody* _harrier = nullptr;
    WorldSystem _WorldSystem;
    SimpleSpringModel _towTruckSpring;
    //TowTruck _towTruck;
    //TowBar _towBar;
    //RunwaySurface _runwayscene;
    //RunwayLites _runwaylites;
    //RunwayLites _runwaylites2;
    //LondonTile _londonTile;
    //WaterTile _waterTile;
    //FlatLifter _flatLifter;
    //CrossRoads _crossRoads;
    //RingRoad _ringRoad;
    //PiccadillyLineTrainA _trainA;
    GPSLocation _Runway_Location;
    QOpenGLTexture _runway1{QOpenGLTexture::Target2D};
    QOpenGLTexture _runway2{QOpenGLTexture::Target2D};
    QOpenGLTexture _slopeGrass{QOpenGLTexture::Target2D};

    ////////////////////////////////
    Camera _camera;
    CameraView _renderCameraView;
    //////////////////////////////////

    std::unique_ptr<QOpenGLShaderProgram> _simpleShaderProgram;
    std::unique_ptr<QOpenGLShaderProgram> _shadowShaderProgram;
    std::unique_ptr<QOpenGLShaderProgram> _simplePrimitiveShaderProgram;
    std::unique_ptr<QOpenGLShaderProgram> _simpleColorPrimitiveShaderProgram;
    std::unique_ptr<QOpenGLShaderProgram> _runwayLightsShader;
    std::unique_ptr<QOpenGLShaderProgram> _aircraftLightsShader;
    std::unique_ptr<QOpenGLShaderProgram> _fontShaderProgram;
    std::unique_ptr<QOpenGLShaderProgram> _textureShaderProgram;
    OpenGLFrameBuffer _openGLFrameBuffer;

    QOpenGLTexture _shadowDepthMap1{QOpenGLTexture::Target2D};
    QOpenGLTexture _shadowTextureMap1{QOpenGLTexture::Target2D};

    AircraftCarrierJSONRigidBody* _oceanCarrier = nullptr; // Owned by WorldSystem.
    double _oceanSeconds = 0.0;
    float _nUVOffset = 0.0f;
    float g_WaterFlow = 0.02f;

    QOpenGLTexture _cockpitPanelTexture{QOpenGLTexture::Target2D};

    Vector4F _skyColor = Vector4F(3 / 255.0f, 100 / 255.0f, 180 / 255.0f, 1.0f);
    EnvironmentControls _environment;
    EnvironmentSky _environmentSky;
    SkyConditions _skyConditions;
    EnvironmentClouds _environmentClouds;
    FlightEffects _flightEffects;
    WeatherVisibility _weatherVisibility;
    QElapsedTimer _cloudClock;

    Renderer* _renderer = new OpenGLRenderer;


    OpenGLFontRenderer _font;
    OpenGLFontTexture _myFontTexture;
    OpenGLTextureRenderer2D _textureRenderer;
    bool _brakesSelected = false;
    std::array<MouseJoystickSettings, mouseJoystickProfileNames.size()> _mouseJoystickProfiles{
        MouseJoystickSettings::defaultsFor(MouseJoystickProfile::A320),
        MouseJoystickSettings::defaultsFor(MouseJoystickProfile::A380), {}, {}};
    std::array<MouseJoystickLayout, mouseJoystickProfileNames.size()> _mouseJoystickLayouts{
        MouseJoystickLayout::defaultsFor(MouseJoystickProfile::A320),
        MouseJoystickLayout::defaultsFor(MouseJoystickProfile::A380), {}, {}};
    std::array<MouseFlightMode, mouseJoystickProfileNames.size()> _mouseFlightModes{};
    std::array<bool, mouseJoystickProfileNames.size()> _relativeMouseIndicators{true, true, true, true};
    std::array<RelativeMouseSettings, mouseJoystickProfileNames.size()> _relativeMouseSettings{};
    JSONRigidBody* _relativeMouseBody = nullptr;
    // Set only by the Stage 7 runtime performance harness.
    HarrierJSONRigidBody* _hoverBenchmarkPilot=nullptr;
    JSONRigidBody* _relativeMousePressed = nullptr;
    MouseJoystickAxes _relativeMouseCounts;
    QElapsedTimer _relativeMouseIdleClock;
    double _relativeMouseSpringAge = 0.0;
    QRect _relativeMouseClip, _previousCursorClip;
    QCursor _previousRelativeCursor;
    bool _consumeMouseControlRelease = false;
    MouseJoystickInput _mouseFlightInput;
    JSONRigidBody* _mouseToggleBody = nullptr;
    const JSONRigidBody* _mouseNeutralBody = nullptr;
    TrackerAirbusRigidBody* _gearLeverPressed = nullptr;
    JSONRigidBody* _pendingMouseToggle = nullptr;

    OpenGLSliderControl _powerSliderControl;

    JSONRigidBody* _playbackPanelBody = nullptr;
    bool _playbackPanelScrubbing = false;
};


#endif //QT_SIMULATOR_WINDOW_H
