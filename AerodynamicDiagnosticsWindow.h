#pragma once

#include "AerodynamicDiagnostics.h"

#include <QDateTime>
#include <QElapsedTimer>
#include <QFile>
#include <QTextStream>
#include <QTimer>
#include <QWidget>
#include <functional>
#include <optional>
#include <string>

class BAAirbus320JSONRigidBody;
class JSONRigidBody;
class MouseResponsePlot;
class QComboBox;
class QDoubleSpinBox;
class QPlainTextEdit;
class QLabel;
class QPushButton;
class QProgressBar;
class QTabWidget;
class QTableWidget;
class QCheckBox;
class QSlider;
class QtSimulatorWindow;
namespace ReplayLibrary { struct Entry; }
struct A320TrimCondition;
struct A320TrimPoint;

class AeroFlowPanel;
class AerodynamicDiagnosticsWindow final : public QWidget
{
public:
    void showWindTunnel();
    // Pass an empty ID for the currently focused aircraft.
    using Aircraft = std::function<BAAirbus320JSONRigidBody*(const std::string&)>;
    using ApplyTrim = std::function<QString(const A320TrimCondition&, const A320TrimPoint&, bool)>;
    AerodynamicDiagnosticsWindow(QtSimulatorWindow& simulator, Aircraft aircraft,
                                std::function<JSONRigidBody*()> focusedBody,
                                std::function<QString()> airportCode, QString directory,
                                std::function<void()> exportVideo, ApplyTrim applyTrim,
                                std::function<QString(const ReplayLibrary::Entry&)> loadReplay,
                                std::function<void()> toggleMemoryReplay);
    void clearSnapshot();
    void toggleRecording(bool native);
    void stopRecording();
    bool isRecording() const { return _recordingBody != nullptr; }
    bool isNativeRecording() const { return isRecording() && _nativeRecording; }
    void showRecordingLibrary();
    void showAndActivate();
    void playLastReplay();
    QString csvDirectory() const { return _directory; }
    QString toolbarStatus() const;

protected:
    void showEvent(QShowEvent* event) override;
    void hideEvent(QHideEvent* event) override;

private:
    AeroFlowPanel* _flowPage=nullptr;
    void poll();
    void updatePolling();
    void buildOverview();
    void buildForces();
    void buildEngines();
    void buildRecordings();
    void buildControls();
    void buildMouseControls();
    void buildPerformance();
    void buildSpoilers();
    void buildMassProperties();
    void buildGroundPhysics();
    void refreshGroundPhysics();
    void buildFlightControl();
    void refreshFlightControl();
    void buildAtmosphere();
    void refreshAtmosphere();
    void refreshMassProperties();
    void refreshActiveTab();
    void refreshOverview();
    void refreshForces();
    void refreshEngines();
    void refreshRecordings();
    void refreshMouseControls();
    void refreshPerformance();
    void refreshSpoilers();
    void chooseDirectory();
    void saveCsvAs();
    void openReplay();
    void openSelectedReplay(bool exportVideo);
    bool openReplayPath(const QString& path, bool exportVideo);
    void saveReplayAs();
    void refreshLibrary(const QString& newlySavedPath = {});
    bool startCsv(const QString& path);
    QString defaultFileName(const QString& prefix, const QDateTime& localTime) const;
    void startRecording(bool native, const QString& manualPath = {});
    void finishRecording(const QString& error = {});
    void handleCsvWriteFailure(const QString& error);
    bool writeCsv(const AerodynamicSnapshot& sample);
    bool flushCsv();
    void showNotice(const QString& message, const QString& detail = {}, bool failed = false);

    QLabel* _atmosphereReading=nullptr;
    QCheckBox* _atmosphereProbes=nullptr;
    QtSimulatorWindow& _simulator;
    Aircraft _aircraft;
    std::function<JSONRigidBody*()> _focusedBody;
    std::function<QString()> _airportCode;
    std::function<void()> _exportVideo;
    std::function<QString(const ReplayLibrary::Entry&)> _loadReplay;
    std::function<void()> _toggleMemoryReplay;
    QString _directory;
    QString _replayPath;
    QString _lastSavedReplayPath;
    QString _lastNotice;
    bool _noticeFailed = false;
    JSONRigidBody* _recordingBody = nullptr; // Stopped before the airport scene is torn down.
    bool _nativeRecording = false;
    QDateTime _recordingDate;
    QString _recordingAirport, _csvError, _incompleteCsvPath;
    double _simulationStart = 0;
    qint64 _lastToolbarSecond = -1;
    std::optional<AerodynamicSnapshot> _sample;
    const BAAirbus320JSONRigidBody* _sampleBody = nullptr;
    QTimer _timer;
    QElapsedTimer _recordingTime;
    QElapsedTimer _bufferTime;
    QElapsedTimer _noticeTime;
    QFile _csv;
    QTextStream _csvStream;
    QTabWidget* _tabs = nullptr;
    QWidget *_overviewData = nullptr, *_forceData = nullptr;
    QLabel *_overviewStatus = nullptr, *_forceStatus = nullptr, *_engineStatus = nullptr;
    QWidget* _harrierPropulsionPanel = nullptr;
    QLabel* _harrierPropulsionStatus = nullptr;
    QTableWidget* _harrierNozzles = nullptr;
    QLabel* _harrierReactionStatus = nullptr;
    QLabel* _harrierAssistanceStatus = nullptr;
    QComboBox* _harrierAssistanceMode = nullptr;
    QCheckBox* _harrierThrustManagement = nullptr;
    QCheckBox* _harrierTransition = nullptr;
    QLabel* _harrierTransitionStatus = nullptr;
    QPushButton* _harrierAssistanceReset = nullptr;
    QWidget* _harrierHoverPanel = nullptr;
    QLabel* _harrierHoverStatus = nullptr;
    QDoubleSpinBox *_harrierVerticalTarget=nullptr, *_harrierAltitudeTarget=nullptr, *_harrierDescentRate=nullptr;
    QCheckBox *_harrierPositionHold=nullptr, *_harrierLandingArmed=nullptr;
    QPushButton *_harrierCaptureHover=nullptr, *_harrierCancelLanding=nullptr;
    QTableWidget* _harrierReactionJets = nullptr;
    QDoubleSpinBox* _harrierNozzleCommand = nullptr;
    QPushButton* _harrierNozzleApply = nullptr;
    QTableWidget *_flight = nullptr, *_atmosphere = nullptr, *_configuration = nullptr;
    QWidget* _envelopePanel = nullptr;
    QTableWidget* _envelopeTable = nullptr;
    QCheckBox* _alphaAdvisory = nullptr;
    QComboBox *_massModel=nullptr, *_massPreset=nullptr, *_massDistribution=nullptr;
    QPlainTextEdit* _massReport=nullptr;
    QTableWidget* _groundWheels=nullptr;
    QCheckBox* _structuralView=nullptr;
    QLabel *_structuralStatus=nullptr, *_structuralMap=nullptr;
    QLabel* _groundStatus=nullptr;
    QCheckBox* _harrierGroundEffect=nullptr;
    QLabel* _harrierGroundEffectStatus=nullptr;
    QCheckBox* _groundAntiSkid=nullptr;
    QComboBox* _fbwLaw=nullptr;
    QCheckBox* _fbwOptions[13]{};
    QLabel* _aileronAllocationStatus=nullptr;
    QTableWidget* _aileronAllocation=nullptr;
    std::array<QLabel*,4> _fbwBarLabels{};
    QProgressBar* _fbwBars[4]{};
    QWidget* _apModes=nullptr;
    QLabel* _apStatus=nullptr;
    QWidget* _atControls=nullptr;
    QLabel* _atStatus=nullptr;
    QPushButton* _apEngage=nullptr;
    QPushButton* _apDisconnect=nullptr;
    QComboBox* _feedbackMode=nullptr;
    QComboBox* _recoveryStudy=nullptr;
    QLabel* _forceMeasurement=nullptr;
    QLabel* _fbwStatus=nullptr;
    QLabel* _fbwTelemetry=nullptr;
    QString _lastMassReport;
    QWidget* _spoilerPanel = nullptr;
    QCheckBox *_spoilerRoll = nullptr, *_spoilerGround = nullptr, *_spoilerArmed = nullptr;
    QSlider* _speedbrake = nullptr;
    QLabel *_spoilerStatus = nullptr, *_speedbrakeValue = nullptr;
    QTableWidget* _spoilerAngles = nullptr;
    QTableWidget *_components = nullptr, *_balance = nullptr, *_tail = nullptr, *_engineTable = nullptr;
    QWidget *_pitchBars = nullptr, *_forceBars = nullptr, *_momentBars = nullptr, *_forceDiagram = nullptr;
    QLabel *_limiter = nullptr, *_recordingMode = nullptr, *_recordingFolder = nullptr;
    QPushButton *_recordButton = nullptr, *_csvButton = nullptr, *_saveAsButton = nullptr;
    QLabel* _csvStatus = nullptr;
    QTableWidget* _library = nullptr;
    QPushButton* _saveReplayButton = nullptr;
    QPushButton* _memoryReplayButton = nullptr;
    QLabel* _mouseStatus = nullptr;
    QComboBox* _mouseProfile = nullptr;
    MouseResponsePlot* _mouseResponsePlot = nullptr;
    QTableWidget* _mouseTelemetry = nullptr;
    QTableWidget* _frameTimings = nullptr;
    QTableWidget* _instrumentTimings = nullptr;
    QLabel* _renderViewportInfo = nullptr;
    QLabel* _renderCounterInfo = nullptr;
    QLabel* _performanceCaptureInfo = nullptr;
    QPushButton* _performanceCaptureButton = nullptr;
    QPushButton *_performanceSave = nullptr, *_runBenchmark = nullptr, *_cancelBenchmark = nullptr;
    QPushButton *_openBenchmark = nullptr, *_exportBenchmark = nullptr;
    QProgressBar* _benchmarkProgress = nullptr;
    QLabel* _benchmarkInfo = nullptr;
    QElapsedTimer _performanceRefresh;
};
