#pragma once

#include "AerodynamicDiagnostics.h"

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
class QDateTime;
class QLabel;
class QPushButton;
class QTabWidget;
class QTableWidget;
class QtGameLoop;
struct A320TrimCondition;
struct A320TrimPoint;

class AerodynamicDiagnosticsWindow final : public QWidget
{
public:
    // Pass an empty ID for the currently focused aircraft.
    using Aircraft = std::function<BAAirbus320JSONRigidBody*(const std::string&)>;
    using ApplyTrim = std::function<QString(const A320TrimCondition&, const A320TrimPoint&, bool)>;
    AerodynamicDiagnosticsWindow(QtGameLoop& simulator, Aircraft aircraft,
                                std::function<JSONRigidBody*()> focusedBody,
                                std::function<QString()> recordingPrefix, QString directory,
                                std::function<void()> exportVideo, ApplyTrim applyTrim);
    void clearSnapshot();
    void toggleRecording(bool paired);
    void stopRecording();
    bool isRecording() const { return _csv.isOpen(); }
    bool isPairedRecording() const { return isRecording() && !_replayPath.isEmpty(); }
    QString csvDirectory() const { return _directory; }
    QString toolbarStatus() const;

protected:
    void showEvent(QShowEvent* event) override;
    void hideEvent(QHideEvent* event) override;

private:
    void poll();
    void updatePolling();
    void buildOverview();
    void buildForces();
    void buildEngines();
    void buildRecordings();
    void buildControls();
    void refreshActiveTab();
    void refreshOverview();
    void refreshForces();
    void refreshEngines();
    void refreshRecordings();
    void chooseDirectory();
    void saveCsvAs();
    void openReplay();
    QString defaultFileName(const QString& prefix, const QDateTime& localTime) const;
    void startRecording(bool paired, const QString& manualPath = {});
    void finishRecording(const QString& error = {});
    bool writeCsv(const AerodynamicSnapshot& sample);
    bool flushCsv();
    void showNotice(const QString& message, const QString& detail = {});

    QtGameLoop& _simulator;
    Aircraft _aircraft;
    std::function<JSONRigidBody*()> _focusedBody;
    std::function<QString()> _recordingPrefix;
    std::function<void()> _exportVideo;
    QString _directory;
    QString _replayPath;
    QString _lastNotice;
    std::string _recordingAircraft;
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
    QTableWidget *_flight = nullptr, *_atmosphere = nullptr, *_configuration = nullptr;
    QTableWidget *_components = nullptr, *_balance = nullptr, *_tail = nullptr, *_engineTable = nullptr;
    QWidget *_pitchBars = nullptr, *_forceBars = nullptr, *_momentBars = nullptr, *_forceDiagram = nullptr;
    QLabel *_limiter = nullptr, *_recordingMode = nullptr, *_recordingFolder = nullptr;
    QPushButton *_csvButton = nullptr, *_saveAsButton = nullptr;
    QLabel* _csvStatus = nullptr;
};
