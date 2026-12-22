#pragma once

#include "AerodynamicDiagnostics.h"

#include <QFile>
#include <QTimer>
#include <QWidget>
#include <functional>
#include <optional>

class JSONRigidBody;
class QLabel;
class QPushButton;
class QTabWidget;
class QTableWidget;
class QtGameLoop;

class AerodynamicDiagnosticsWindow final : public QWidget
{
public:
    using Source = std::function<std::optional<AerodynamicSnapshot>()>;
    AerodynamicDiagnosticsWindow(QtGameLoop& simulator, Source source, std::function<JSONRigidBody*()> focusedBody);
    void clearSnapshot();

protected:
    void showEvent(QShowEvent* event) override;
    void hideEvent(QHideEvent* event) override;

private:
    void poll();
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
    void openReplay();
    void toggleCsv();
    void stopCsv();
    void writeCsv(const AerodynamicSnapshot& sample);
    void showNotice(const QString& message, const QString& detail = {});

    QtGameLoop& _simulator;
    Source _source;
    std::function<JSONRigidBody*()> _focusedBody;
    QString _directory;
    std::optional<AerodynamicSnapshot> _sample;
    QTimer _timer;
    QFile _csv;
    QTabWidget* _tabs = nullptr;
    QWidget *_overviewData = nullptr, *_forceData = nullptr;
    QLabel *_overviewStatus = nullptr, *_forceStatus = nullptr, *_engineStatus = nullptr;
    QTableWidget *_flight = nullptr, *_atmosphere = nullptr, *_configuration = nullptr;
    QTableWidget *_components = nullptr, *_balance = nullptr, *_tail = nullptr, *_engineTable = nullptr;
    QWidget *_pitchBars = nullptr, *_forceBars = nullptr, *_momentBars = nullptr, *_forceDiagram = nullptr;
    QLabel *_limiter = nullptr, *_recordingMode = nullptr, *_recordingFolder = nullptr;
    QPushButton* _csvButton = nullptr;
    QLabel* _csvStatus = nullptr;
};
