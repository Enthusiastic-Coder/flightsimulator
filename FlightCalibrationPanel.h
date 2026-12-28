#pragma once
#include "FlightCalibration.h"
#include <QWidget>
#include <functional>
#include <future>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLineEdit;
class QPlainTextEdit;
class QPushButton;
class QTimer;
class QtSimulatorWindow;

class FlightCalibrationPanel final : public QWidget
{
public:
    FlightCalibrationPanel(FlightCalibration::Aircraft aircraft, std::function<QString()> directory,
                           QtSimulatorWindow& simulator, QWidget* parent = nullptr);

private:
    enum class Job { Trim, Sweep, Dynamics, Batch, SR22Suite };
    struct Outcome { std::optional<FlightCalibration::Result> result; QString message; };

    void refreshPresets();
    void setPreset(const FlightCalibration::Input& preset);
    FlightCalibration::Input input() const;
    void start(Job job);
    void finish();
    QString describe(const FlightCalibration::Result& result) const;
    void updateButtons();

    FlightCalibration::Aircraft _aircraft;
    std::function<QString()> _directory;
    QtSimulatorWindow& _simulator;
    std::vector<FlightCalibration::Input> _presets;
    std::future<Outcome> _task;
    std::optional<FlightCalibration::Result> _result;
    QWidget* _controls;
    QComboBox *_test, *_preset, *_configuration, *_disturbance;
    QDoubleSpinBox *_mass, *_altitude, *_speed;
    QCheckBox *_ils, *_record;
    QLineEdit *_batchMass, *_batchAltitude, *_batchSpeed;
    QPlainTextEdit* _report;
    QPushButton *_apply, *_export;
    QTimer* _poll;
};
