#pragma once

#include "A320DynamicValidation.h"

#include <QWidget>
#include <functional>
#include <future>
#include <optional>

class QComboBox;
class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QPlainTextEdit;
class QPushButton;
class QTimer;
class QTreeWidget;

class A320CalibrationPanel final : public QWidget
{
public:
    using ApplyTrim = std::function<QString(const A320TrimCondition&, const A320TrimPoint&, bool)>;
    A320CalibrationPanel(std::function<QString()> directory, ApplyTrim applyTrim);

private:
    void start(A320TrimCase test);
    void finish();
    void startDynamics();
    void finishDynamics();
    void applyTrim();
    void setBusy(bool busy);
    void showResult();
    void exportCsv();
    void setStatus(const QString& message, const char* color);

    std::function<QString()> _directory;
    ApplyTrim _applyTrim;
    std::future<A320TrimResult> _run;
    std::future<A320DynamicResult> _dynamicRun;
    std::optional<A320TrimResult> _result;
    QDoubleSpinBox* _mass;
    QDoubleSpinBox* _approachIas;
    QComboBox* _approachConfiguration;
    QPushButton *_cruise, *_approach, *_export;
    QPushButton *_apply, *_runDynamics;
    QCheckBox *_placeOnIls, *_recordDynamics;
    QComboBox *_dynamicCase, *_disturbance;
    QLabel* _status;
    QPlainTextEdit* _dynamicStatus;
    QTimer* _poll;
    QTreeWidget* _results;
};
