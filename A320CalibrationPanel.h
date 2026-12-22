#pragma once

#include "A320TrimSolver.h"

#include <QWidget>
#include <functional>
#include <future>
#include <optional>

class QComboBox;
class QCheckBox;
class QDoubleSpinBox;
class QLabel;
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
    void applyTrim();
    void setBusy(bool busy);
    void showResult();
    void exportCsv();
    void setStatus(const QString& message, const char* color);

    std::function<QString()> _directory;
    ApplyTrim _applyTrim;
    std::future<A320TrimResult> _run;
    std::optional<A320TrimResult> _result;
    QDoubleSpinBox* _mass;
    QDoubleSpinBox* _approachIas;
    QComboBox* _approachConfiguration;
    QPushButton *_cruise, *_approach, *_export;
    QPushButton* _apply;
    QCheckBox* _placeOnIls;
    QLabel* _status;
    QTimer* _poll;
    QTreeWidget* _results;
};
