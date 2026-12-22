#pragma once

#include "A320TrimSolver.h"

#include <QWidget>
#include <functional>
#include <future>
#include <optional>

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QTimer;
class QTreeWidget;

class A320CalibrationPanel final : public QWidget
{
public:
    explicit A320CalibrationPanel(std::function<QString()> directory);

private:
    void start(A320TrimCase test);
    void finish();
    void setBusy(bool busy);
    void showResult();
    void exportCsv();
    void setStatus(const QString& message, const char* color);

    std::function<QString()> _directory;
    std::future<A320TrimResult> _run;
    std::optional<A320TrimResult> _result;
    QDoubleSpinBox* _mass;
    QDoubleSpinBox* _approachIas;
    QComboBox* _approachConfiguration;
    QPushButton *_cruise, *_approach, *_export;
    QLabel* _status;
    QTimer* _poll;
    QTreeWidget* _results;
};
