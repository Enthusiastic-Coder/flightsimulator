#pragma once

#include "AerodynamicDiagnostics.h"

#include <QFile>
#include <QTimer>
#include <QWidget>
#include <functional>
#include <optional>

class QPushButton;

class AerodynamicDiagnosticsWindow final : public QWidget
{
public:
    using Source = std::function<std::optional<AerodynamicSnapshot>()>;
    explicit AerodynamicDiagnosticsWindow(Source source);
    void clearSnapshot();

protected:
    void paintEvent(QPaintEvent*) override;
    void showEvent(QShowEvent* event) override;
    void hideEvent(QHideEvent* event) override;

private:
    void poll();
    void toggleCsv();
    void stopCsv();
    void writeCsv(const AerodynamicSnapshot& sample);

    Source _source;
    std::optional<AerodynamicSnapshot> _sample;
    QTimer _timer;
    QFile _csv;
    QPushButton* _csvButton;
};
