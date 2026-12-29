#pragma once

#include "WorldSystem.h"
#include <QDialog>
#include <QElapsedTimer>
#include <QImage>
#include <QProcess>
#include <QSize>
#include <QTimer>
#include <array>
#include <functional>
#include <memory>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QProgressBar;
class QPushButton;
class QSpinBox;
class QTemporaryDir;

struct ReplayVideoOptions
{
    enum class Framing { Native, Blurred, Crop };
    QSize size;
    double start = 0, end = 0;
    int fps = 60;
    WorldSystem::CameraMode camera = WorldSystem::CameraMode::Chase;
    bool mix = false;
    Framing framing = Framing::Native;
    bool cockpit = true, info = false, flow = false;
    std::array<bool, 3> instrumentOverlays{};
};

class ReplayVideoExportDialog final : public QDialog
{
public:
    struct Capture
    {
        std::function<QString(const ReplayVideoOptions&)> begin;
        // An empty image with no error means an asynchronous mesh is still loading.
        std::function<QImage(double seconds, WorldSystem::CameraMode camera, QString& error)> frame;
        std::function<void()> end;
    };

    ReplayVideoExportDialog(QString prefix, double duration, WorldSystem::CameraMode camera,
                            bool hasLeftSeatCockpit, bool supportsInstrumentOverlays, Capture capture);
    ~ReplayVideoExportDialog() override;
    void abortForShutdown();
    void reject() override;

private:
    void suggestPath();
    void startExport();
    void pump();
    void encoderFinished(int exitCode, QProcess::ExitStatus status);
    void finish(const QString& message);
    void stopCapture();
    void readEncoderErrors();
    void showProgress();

    Capture _capture;
    ReplayVideoOptions _options;
    QString _prefix, _stamp, _target, _encoderErrors, _failure;
    QWidget* _settingsForm = nullptr;
    QLineEdit *_destination = nullptr, *_ffmpeg = nullptr;
    QComboBox *_resolution = nullptr, *_fps = nullptr, *_quality = nullptr, *_camera = nullptr;
    QComboBox *_framing = nullptr, *_encoder = nullptr;
    QSpinBox *_width = nullptr, *_height = nullptr;
    QDoubleSpinBox *_start = nullptr, *_end = nullptr;
    QCheckBox *_cockpit = nullptr, *_info = nullptr, *_flow = nullptr;
    std::array<QCheckBox*, 3> _instrumentOverlays{};
    QLabel* _status = nullptr;
    QProgressBar* _progress = nullptr;
    QPushButton *_export = nullptr, *_cancel = nullptr;
    QProcess _process;
    QTimer _pump;
    QElapsedTimer _elapsed, _activity;
    std::unique_ptr<QTemporaryDir> _staging;
    QImage _frame;
    qint64 _frames = 0, _frameIndex = 0, _written = 0;
    bool _automaticPath = true, _rendering = false, _closingPipe = false, _cancelled = false;
};
