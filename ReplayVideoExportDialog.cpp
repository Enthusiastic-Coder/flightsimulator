#include "ReplayVideoExportDialog.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDesktopServices>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QUrl>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <iterator>
#include <utility>

namespace
{
struct Resolution { const char* label; const char* suffix; QSize size; };
const Resolution resolutions[] = {
    {"Full HD · 1920 × 1080", "1080p", {1920, 1080}},
    {"QHD · 2560 × 1440", "1440p", {2560, 1440}},
    {"4K · 3840 × 2160", "4K", {3840, 2160}},
    {"Portrait · 1080 × 1920", "TikTok", {1080, 1920}},
    {"Square · 1080 × 1080", "Square", {1080, 1080}},
    {"Custom", "", {}}
};
const char* cameraNames[] = {"Free", "External", "Cockpit", "Passenger", "Gear", "Chase", "Fixed chase", "Handheld"};
const QString overlayKeys[] = {QStringLiteral("pfdOverlay"), QStringLiteral("ndOverlay"), QStringLiteral("ewdOverlay")};
static_assert(std::size(cameraNames) == static_cast<int>(WorldSystem::CameraMode::Count));
constexpr int mixIndex = static_cast<int>(WorldSystem::CameraMode::Count);

constexpr WorldSystem::CameraMode mixCamera(qint64 frame, qint64 frames, int fps)
{
    using Mode = WorldSystem::CameraMode;
    constexpr Mode angles[] = {Mode::Chase, Mode::Cockpit, Mode::ChaseRotate, Mode::Gear};
    // Aim for six seconds per shot, distributing spare frames across the clip.
    const auto shots = std::max<qint64>(2, (frames + 3 * fps) / (6 * fps));
    const auto shot = static_cast<qint64>(double(frame) * shots / frames);
    return angles[shot % std::size(angles)];
}

QString clockLabel(qint64 seconds)
{
    return QStringLiteral("%1:%2:%3").arg(seconds / 3600, 2, 10, QLatin1Char('0'))
        .arg(seconds / 60 % 60, 2, 10, QLatin1Char('0')).arg(seconds % 60, 2, 10, QLatin1Char('0'));
}

QString unusedFile(const QDir& directory, const QString& stem)
{
    auto path = directory.filePath(stem + QStringLiteral(".mp4"));
    for (int n = 2; QFileInfo::exists(path) || QFileInfo(path).isSymLink(); ++n)
        path = directory.filePath(QStringLiteral("%1_%2.mp4").arg(stem).arg(n));
    return path;
}
}

ReplayVideoExportDialog::ReplayVideoExportDialog(QString prefix, double duration, WorldSystem::CameraMode camera,
                                                 bool hasLeftSeatCockpit, bool supportsInstrumentOverlays, Capture capture)
    : _capture(std::move(capture)), _prefix(std::move(prefix)),
      _stamp(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss")))
{
    setWindowTitle(tr("Export Replay Video"));
    setWindowModality(Qt::ApplicationModal);
    resize(620, 570);
    setStyleSheet(QStringLiteral(R"(
        QDialog { background: #101925; color: #e0e9f4; }
        QLabel, QCheckBox { color: #c3d3e3; }
        QLabel#title { color: #edf6ff; font-size: 22px; font-weight: 600; }
        QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox, QComboBox QAbstractItemView {
            background: #182635; color: #edf6ff; border: 1px solid #334b60;
            border-radius: 4px; padding: 5px; selection-background-color: #286277;
        }
        QPushButton { background: #23364a; color: #edf6ff; border: 1px solid #3a5269;
            border-radius: 5px; padding: 6px 12px; }
        QPushButton:hover { background: #31536b; }
        QPushButton#primary { background: #176176; border-color: #54bdce; font-weight: 600; }
        QPushButton:disabled, QComboBox:disabled, QSpinBox:disabled { color: #8292a4; }
        QProgressBar { background: #182635; color: #ffffff; border: 1px solid #334b60;
            border-radius: 4px; min-height: 18px; text-align: center; }
        QProgressBar::chunk { background: #177d96; }
    )"));
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(24, 22, 24, 20);
    layout->setSpacing(12);
    auto* title = new QLabel(tr("Export Replay Video"));
    title->setObjectName(QStringLiteral("title"));
    layout->addWidget(title);

    QSettings settings(QStringLiteral("FlightSimulator"), QStringLiteral("ReplayVideo"));
    _settingsForm = new QWidget;
    auto* form = new QFormLayout(_settingsForm);
    form->setContentsMargins(0, 0, 0, 0);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    form->setVerticalSpacing(8);
    const auto row = [](std::initializer_list<QWidget*> fields) {
        auto* container = new QWidget;
        auto* rowLayout = new QHBoxLayout(container);
        rowLayout->setContentsMargins(0, 0, 0, 0);
        for (auto* field : fields)
            rowLayout->addWidget(field);
        return container;
    };
    _destination = new QLineEdit;
    _destination->setObjectName(QStringLiteral("replayVideoDestination"));
    auto* browse = new QPushButton(tr("Browse…"));
    form->addRow(tr("MP4 file"), row({_destination, browse}));
    _start = new QDoubleSpinBox;
    _end = new QDoubleSpinBox;
    _start->setObjectName(QStringLiteral("replayVideoStart"));
    _end->setObjectName(QStringLiteral("replayVideoEnd"));
    for (auto* field : {_start, _end})
    {
        field->setDecimals(6);
        field->setRange(0, duration);
        field->setSuffix(tr(" s"));
        field->setSingleStep(1);
    }
    _end->setValue(duration);
    form->addRow(tr("Replay start / end"), row({_start, _end}));
    _resolution = new QComboBox;
    _resolution->setObjectName(QStringLiteral("replayVideoResolution"));
    for (const auto& preset : resolutions)
        _resolution->addItem(tr(preset.label));
    _resolution->setCurrentIndex(std::clamp(settings.value(QStringLiteral("preset"), 0).toInt(), 0, 5));
    _width = new QSpinBox;
    _height = new QSpinBox;
    _width->setObjectName(QStringLiteral("replayVideoWidth"));
    _height->setObjectName(QStringLiteral("replayVideoHeight"));
    for (auto* dimension : {_width, _height})
    {
        dimension->setRange(64, 8192);
        dimension->setSingleStep(2);
    }
    _width->setValue(settings.value(QStringLiteral("width"), 1920).toInt());
    _height->setValue(settings.value(QStringLiteral("height"), 1080).toInt());
    form->addRow(tr("Resolution"), _resolution);
    form->addRow(tr("Width × height"), row({_width, _height}));

    _fps = new QComboBox;
    _fps->setObjectName(QStringLiteral("replayVideoRate"));
    for (int fps : {24, 25, 30, 50, 60})
        _fps->addItem(tr("%1 fps").arg(fps), fps);
    _fps->setCurrentIndex(std::max(0, _fps->findData(settings.value(QStringLiteral("fps"), 60).toInt())));
    _quality = new QComboBox;
    _quality->addItem(tr("High · CRF 16"), 16);
    _quality->addItem(tr("Standard · CRF 20"), 20);
    _quality->addItem(tr("Compact · CRF 24"), 24);
    _quality->setCurrentIndex(std::clamp(settings.value(QStringLiteral("quality"), 1).toInt(), 0, 2));
    form->addRow(tr("Frame rate / quality"), row({_fps, _quality}));

    _camera = new QComboBox;
    _camera->setObjectName(QStringLiteral("replayVideoCamera"));
    for (int i = 0; i < static_cast<int>(WorldSystem::CameraMode::Count); ++i)
    {
        const auto mode = static_cast<WorldSystem::CameraMode>(i);
        const bool leftSeat = hasLeftSeatCockpit && mode == WorldSystem::CameraMode::Passenger;
        _camera->addItem(leftSeat ? tr("LeftSeat") : tr(cameraNames[i]),
                         QString::fromLatin1(leftSeat ? "LeftSeat" : cameraNames[i]));
    }
    const auto savedCamera = settings.value(QStringLiteral("camera"), int(camera)).toInt();
    _camera->addItem(tr("Mix (automatic cuts)"), QStringLiteral("Mix"));
    _camera->setItemData(mixIndex, tr("Cycles through Chase, Cockpit, Fixed chase and Gear about every 6 seconds. "
                                     "Short clips use faster cuts."), Qt::ToolTipRole);
    _camera->setCurrentIndex(settings.value(QStringLiteral("mix"), false).toBool() ? mixIndex :
                             static_cast<int>(WorldSystem::cameraModeFromSettings(savedCamera, camera)));
    _framing = new QComboBox;
    _framing->addItems({tr("Native portrait"), tr("Landscape with blurred background"), tr("Centre crop")});
    _framing->setCurrentIndex(std::clamp(settings.value(QStringLiteral("framing"), 0).toInt(), 0, 2));
    form->addRow(tr("Camera"), _camera);
    form->addRow(tr("Portrait framing"), _framing);
    _cockpit = new QCheckBox(tr("Cockpit instruments"));
    _cockpit->setObjectName(QStringLiteral("replayVideoCockpit"));
    _info = new QCheckBox(tr("INFO overlay"));
    _cockpit->setChecked(settings.value(QStringLiteral("cockpit"), true).toBool());
    _info->setChecked(settings.value(QStringLiteral("info"), false).toBool());
    _flow = new QCheckBox(tr("Aerodynamic visualisation (recorded ambient wind)"));
    form->addRow(tr("Overlays"), row({_cockpit, _info}));
    form->addRow(_flow);
    if (supportsInstrumentOverlays)
    {
        const QString labels[] = {tr("Enlarged PFD"), tr("Enlarged ND"), tr("Enlarged EWD")};
        for (int i = 0; i < 3; ++i)
        {
            _instrumentOverlays[i] = new QCheckBox(labels[i]);
            _instrumentOverlays[i]->setChecked(settings.value(overlayKeys[i], false).toBool());
        }
        form->addRow(tr("Airbus displays"), row({_instrumentOverlays[0], _instrumentOverlays[1], _instrumentOverlays[2]}));
    }
    auto* audio = new QLabel(tr("Silent video · replay audio is unavailable"));
    form->addRow(tr("Audio"), audio);
    _encoder = new QComboBox;
    _encoder->setObjectName(QStringLiteral("replayVideoEncoder"));
    _encoder->addItem(tr("Software · H.264 (libx264)"), QStringLiteral("libx264"));
    _encoder->addItem(tr("NVIDIA · H.264 (NVENC)"), QStringLiteral("h264_nvenc"));
    _encoder->addItem(tr("Intel · H.264 (Quick Sync)"), QStringLiteral("h264_qsv"));
    _encoder->addItem(tr("AMD · H.264 (AMF)"), QStringLiteral("h264_amf"));
    _encoder->setCurrentIndex(std::clamp(settings.value(QStringLiteral("encoder"), 0).toInt(), 0, 3));
    _encoder->setToolTip(tr("Hardware encoding requires a compatible GPU, driver and FFmpeg build. "
                            "Hardware modes use the closest supported quality control."));
    form->addRow(tr("Encoder"), _encoder);
    _ffmpeg = new QLineEdit(settings.value(QStringLiteral("ffmpeg")).toString());
    _ffmpeg->setObjectName(QStringLiteral("replayVideoFFmpeg"));
    _ffmpeg->setPlaceholderText(tr("Use ffmpeg from PATH"));
    auto* locate = new QPushButton(tr("Browse…"));
    form->addRow(tr("FFmpeg executable"), row({_ffmpeg, locate}));
    layout->addWidget(_settingsForm);

    auto* openFolder = new QPushButton(tr("Open Export Folder"));
    _export = new QPushButton(tr("Export"));
    _export->setObjectName(QStringLiteral("primary"));
    _cancel = new QPushButton(tr("Cancel"));
    _progress = new QProgressBar;
    _progress->setRange(0, 100);
    _status = new QLabel;
    _status->setObjectName(QStringLiteral("replayVideoStatus"));
    _status->setTextFormat(Qt::PlainText);
    _status->setWordWrap(true);
    layout->addWidget(_progress);
    layout->addWidget(_status);
    layout->addWidget(row({openFolder, _cancel, _export}));

    const auto directory = settings.value(QStringLiteral("directory"),
        QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).filePath(QStringLiteral("FlightVideos"))).toString();
    _destination->setText(QDir(directory).filePath(QStringLiteral("replay.mp4")));
    const auto updateOptions = [this, hasLeftSeatCockpit] {
        const auto size = resolutions[_resolution->currentIndex()].size;
        _width->setEnabled(!size.isValid());
        _height->setEnabled(!size.isValid());
        _framing->setEnabled((_height->value() > _width->value() && !size.isValid()) || size.height() > size.width());
        const auto mode = static_cast<WorldSystem::CameraMode>(_camera->currentIndex());
        _cockpit->setEnabled(_camera->currentIndex() == mixIndex || mode == WorldSystem::CameraMode::Cockpit ||
                             (hasLeftSeatCockpit && mode == WorldSystem::CameraMode::Passenger));
        for (auto* overlay : _instrumentOverlays)
            if (overlay)
                overlay->setEnabled(_cockpit->isChecked() && _cockpit->isEnabled());
        if (_automaticPath)
            suggestPath();
    };
    for (auto* combo : {_resolution, _fps, _camera})
        connect(combo, &QComboBox::currentIndexChanged, this, updateOptions);
    for (auto* dimension : {_width, _height})
        connect(dimension, &QSpinBox::valueChanged, this, updateOptions);
    connect(_cockpit, &QCheckBox::toggled, this, updateOptions);
    updateOptions();
    connect(_destination, &QLineEdit::textEdited, this, [this] { _automaticPath = false; });
    connect(browse, &QPushButton::clicked, this, [this] {
        const auto path = QFileDialog::getSaveFileName(this, tr("Export MP4"), _destination->text(),
                                                       tr("MP4 video (*.mp4)"), nullptr, QFileDialog::DontConfirmOverwrite);
        if (!path.isEmpty())
        {
            _destination->setText(path);
            _automaticPath = false;
        }
    });
    connect(locate, &QPushButton::clicked, this, [this] {
        const auto path = QFileDialog::getOpenFileName(this, tr("Select FFmpeg"), _ffmpeg->text());
        if (!path.isEmpty())
            _ffmpeg->setText(path);
    });
    connect(openFolder, &QPushButton::clicked, this, [this] {
        const auto folder = QFileInfo(_destination->text()).absolutePath();
        if (!QDir().mkpath(folder) || !QDesktopServices::openUrl(QUrl::fromLocalFile(folder)))
            _status->setText(tr("Could not open %1").arg(folder));
    });
    connect(_export, &QPushButton::clicked, this, [this] { startExport(); });
    connect(_cancel, &QPushButton::clicked, this, [this] { reject(); });
    connect(&_pump, &QTimer::timeout, this, [this] { pump(); });
    connect(&_process, &QProcess::readyReadStandardError, this, [this] { readEncoderErrors(); });
    connect(&_process, &QProcess::bytesWritten, this, [this](qint64) { _activity.restart(); });
    connect(&_process, &QProcess::finished, this, [this](int code, QProcess::ExitStatus status) {
        encoderFinished(code, status);
    });
    connect(&_process, &QProcess::errorOccurred, this, [this](QProcess::ProcessError error) {
        if (error == QProcess::FailedToStart)
            finish(tr("Could not start FFmpeg. %1").arg(_process.errorString()));
        else if (error == QProcess::WriteError)
        {
            _failure = tr("Writing video frames to FFmpeg failed.");
            _process.kill();
        }
    });
}

ReplayVideoExportDialog::~ReplayVideoExportDialog()
{
    abortForShutdown();
}

void ReplayVideoExportDialog::suggestPath()
{
    const auto& preset = resolutions[_resolution->currentIndex()];
    auto suffix = QString::fromLatin1(preset.suffix);
    if (suffix.isEmpty())
        suffix = QStringLiteral("%1x%2_").arg(_width->value()).arg(_height->value());
    auto camera = _camera->currentData().toString();
    camera.remove(QLatin1Char(' '));
    const auto stem = QStringLiteral("%1_%2_%3_%4%5")
        .arg(_prefix, _stamp, camera, suffix, _fps->currentData().toString());
    _destination->setText(unusedFile(QFileInfo(_destination->text()).absoluteDir(), stem));
}

void ReplayVideoExportDialog::startExport()
{
    if (_staging)
        return;
    _options.size = resolutions[_resolution->currentIndex()].size;
    if (!_options.size.isValid())
        _options.size = {_width->value(), _height->value()};
    _options.start = _start->value();
    _options.end = _end->value();
    _options.fps = _fps->currentData().toInt();
    _options.mix = _camera->currentIndex() == mixIndex;
    _options.camera = _options.mix ? WorldSystem::CameraMode::Chase :
                                    static_cast<WorldSystem::CameraMode>(_camera->currentIndex());
    _options.framing = _options.size.height() > _options.size.width()
        ? static_cast<ReplayVideoOptions::Framing>(_framing->currentIndex()) : ReplayVideoOptions::Framing::Native;
    _options.cockpit = _cockpit->isEnabled() && _cockpit->isChecked();
    for (int i = 0; i < 3; ++i)
        _options.instrumentOverlays[i] = _instrumentOverlays[i] && _instrumentOverlays[i]->isEnabled() && _instrumentOverlays[i]->isChecked();
    _options.info = _info->isChecked();
    _options.flow = _flow->isChecked();
    const auto [width, height] = std::pair{_options.size.width(), _options.size.height()};
    if (width % 2 || height % 2 || qint64(width) * height > 8192LL * 4320)
    {
        _status->setText(tr("Use even dimensions and at most 35,389,440 pixels for H.264 export."));
        return;
    }
    if (!std::isfinite(_options.start) || !std::isfinite(_options.end) || _options.end <= _options.start)
    {
        _status->setText(tr("Replay end must be after replay start."));
        return;
    }
    const double frames = (_options.end - _options.start) * _options.fps;
    if (_options.end >= 1e12 || frames >= 1e12)
    {
        _status->setText(tr("This replay range exceeds the export clock limits."));
        return;
    }
    const auto configured = QDir::fromNativeSeparators(_ffmpeg->text().trimmed());
    const QString ffmpeg = configured.contains(QLatin1Char('/'))
        ? QFileInfo(configured).absoluteFilePath()
        : QStandardPaths::findExecutable(configured.isEmpty() ? QStringLiteral("ffmpeg") : configured);
    if (ffmpeg.isEmpty() || !QFileInfo(ffmpeg).isExecutable())
    {
        _status->setText(tr("FFmpeg was not found. Select its executable or add it to PATH."));
        return;
    }
    if (_automaticPath)
        suggestPath();
    const QString destination = _destination->text().trimmed();
    if (destination.isEmpty() || destination.endsWith(QLatin1Char('/')) || destination.endsWith(QLatin1Char('\\')))
    {
        _status->setText(tr("Enter an MP4 filename."));
        return;
    }
    _target = QFileInfo(destination).absoluteFilePath();
    if (!_target.endsWith(QStringLiteral(".mp4"), Qt::CaseInsensitive))
        _target += QStringLiteral(".mp4");
    if (QFileInfo::exists(_target) || QFileInfo(_target).isSymLink())
    {
        _status->setText(tr("That filename already exists. Choose another destination."));
        return;
    }
    const auto folder = QFileInfo(_target).absoluteDir();
    if (!QDir().mkpath(folder.absolutePath()))
    {
        _status->setText(tr("Could not create the export folder."));
        return;
    }
    _staging = std::make_unique<QTemporaryDir>(folder.filePath(QStringLiteral(".flight-video-XXXXXX")));
    if (!_staging->isValid())
    {
        finish(tr("Could not create a temporary export in the destination folder."));
        return;
    }
    const auto error = _capture.begin(_options);
    if (!error.isEmpty())
    {
        finish(error);
        return;
    }
    _rendering = true;

    QSettings settings(QStringLiteral("FlightSimulator"), QStringLiteral("ReplayVideo"));
    settings.setValue(QStringLiteral("directory"), folder.absolutePath());
    settings.setValue(QStringLiteral("ffmpeg"), configured);
    settings.setValue(QStringLiteral("preset"), _resolution->currentIndex());
    settings.setValue(QStringLiteral("width"), _width->value());
    settings.setValue(QStringLiteral("height"), _height->value());
    settings.setValue(QStringLiteral("fps"), _options.fps);
    settings.setValue(QStringLiteral("quality"), _quality->currentIndex());
    settings.setValue(QStringLiteral("mix"), _options.mix);
    if (!_options.mix)
        settings.setValue(QStringLiteral("camera"), _camera->currentIndex());
    settings.setValue(QStringLiteral("framing"), _framing->currentIndex());
    settings.setValue(QStringLiteral("cockpit"), _cockpit->isChecked());
    for (int i = 0; i < 3; ++i)
        if (_instrumentOverlays[i])
            settings.setValue(overlayKeys[i], _instrumentOverlays[i]->isChecked());
    settings.setValue(QStringLiteral("info"), _options.info);
    settings.setValue(QStringLiteral("encoder"), _encoder->currentIndex());

    // Sample the half-open replay interval [start, end) on the output frame grid.
    _frames = std::max<qint64>(1, static_cast<qint64>(std::ceil(frames - 1e-8)));
    _frameIndex = _written = 0;
    _closingPipe = _cancelled = false;
    _failure.clear();
    _encoderErrors.clear();
    _settingsForm->setEnabled(false);
    _export->setEnabled(false);
    _cancel->setText(tr("Cancel"));
    _progress->setValue(0);
    _status->setText(tr("Starting FFmpeg…"));
    _elapsed.start();
    _activity.start();
    const auto encoder = _encoder->currentData().toString();
    const auto quality = _quality->currentData().toString();
    QStringList args{QStringLiteral("-hide_banner"), QStringLiteral("-loglevel"), QStringLiteral("error"),
        QStringLiteral("-nostdin"), QStringLiteral("-n"), QStringLiteral("-f"), QStringLiteral("rawvideo"),
        QStringLiteral("-pixel_format"), QStringLiteral("rgba"),
        QStringLiteral("-video_size"), QStringLiteral("%1x%2").arg(width).arg(height),
        QStringLiteral("-framerate"), QString::number(_options.fps), QStringLiteral("-i"), QStringLiteral("pipe:0"),
        QStringLiteral("-an"), QStringLiteral("-c:v"), encoder};
    switch (_encoder->currentIndex())
    {
    case 1: args << "-rc" << "constqp" << "-qp" << quality; break;
    case 2: args << "-global_quality" << quality; break;
    case 3: args << "-rc" << "cqp" << "-qp_i" << quality << "-qp_p" << quality; break;
    default: args << "-preset" << "medium" << "-crf" << quality; break;
    }
    args << "-vf" << "scale=out_color_matrix=bt709:out_range=tv"
         << "-pix_fmt" << (_encoder->currentIndex() >= 2 ? "nv12" : "yuv420p")
         << "-colorspace" << "bt709" << "-color_primaries" << "bt709" << "-color_trc" << "iec61966-2-1"
         << "-color_range" << "tv" << "-fps_mode" << "cfr" << "-movflags" << "+faststart"
         << _staging->filePath(QStringLiteral("video.mp4"));
    _process.setStandardOutputFile(QProcess::nullDevice());
    _pump.start(5);
    _process.start(ffmpeg, args);
}

void ReplayVideoExportDialog::pump()
{
    constexpr qint64 chunk = 4 * 1024 * 1024;
    if (_staging && !_cancelled && _failure.isEmpty() && _activity.elapsed() > 120000)
    {
        _failure = tr("FFmpeg stopped responding.");
        _process.kill();
        return;
    }
    if (_process.state() != QProcess::Running || _cancelled || _closingPipe || !_failure.isEmpty()
        || _process.bytesToWrite() >= chunk)
        return;

    if (_frame.isNull())
    {
        if (_frameIndex == _frames)
        {
            _closingPipe = true;
            _activity.restart();
            _process.closeWriteChannel();
            showProgress();
            return;
        }
        if (_process.bytesToWrite() > 0)
            return;
        const double seconds = _options.start + static_cast<double>(_frameIndex) / _options.fps;
        const auto camera = _options.mix ? mixCamera(_frameIndex, _frames, _options.fps) : _options.camera;
        _frame = _capture.frame(seconds, camera, _failure);
        if (!_failure.isEmpty())
        {
            _process.kill();
            return;
        }
        if (_frame.isNull())
        {
            _status->setText(tr("Waiting for aircraft scenery to finish loading…"));
            return;
        }
        if (_frame.size() != _options.size || _frame.format() != QImage::Format_RGBA8888 ||
            _frame.bytesPerLine() != _frame.width() * 4)
        {
            _failure = tr("OpenGL returned an invalid frame buffer.");
            _process.kill();
            return;
        }
        _written = 0;
        _activity.restart();
    }
    // Keep at most one image plus at most two pipe chunks in memory.
    const auto bytes = _process.write(reinterpret_cast<const char*>(_frame.constBits()) + _written,
                                      std::min(chunk, static_cast<qint64>(_frame.sizeInBytes()) - _written));
    if (bytes < 0)
    {
        _failure = tr("FFmpeg stopped accepting video frames.");
        _process.kill();
        return;
    }
    _written += bytes;
    if (_written == _frame.sizeInBytes())
    {
        _frame = {};
        ++_frameIndex;
        showProgress();
    }
}

void ReplayVideoExportDialog::showProgress()
{
    _progress->setValue(static_cast<int>(std::min<qint64>(99, 100 * _frameIndex / _frames)));
    const auto elapsed = _elapsed.elapsed();
    const auto remaining = _frameIndex > 0 ? (elapsed / 1000.0) * (_frames - _frameIndex) / _frameIndex : 0;
    _status->setText(_closingPipe ? tr("Finalising MP4 · %1 elapsed").arg(clockLabel(elapsed / 1000))
        : tr("Frame %1 of %2 · %3 elapsed · %4 remaining")
            .arg(_frameIndex).arg(_frames).arg(clockLabel(elapsed / 1000), clockLabel(static_cast<qint64>(remaining))));
}

void ReplayVideoExportDialog::readEncoderErrors()
{
    _encoderErrors = (_encoderErrors + QString::fromLocal8Bit(_process.readAllStandardError())).right(1600);
}

void ReplayVideoExportDialog::encoderFinished(int exitCode, QProcess::ExitStatus status)
{
    if (!_staging)
        return;
    readEncoderErrors();
    if (_cancelled)
    {
        finish(tr("Export cancelled."));
        return;
    }
    if (!_closingPipe || status != QProcess::NormalExit || exitCode != 0)
    {
        QString message = _failure.isEmpty() ? tr("FFmpeg could not encode the video.") : _failure;
        if (!_encoderErrors.trimmed().isEmpty())
            message += QLatin1Char('\n') + _encoderErrors.trimmed();
        finish(message);
        return;
    }
    const auto stagingFile = _staging->filePath(QStringLiteral("video.mp4"));
    if (QFileInfo(stagingFile).size() <= 0 || !QFile::rename(stagingFile, _target))
    {
        finish(tr("Could not publish the MP4. Check available space and whether the destination already exists."));
        return;
    }
    finish(tr("Saved %1").arg(QDir::toNativeSeparators(_target)));
    _progress->setValue(100);
    _cancel->setText(tr("Close"));
}

void ReplayVideoExportDialog::stopCapture()
{
    if (_rendering)
    {
        _capture.end();
        _rendering = false;
    }
}

void ReplayVideoExportDialog::finish(const QString& message)
{
    _pump.stop();
    stopCapture();
    _frame = {};
    _staging.reset();
    _settingsForm->setEnabled(true);
    _export->setEnabled(true);
    _status->setText(message);
}

void ReplayVideoExportDialog::reject()
{
    if (!_staging)
    {
        QDialog::reject();
        return;
    }
    _cancelled = true;
    _pump.stop();
    stopCapture();
    _status->setText(tr("Cancelling export…"));
    if (_process.state() != QProcess::NotRunning)
        _process.kill();
    else
        finish(tr("Export cancelled."));
}

void ReplayVideoExportDialog::abortForShutdown()
{
    _pump.stop();
    _process.disconnect(this);
    if (_process.state() != QProcess::NotRunning)
    {
        _process.kill();
        _process.waitForFinished(2000);
    }
    stopCapture();
    _staging.reset();
}
