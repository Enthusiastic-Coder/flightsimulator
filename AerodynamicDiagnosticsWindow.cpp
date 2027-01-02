#include "stdafx.h"
#include "SimulationTiming.h"
#include "AerodynamicDiagnosticsWindow.h"
#include "StuntRoad.h"
#include "RotationPanel.h"
#include "AudiA8RigidBody.h"
#include <QSignalBlocker>
#include <QTimer>
#include "StructuralContact.h"
#include "CircularTelemetry.h"
#include "WheelStudy.h"
#include <QPainter>
#include "AeroFlowPanel.h"
#include "A320CalibrationPanel.h"
#include "FlightCalibrationPanel.h"
#include "AircraftMassProperties.h"
#include "AircraftWheelStaticSupport.h"
#include "SR22RigidBody.h"
#include <QPlainTextEdit>
#include <QScrollBar>
#include "BA320RigidBody.h"
#include "BA380RigidBody.h"
#include "HarrierRigidBody.h"
#include "QtSimulatorWindow.h"
#include "ReplayLibrary.h"
#include "SimulatorShortcuts.h"
#include "SR22RigidBody.h"

#include <QCheckBox>
#include <QComboBox>
#include "IntegratedContact.h"
#include <QDateTime>
#include <QDesktopServices>
#include <QDoubleSpinBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <limits>
#include <QFontDatabase>
#include <QGridLayout>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QHideEvent>
#include <QKeySequence>
#include <QLabel>
#include <QLocale>
#include <QMessageBox>
#include "SuspensionClock.h"
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QProgressBar>
#include <QCoreApplication>
#include <QProcess>
#include <QPushButton>
#include <QSaveFile>
#include <QScrollArea>
#include <QShortcut>
#include <QShowEvent>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QStandardPaths>
#include <QStringList>
#include <QTabWidget>
#include <QTableWidget>
#include <QUrl>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <utility>
#include <vector>

namespace
{
const QColor accent(105, 219, 234);
const QColor ink(224, 233, 244);
const QColor muted(161, 180, 198);
const QColor rule(50, 72, 92);
const QColor green(124, 223, 177);
const QColor amber(247, 185, 114);
const QColor red(255, 135, 144);
const QStringList configurations{"0", "1", "1+F", "2", "3", "FULL"};
const QString unavailable = QStringLiteral("—");
constexpr double knotsPerMps = 1.0 / 0.514444444444;
constexpr double degreesPerRad = 180.0 / 3.141592653589793;

QString number(double value, int precision = 2)
{
    return std::isfinite(value) ? QString::number(value, 'f', precision) : unavailable;
}

QString signedNumber(double value, int precision = 2)
{
    if (!std::isfinite(value))
        return unavailable;
    return (value >= 0 && !std::signbit(value) ? QStringLiteral("+") : QString()) + number(value, precision);
}

QString vectorText(const Vector3D& v, int precision = 2)
{
    return QStringLiteral("%1  %2  %3").arg(signedNumber(v.x, precision).rightJustified(7),
                                           signedNumber(v.y, precision).rightJustified(7),
                                           signedNumber(v.z, precision).rightJustified(7));
}

const DiagnosticComponent& component(const AerodynamicSnapshot& sample, ForceGroup group)
{
    return sample.components[static_cast<std::size_t>(group)];
}

Vector3D representativePoint(const DiagnosticComponent& c)
{
    return c.positionWeight > 0 ? c.positionSum * (1.0 / c.positionWeight) : Vector3D();
}

DiagnosticWrench subtotal(const AerodynamicSnapshot& sample, std::initializer_list<ForceGroup> groups)
{
    DiagnosticWrench result;
    for (const auto group : groups)
    {
        result.force += component(sample, group).wrench.force;
        result.moment += component(sample, group).wrench.moment;
    }
    return result;
}

QLabel* heading(const QString& text, QVBoxLayout* layout)
{
    auto* label = new QLabel(text);
    label->setProperty("role", "heading");
    layout->addWidget(label);
    return label;
}

QLabel* note(const QString& text, QVBoxLayout* layout)
{
    auto* label = new QLabel(text);
    label->setTextFormat(Qt::PlainText);
    label->setWordWrap(true);
    label->setStyleSheet("color: #a1b4c6");
    layout->addWidget(label);
    return label;
}

void status(QLabel* label, const QString& text, const QColor& color)
{
    const auto style = QStringLiteral("color: %1").arg(color.name());
    if (label->styleSheet() != style)
        label->setStyleSheet(style);
    if (label->text() != text)
        label->setText(text);
}

QVBoxLayout* page(QTabWidget* tabs, const QString& title)
{
    auto* scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto* content = new QWidget;
    auto* layout = new QVBoxLayout(content);
    layout->setContentsMargins(16, 14, 16, 16);
    layout->setSpacing(10);
    scroll->setWidget(content);
    tabs->addTab(scroll, title);
    return layout;
}

QVBoxLayout* section(QLayout* layout, const QString& title)
{
    auto* panel = new QFrame;
    panel->setProperty("role", "panel");
    layout->addWidget(panel);
    auto* contents = new QVBoxLayout(panel);
    contents->setContentsMargins(12, 10, 12, 10);
    contents->setSpacing(7);
    heading(title, contents);
    return contents;
}

QTableWidget* table(QVBoxLayout* layout, const QStringList& columns, int rows,
                    int minimumColumnWidth = 78, int firstColumnWidth = 130)
{
    auto* widget = new QTableWidget(rows, static_cast<int>(columns.size()));
    widget->setHorizontalHeaderLabels(columns);
    widget->verticalHeader()->hide();
    widget->verticalHeader()->setDefaultSectionSize(26);
    widget->horizontalHeader()->setMinimumSectionSize(minimumColumnWidth);
    widget->horizontalHeader()->setFixedHeight(28);
    widget->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    widget->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Fixed);
    widget->horizontalHeader()->resizeSection(0, firstColumnWidth);
    widget->setEditTriggers(QAbstractItemView::NoEditTriggers);
    widget->setSelectionMode(QAbstractItemView::NoSelection);
    widget->setFocusPolicy(Qt::NoFocus);
    widget->setAlternatingRowColors(true);
    widget->setShowGrid(false);
    widget->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    // Keep the page in charge of vertical scrolling and leave room for wide tables.
    widget->setFixedHeight(28 + rows * 26 + 20);
    layout->addWidget(widget);
    return widget;
}

void row(QTableWidget* table, int index, const QStringList& values, bool numeric = true)
{
    for (int column = 0; column < values.size(); ++column)
    {
        auto* cell = table->item(index, column);
        if (!cell)
        {
            cell = new QTableWidgetItem;
            if (numeric && column > 0)
            {
                cell->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
                cell->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
                cell->setForeground(accent);
            }
            table->setItem(index, column, cell);
        }
        if (cell->text() != values[column])
            cell->setText(values[column]);
    }
}

class SignedBars final : public QWidget
{
public:
    explicit SignedBars(QStringList names) : _names(std::move(names))
    {
        setFixedHeight(31 * static_cast<int>(_names.size()));
    }

    void setValues(std::initializer_list<double> values)
    {
        std::copy(values.begin(), values.end(), _values.begin());
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override
    {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        double range = 1;
        for (int i = 0; i < _names.size(); ++i)
            if (std::isfinite(_values[i]))
                range = std::max(range, std::abs(_values[i]));
        for (int i = 0; i < _names.size(); ++i)
        {
            const int y = 31 * i;
            painter.setFont(font());
            painter.setPen(ink);
            painter.drawText(QRect(0, y, width(), 18), Qt::AlignLeft | Qt::AlignVCenter, _names[i]);
            painter.setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
            const double value = _values[i];
            painter.setPen(accent);
            painter.drawText(QRect(0, y, width(), 18), Qt::AlignRight | Qt::AlignVCenter, signedNumber(value, 1));
            const QRectF track(0, y + 21, width(), 6);
            painter.fillRect(track, QColor(24, 39, 55));
            const double center = track.center().x();
            const double length = std::isfinite(value) ? value / range * (track.width() / 2) : 0;
            painter.fillRect(QRectF(center + std::min(0.0, length), track.y(), std::abs(length), track.height()),
                             length < 0 ? amber : accent);
            painter.setPen(rule);
            painter.drawLine(QPointF(center, track.top() - 2), QPointF(center, track.bottom() + 2));
        }
    }

private:
    QStringList _names;
    std::array<double, 3> _values{};
};

class ForceDiagram final : public QWidget
{
public:
    ForceDiagram() { setMinimumHeight(160); }

    void setSample(const AerodynamicSnapshot& sample)
    {
        _loads.clear();
        _positionRange = _forceRange = 1;
        for (const auto& c : sample.components)
        {
            if (c.positionWeight <= 0)
                continue;
            const auto point = representativePoint(c) - sample.cg;
            const auto force = c.wrench.force;
            _loads.emplace_back(QPointF(-point.z, -point.y), QPointF(-force.z, -force.y));
            _positionRange = std::max({_positionRange, std::abs(point.z), std::abs(point.y)});
            _forceRange = std::max(_forceRange, std::hypot(force.z, force.y));
        }
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override
    {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.fillRect(rect(), QColor(20, 32, 45));
        const QPointF cg = rect().center();
        painter.setPen(rule);
        painter.drawLine(QPointF(0, cg.y()), QPointF(width(), cg.y()));
        painter.drawLine(QPointF(cg.x(), 0), QPointF(cg.x(), height()));
        painter.setPen(muted);
        painter.drawEllipse(cg, 3, 3);
        painter.drawText(cg + QPointF(7, 15), tr("CG"));
        const double extent = std::min(width(), height());
        for (const auto& [position, force] : _loads)
        {
            const auto start = cg + position * (extent * .26 / _positionRange);
            const auto arrow = force * (extent * .17 / _forceRange);
            const double length = std::hypot(arrow.x(), arrow.y());
            if (length < 1)
                continue;
            const auto tip = start + arrow;
            painter.setPen(force.y() <= 0 ? accent : amber);
            painter.drawLine(start, tip);
            if (length >= 5)
            {
                const auto unit = arrow / length;
                const QPointF perpendicular(-unit.y(), unit.x());
                painter.drawLine(tip, tip - unit * 5 + perpendicular * 2.5);
                painter.drawLine(tip, tip - unit * 5 - perpendicular * 2.5);
            }
        }
    }

private:
    std::vector<std::pair<QPointF, QPointF>> _loads;
    double _positionRange = 1, _forceRange = 1;
};

QString keyText(Qt::Key key, Qt::KeyboardModifiers modifiers = {})
{
    return QKeySequence(QKeyCombination(modifiers, key)).toString(QKeySequence::NativeText);
}

enum Tab { Overview, Forces, Engines, Recordings, Controls, MouseControls, Performance, Spoilers, MassPropertyTab, RotationTab, GroundPhysicsTab, FlightControlTab, CalibrationTab, AtmosphereTab };
}

class MouseResponsePlot final : public QWidget
{
public:
    MouseResponsePlot()
    {
        setMinimumSize(310, 180);
        setMouseTracking(true);
    }

    void setSettings(MouseJoystickSettings settings)
    {
        _settings = settings;
        update();
    }

    void setLiveInput(std::optional<MouseJoystickInput> input)
    {
        _live = input;
        update();
    }

protected:
    void mouseMoveEvent(QMouseEvent* event) override
    {
        const auto plot = plotRect();
        _preview = plot.contains(event->position())
            ? std::optional<double>(2.0 * (event->position().x() - plot.left()) / plot.width() - 1.0)
            : std::nullopt;
        update();
    }

    void leaveEvent(QEvent*) override
    {
        _preview.reset();
        update();
    }

    void paintEvent(QPaintEvent*) override
    {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        const auto plot = plotRect();
        const auto point = [&plot](double input, double command) {
            return QPointF(plot.center().x() + input * plot.width() / 2.0,
                           plot.center().y() - command * plot.height() / 2.0);
        };
        painter.setPen(rule);
        painter.drawRect(plot);
        painter.fillRect(QRectF(point(-_settings.deadzone, 1.0), point(_settings.deadzone, -1.0)), QColor(50, 72, 92, 100));
        painter.drawLine(point(-1, 0), point(1, 0));
        painter.drawLine(point(0, -1), point(0, 1));
        painter.setPen(muted);
        painter.drawText(QPointF(4, 15), tr("Command"));
        const QRectF inputLabels(plot.left(), plot.bottom() + 3, plot.width(), 20);
        painter.drawText(inputLabels, Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("−1"));
        painter.drawText(inputLabels, Qt::AlignCenter, tr("Mouse input"));
        painter.drawText(inputLabels, Qt::AlignRight | Qt::AlignVCenter, QStringLiteral("+1"));

        QPainterPath roll, pitch;
        roll.moveTo(point(-1, -1));
        pitch.moveTo(point(-1, -1));
        for (int i = 1; i <= 160; ++i)
        {
            const double input = i / 80.0 - 1.0;
            const auto command = _settings.map({input, input});
            roll.lineTo(point(input, command.roll));
            pitch.lineTo(point(input, command.pitch));
        }
        painter.setPen(QPen(accent, 2));
        painter.drawPath(roll);
        painter.drawText(QPointF(plot.right() - 100, 15), tr("Roll"));
        painter.setPen(QPen(amber, 2));
        painter.drawPath(pitch);
        painter.drawText(QPointF(plot.right() - 54, 15), tr("Pitch"));

        if (_preview)
        {
            const double input = *_preview;
            const auto command = _settings.map({input, input});
            painter.setPen(QPen(muted, 1, Qt::DashLine));
            painter.drawLine(point(input, -1), point(input, 1));
            painter.setPen(ink);
            painter.drawText(QPointF(plot.left(), height() - 5), tr("Preview %1   Roll %2   Pitch %3")
                .arg(signedNumber(input, 3), signedNumber(command.roll, 3), signedNumber(command.pitch, 3)));
        }
        else if (_live)
        {
            painter.setPen(Qt::NoPen);
            painter.setBrush(accent);
            painter.drawEllipse(point(_live->normalised.roll, _live->processed.roll), 4, 4);
            painter.setBrush(amber);
            painter.drawEllipse(point(_live->normalised.pitch, _live->processed.pitch), 4, 4);
        }
    }

private:
    QRectF plotRect() const { return QRectF(rect()).adjusted(12, 22, -12, -43); }
    MouseJoystickSettings _settings;
    std::optional<MouseJoystickInput> _live;
    std::optional<double> _preview;
};

AerodynamicDiagnosticsWindow::AerodynamicDiagnosticsWindow(QtSimulatorWindow& simulator, Aircraft aircraft,
    std::function<JSONRigidBody*()> focusedBody, std::function<QString()> airportCode, QString directory,
    std::function<void()> exportVideo, ApplyTrim applyTrim,
    std::function<QString(const ReplayLibrary::Entry&)> loadReplay, std::function<void()> toggleMemoryReplay)
    : _simulator(simulator), _aircraft(std::move(aircraft)), _focusedBody(std::move(focusedBody)),
      _airportCode(std::move(airportCode)), _exportVideo(std::move(exportVideo)), _loadReplay(std::move(loadReplay)),
      _toggleMemoryReplay(std::move(toggleMemoryReplay)), _directory(std::move(directory))
{
    setWindowTitle(tr("FlightSimulator | Aerodynamic diagnostics"));
    setWindowModality(Qt::NonModal);
    resize(1120, 760);
    setMinimumSize(720, 470);
    setStyleSheet(R"(
        QWidget { background: #101925; color: #e0e9f4; }
        QFrame[role="panel"] { background: #172432; border: 1px solid #293c50; border-radius: 6px; }
        QFrame[role="panel"] QLabel { background: transparent; }
        QLabel[role="heading"] { color: #a9c4d9; font-weight: 600; }
        QTabWidget::pane { border: 1px solid #293c50; }
        QTabBar::tab {
            background: #172432; color: #a1b4c6; padding: 9px 13px;
            border: 1px solid #293c50; border-bottom: 2px solid transparent;
        }
        QTabBar::tab:selected { background: #223448; color: #9be8f1; border-bottom: 2px solid #69dbea; }
        QTabBar::tab:hover:!selected { background: #203144; }
        QTableWidget { background: #14202d; alternate-background-color: #1a2a3a; border: none; }
        QHeaderView::section { background: #223448; color: #bdcede; padding: 4px; border: none; }
        QPushButton {
            background: #21364a; border: 1px solid #48637a; border-radius: 4px;
            padding: 6px 11px;
        }
        QPushButton:hover { background: #304b66; }
        QPushButton:disabled { color: #788796; border-color: #293c50; }
    )");
    if (_directory.isEmpty())
    {
        const auto documents = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation);
        _directory = QDir(documents.isEmpty() ? QDir::homePath() : documents).filePath(QStringLiteral("FlightDiagnostics"));
    }
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(12, 12, 12, 12);
    _tabs = new QTabWidget;
    layout->addWidget(_tabs);
    buildOverview();
    buildForces();
    buildEngines();
    buildRecordings();
    buildControls();
    buildMouseControls();
    buildPerformance();
    buildSpoilers();
    buildMassProperties();
    buildGroundPhysics();
    buildFlightControl();
    auto* calibration = new QTabWidget(_tabs);
    const auto recordings = [this] { return _directory; };
    calibration->addTab(new A320CalibrationPanel(recordings, std::move(applyTrim)), QStringLiteral("A320"));
    calibration->addTab(new FlightCalibrationPanel(FlightCalibration::Aircraft::A380, recordings, _simulator), QStringLiteral("A380"));
    calibration->addTab(new FlightCalibrationPanel(FlightCalibration::Aircraft::SR22, recordings, _simulator), QStringLiteral("SR22"));
    _tabs->addTab(calibration, tr("Flight Calibration"));
    buildAtmosphere();
    _flowPage=new AeroFlowPanel(_simulator,_tabs);
    _tabs->addTab(_flowPage,tr("Wind Tunnel"));
#include "ProvingPanel.inl"
    connect(_tabs, &QTabWidget::currentChanged, this, [this](int index) {
        _simulator.setGpuPerformanceEnabled(isVisible() && index == Performance);
        refreshActiveTab();
        if (index == Recordings)
            refreshLibrary();
    });

    auto* shortcut = new QShortcut(QKeySequence(SimulatorShortcuts::diagnostics), this);
    shortcut->setAutoRepeat(false);
    connect(shortcut, &QShortcut::activated, this, &QWidget::hide);
    auto* recordShortcut = new QShortcut(QKeySequence(QKeyCombination(SimulatorShortcuts::csvModifier,
                                                                      SimulatorShortcuts::csvRecord)), this);
    recordShortcut->setContext(Qt::WindowShortcut);
    recordShortcut->setAutoRepeat(false);
    connect(recordShortcut, &QShortcut::activated, &_simulator, &QtSimulatorWindow::toggleFlightRecording);
    _timer.setInterval(100);
    connect(&_timer, &QTimer::timeout, this, [this] { poll(); });
}

void AerodynamicDiagnosticsWindow::showEvent(QShowEvent* event)
{
    QWidget::showEvent(event);
    _simulator.setGpuPerformanceEnabled(_tabs->currentIndex() == Performance);
    refreshActiveTab();
    updatePolling();
}

void AerodynamicDiagnosticsWindow::hideEvent(QHideEvent* event)
{
    _simulator.setGpuPerformanceEnabled(false);
    clearSnapshot();
    QWidget::hideEvent(event);
    updatePolling();
    _simulator.requestActivate();
}

void AerodynamicDiagnosticsWindow::clearSnapshot()
{
    _sample.reset();
    _sampleBody = nullptr;
    if (isVisible())
        refreshActiveTab();
}

void AerodynamicDiagnosticsWindow::poll()
{
    if (isRecording() && (_focusedBody() != _recordingBody ||
        _recordingBody->getState() != (_nativeRecording ? JSONRigidBody::STATE::RECORDING : JSONRigidBody::STATE::NORMAL)))
        stopRecording();

    const bool performanceTab = _tabs->currentIndex() == Performance;
    auto* body = !performanceTab || _csv.isOpen() ? _aircraft({}) : nullptr;
    std::optional<AerodynamicSnapshot> sample;
    if (body && _simulator.isRunning() && body->getState() != JSONRigidBody::STATE::PLAYBACK)
    {
        sample = body->consumeAerodynamicSnapshot();
        body->requestAerodynamicSnapshot();
    }
    if (sample && _csv.isOpen() && !writeCsv(*sample))
        handleCsvWriteFailure(tr("Could not write CSV data."));
    if (_csv.isOpen() && _bufferTime.elapsed() >= 1000 && !flushCsv())
        handleCsvWriteFailure(tr("Could not flush CSV data."));
    if (isRecording() && !_simulator.isRunning())
    {
        const auto seconds = _recordingTime.elapsed() / 1000;
        if (seconds != _lastToolbarSecond)
            _simulator.requestUpdate();
        _lastToolbarSecond = seconds;
    }
    if (isVisible())
    {
        _sampleBody = sample ? body : nullptr;
        _sample = std::move(sample);
        if (!performanceTab || !_performanceRefresh.isValid() || _performanceRefresh.elapsed() >= 250)
            refreshActiveTab();
    }
}

void AerodynamicDiagnosticsWindow::updatePolling()
{
    if (isVisible() || isRecording())
    {
        if (!_timer.isActive())
            _timer.start();
    }
    else
        _timer.stop();
}

void AerodynamicDiagnosticsWindow::buildOverview()
{
    auto* root = page(_tabs, tr("Overview"));
    _overviewStatus = heading({}, root);
    _overviewData = new QWidget;
    root->addWidget(_overviewData);
    auto* grid = new QGridLayout(_overviewData);
    grid->setContentsMargins(0, 0, 0, 0);
    grid->setSpacing(10);
    grid->setColumnStretch(0, 1);
    grid->setColumnStretch(1, 1);
    auto* left = new QVBoxLayout;
    auto* right = new QVBoxLayout;
    grid->addLayout(left, 0, 0);
    grid->addLayout(right, 0, 1);
    _flight = table(section(left, tr("Flight state")), {tr("Quantity"), tr("Value")}, 8, 120, 170);
    _atmosphere = table(section(left, tr("Atmosphere and mass")), {tr("Quantity"), tr("Value")}, 5, 180, 160);
    _configuration = table(section(right, tr("Configuration and trim")),
                           {tr("Quantity"), tr("Value")}, 10, 130, 190);
    left->addStretch();
    right->addStretch();
    auto* envelope = section(root, tr("Airbus PFD speed envelope"));
    _envelopePanel = envelope->parentWidget();
    _alphaAdvisory = new QCheckBox(tr("Show alpha advisory bands"));
    connect(_alphaAdvisory, &QCheckBox::toggled, this, [this](bool enabled) {
        if (const auto aircraft = _simulator.flightEnvelopeAircraft())
            _simulator.setAlphaAdvisory(*aircraft, enabled);
    });
    envelope->addWidget(_alphaAdvisory);
    note(tr("Speed tape values are simulator estimates. Configure simulator Normal Law independently under Flight Controls."), envelope);
    _envelopeTable = table(envelope, {tr("Quantity"), tr("Value")}, 16, 140, 215);
    root->addStretch();
}

void AerodynamicDiagnosticsWindow::buildForces()
{
    auto* root = page(_tabs, tr("Forces and Moments"));
    _forceStatus = heading({}, root);
    _forceData = new QWidget;
    root->addWidget(_forceData);
    auto* contents = new QVBoxLayout(_forceData);
    contents->setContentsMargins(0, 0, 0, 0);
    auto* plots = new QHBoxLayout;
    contents->addLayout(plots);
    const auto bars = [&](const QString& title, const QStringList& names) {
        auto* plot = new SignedBars(names);
        section(plots, title)->addWidget(plot);
        return plot;
    };
    _pitchBars = bars(tr("Pitch contributions (kN·m)"), {tr("Wing"), tr("Tail"), tr("Engines")});
    _forceBars = bars(tr("Net force (kN)"), {tr("X · side"), tr("Y · vertical"), tr("Z · aft")});
    _momentBars = bars(tr("Net moment (kN·m)"), {tr("X · pitch"), tr("Y · yaw"), tr("Z · roll")});

    auto* componentSection = section(contents, tr("Component loads"));
    _components = table(componentSection, {tr("Component"), tr("Force XYZ (kN)"), tr("Moment XYZ (kN·m)"),
        tr("Intrinsic Cm XYZ (kN·m)"), tr("Lift / drag (kN)"), tr("Point XYZ (m)")},
        static_cast<int>(forceGroupNames.size()), 168, 150);
    note(tr("Points use the body origin. Moments are about the CG. Subtract intrinsic Cm from total moment for the force-arm contribution."),
         componentSection);
    auto* distribution = section(contents, tr("Force distribution · Side view, nose right"));
    _forceDiagram = new ForceDiagram;
    distribution->addWidget(_forceDiagram);
    auto* balanceSection = section(contents, tr("Balance and reconciliation"));
    _limiter = heading({}, balanceSection);
    _balance = table(balanceSection, {tr("Contribution"), tr("Force XYZ (kN)"), tr("Moment XYZ (kN·m)")}, 9, 180, 160);
    note(tr("Axes are +X right, +Y up and −Z forward. Positive moments are nose up (X), nose left (Y) and right wing up (Z)."),
         balanceSection);
    _tail = table(section(contents, tr("Horizontal tail airflow")),
        {tr("Surface"), tr("Induced airflow XYZ (m/s)"), tr("Effective AoA (°)")}, 2, 185);
    root->addStretch();
}

void AerodynamicDiagnosticsWindow::buildEngines()
{
    auto* root = page(_tabs, tr("Engines"));
    root->setSizeConstraint(QLayout::SetMinimumSize);
    auto* panel = section(root, tr("Engine state"));
    _engineStatus = heading({}, panel);
    _engineTable = table(panel, {tr("Engine"), tr("Lever (%)"), tr("Target N1 (%)"), tr("N1 (%)"), tr("N2 (%)"),
        tr("N3 (%)"), tr("RPM"), tr("Thrust (kN)"), tr("Mx (kN·m)")}, 4, 95, 96);
    note(tr("Pitch moment comes from the live A320 aerodynamic snapshot. An em dash indicates unavailable or inapplicable data."), panel);
    auto* hover=section(root,tr("Harrier Hover Assistance"));
    _harrierHoverPanel=hover->parentWidget();
    auto* propulsion=section(root,tr("Harrier propulsion"));
    _harrierPropulsionPanel=propulsion->parentWidget();
    _harrierPropulsionStatus=note({},propulsion);
    _harrierPropulsionStatus->setObjectName("harrierPropulsionStatus");
    _harrierPropulsionStatus->setTextInteractionFlags(Qt::TextSelectableByMouse);
    auto* command=new QHBoxLayout;
    propulsion->addLayout(command);
    _harrierNozzleCommand=new QDoubleSpinBox;
    _harrierNozzleCommand->setObjectName("harrierNozzleCommand");
    _harrierNozzleCommand->setRange(HarrierJSONRigidBody::minimumNozzleDegrees,HarrierJSONRigidBody::maximumNozzleDegrees);
    _harrierNozzleCommand->setSuffix(tr("°"));
    _harrierNozzleApply=new QPushButton(tr("Command nozzle angle"));
    _harrierNozzleApply->setObjectName("harrierNozzleApply");
    command->addWidget(_harrierNozzleCommand);
    command->addWidget(_harrierNozzleApply);
    command->addStretch();
    connect(_harrierNozzleApply,&QPushButton::clicked,this,[this] {
        if (auto* harrier=dynamic_cast<HarrierJSONRigidBody*>(_focusedBody()))
            harrier->commandLiveNozzleDegrees(float(_harrierNozzleCommand->value()));
        refreshEngines();
    });
    _harrierNozzles=table(propulsion,{tr("Nozzle"),tr("Station XYZ (m)"),tr("Thrust (kN)"),
        tr("Force XYZ (kN)"),tr("Moment XYZ (kN·m)")},4,98,118);
    _harrierNozzles->setObjectName("harrierNozzleForces");
    _harrierReactionStatus=note({},propulsion);
    _harrierReactionStatus->setObjectName("harrierReactionStatus");
    _harrierReactionStatus->setTextInteractionFlags(Qt::TextSelectableByMouse);
    _harrierReactionJets=table(propulsion,{tr("Reaction element"),tr("Request (N)"),tr("Delivered (N)"),
        tr("Force XYZ (N)"),tr("Moment XYZ (N·m)")},5,98,140);
    _harrierReactionJets->setObjectName("harrierReactionForces");
    heading(tr("Harrier flight assistance"),propulsion);
    auto* assistance=new QHBoxLayout;
    propulsion->addLayout(assistance);
    _harrierAssistanceMode=new QComboBox;
    _harrierAssistanceMode->setObjectName("harrierAssistanceMode");
    _harrierAssistanceMode->setAccessibleName(tr("Harrier assistance mode"));
    _harrierAssistanceMode->addItems({tr("Stage 5"),tr("Rate Stabilisation"),tr("Attitude Hold"),
        tr("Vertical Speed Hold"),tr("Altitude Hold"),tr("Hover Assistance"),tr("Vertical Landing")});
    _harrierThrustManagement=new QCheckBox(tr("Manage main-nozzle thrust budget"));
    _harrierThrustManagement->setObjectName("harrierThrustManagement");
    _harrierAssistanceReset=new QPushButton(tr("Reset assistance state"));
    _harrierAssistanceReset->setObjectName("harrierAssistanceReset");
    assistance->addWidget(_harrierAssistanceMode);
    assistance->addWidget(_harrierThrustManagement);
    assistance->addWidget(_harrierAssistanceReset);
    assistance->addStretch();
    _harrierTransition=new QCheckBox(tr("Enable transition control blending"));
    _harrierTransition->setObjectName("harrierTransitionEnabled");
    propulsion->addWidget(_harrierTransition);
    _harrierTransitionStatus=note({},propulsion);
    _harrierTransitionStatus->setObjectName("harrierTransitionStatus");
    _harrierTransitionStatus->setTextInteractionFlags(Qt::TextSelectableByMouse);
    _harrierAssistanceStatus=note({},propulsion);
    _harrierAssistanceStatus->setObjectName("harrierAssistanceStatus");
    _harrierAssistanceStatus->setTextInteractionFlags(Qt::TextSelectableByMouse);
    const auto liveHarrier=[this] {
        auto* harrier=dynamic_cast<HarrierJSONRigidBody*>(_focusedBody());
        return harrier && harrier->getState()!=JSONRigidBody::STATE::PLAYBACK ? harrier : nullptr;
    };
    connect(_harrierTransition,&QCheckBox::toggled,this,[liveHarrier](bool enabled) {
        if (auto* harrier=liveHarrier())
            harrier->_engineFG.transitionEnabled=enabled;
    });
    connect(_harrierAssistanceMode,&QComboBox::currentIndexChanged,this,[this,liveHarrier](int mode) {
        if (auto* harrier=liveHarrier(); harrier && mode>=0)
        {
            auto& feeder=harrier->_engineFG;
            feeder.assistanceMode=HarrierAssistance::Mode(std::min(mode,2));
            feeder.hoverSettings.mode=HarrierHover::Mode(std::max(0,mode-2));
            if (mode!=6)
                feeder.hoverSettings.landingArmed=false;
        }
        refreshEngines();
    });
    connect(_harrierThrustManagement,&QCheckBox::toggled,this,[liveHarrier](bool enabled) {
        if (auto* harrier=liveHarrier())
            harrier->_engineFG.manageReactionBudget=enabled;
    });
    connect(_harrierAssistanceReset,&QPushButton::clicked,this,[liveHarrier] {
        if (auto* harrier=liveHarrier())
        {
            harrier->_engineFG.resetAssistance();
            harrier->_engineFG.resetHover();
            harrier->_engineFG.hoverSettings.altitude.reset();
        }
    });
    auto* hoverControls=new QHBoxLayout;
    hover->addLayout(hoverControls);
    const auto target=[&](QString title,const char* name,double low,double high,QString suffix,double value) {
        hoverControls->addWidget(new QLabel(title));
        auto* spin=new QDoubleSpinBox;
        spin->setObjectName(name);
        spin->setRange(low,high);
        spin->setSuffix(suffix);
        spin->setValue(value);
        hoverControls->addWidget(spin);
        return spin;
    };
    _harrierVerticalTarget=target(tr("Vertical speed"),"harrierVerticalTarget",-1.5,1.5,tr(" m/s"),0);
    _harrierAltitudeTarget=target(tr("Altitude MSL"),"harrierAltitudeTarget",-100,6000,tr(" m"),0);
    _harrierDescentRate=target(tr("Landing descent"),"harrierDescentRate",.25,1.,tr(" m/s"),.5);
    auto* hoverActions=new QHBoxLayout;
    hover->addLayout(hoverActions);
    _harrierPositionHold=new QCheckBox(tr("Position hold"));
    _harrierPositionHold->setObjectName("harrierPositionHold");
    _harrierLandingArmed=new QCheckBox(tr("Arm landing descent"));
    _harrierLandingArmed->setObjectName("harrierLandingArmed");
    _harrierCaptureHover=new QPushButton(tr("Capture current position and altitude"));
    _harrierCaptureHover->setObjectName("harrierCaptureHover");
    _harrierCancelLanding=new QPushButton(tr("Cancel landing"));
    _harrierCancelLanding->setObjectName("harrierCancelLanding");
    hoverActions->addWidget(_harrierPositionHold);
    hoverActions->addWidget(_harrierLandingArmed);
    hoverActions->addWidget(_harrierCaptureHover);
    hoverActions->addWidget(_harrierCancelLanding);
    hoverActions->addStretch();
    _harrierHoverStatus=note({},hover);
    _harrierHoverStatus->setObjectName("harrierHoverStatus");
    _harrierHoverStatus->setTextInteractionFlags(Qt::TextSelectableByMouse);
    for (auto* reading:{_harrierPropulsionStatus,_harrierReactionStatus,_harrierAssistanceStatus,_harrierHoverStatus,
                       _harrierTransitionStatus})
        reading->setSizePolicy(QSizePolicy::Preferred,QSizePolicy::Minimum);
    connect(_harrierVerticalTarget,&QDoubleSpinBox::valueChanged,this,[liveHarrier](double value) {
        if (auto* jet=liveHarrier()) jet->_engineFG.hoverSettings.verticalSpeed=value;
    });
    connect(_harrierAltitudeTarget,&QDoubleSpinBox::valueChanged,this,[liveHarrier](double value) {
        if (auto* jet=liveHarrier()) jet->_engineFG.hoverSettings.altitude=value;
    });
    connect(_harrierDescentRate,&QDoubleSpinBox::valueChanged,this,[liveHarrier](double value) {
        if (auto* jet=liveHarrier()) jet->_engineFG.hoverSettings.descentSpeed=value;
    });
    connect(_harrierPositionHold,&QCheckBox::toggled,this,[liveHarrier](bool value) {
        if (auto* jet=liveHarrier()) jet->_engineFG.hoverSettings.positionHold=value;
    });
    connect(_harrierLandingArmed,&QCheckBox::toggled,this,[liveHarrier](bool value) {
        if (auto* jet=liveHarrier(); jet && jet->_engineFG.hoverSettings.mode==HarrierHover::Mode::Landing)
            jet->_engineFG.hoverSettings.landingArmed=value;
    });
    connect(_harrierCaptureHover,&QPushButton::clicked,this,[liveHarrier] {
        if (auto* jet=liveHarrier())
        {
            jet->_engineFG.hoverSettings.altitude.reset();
            jet->_engineFG.suspendHover();
        }
    });
    connect(_harrierCancelLanding,&QPushButton::clicked,this,[this,liveHarrier] {
        if (auto* jet=liveHarrier(); jet && jet->_engineFG.hoverSettings.mode==HarrierHover::Mode::Landing)
            _harrierAssistanceMode->setCurrentIndex(2);
    });
    _harrierPropulsionPanel->hide();
    _harrierHoverPanel->hide();
    root->addStretch();
}

void AerodynamicDiagnosticsWindow::buildRecordings()
{
    auto* root = page(_tabs, tr("Recordings"));
    auto* panel = section(root, tr("Flight recording"));
    _recordingMode = heading({}, panel);
    _csvStatus = note(tr("Use RECORD or Ctrl+R to start or stop native recording."), panel);
    _csvStatus->setTextInteractionFlags(Qt::TextSelectableByMouse);
    _recordingFolder = note({}, panel);
    _recordingFolder->setTextInteractionFlags(Qt::TextSelectableByMouse);
    auto* actions = new QGridLayout;
    panel->addLayout(actions);

    _recordButton = new QPushButton(tr("Record"));
    _csvButton = new QPushButton(tr("Start CSV Only"));
    _saveAsButton = new QPushButton(tr("Record CSV As…"));
    auto* chooseFolder = new QPushButton(tr("Set Recording Folder…"));
    auto* openFolder = new QPushButton(tr("Open Recording Folder"));
    actions->addWidget(_recordButton, 0, 0);
    actions->addWidget(_csvButton, 0, 1);
    actions->addWidget(_saveAsButton, 0, 2);
    actions->addWidget(chooseFolder, 1, 0);
    actions->addWidget(openFolder, 1, 1, 1, 2);
    connect(_recordButton, &QPushButton::clicked, &_simulator, &QtSimulatorWindow::toggleFlightRecording);
    connect(_csvButton, &QPushButton::clicked, this, [this] { toggleRecording(false); });
    connect(_saveAsButton, &QPushButton::clicked, this, [this] { saveCsvAs(); });
    connect(chooseFolder, &QPushButton::clicked, this, [this] { chooseDirectory(); });
    connect(openFolder, &QPushButton::clicked, this, [this] {
        if (!QDir().mkpath(_directory) || !QDesktopServices::openUrl(QUrl::fromLocalFile(_directory)))
            showNotice(tr("Could not open the recordings folder."), _directory);
    });

    auto* library = section(root, tr("Recording Library"));
    _library = new QTableWidget(0, 8);
    _library->setHorizontalHeaderLabels({tr("Recording"), tr("Aircraft / Vehicle"), tr("Airport"),
        tr("Recorded"), tr("Duration"), tr("Size"), tr("CSV"), tr("Type")});
    _library->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    _library->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    _library->verticalHeader()->hide();
    _library->setEditTriggers(QAbstractItemView::NoEditTriggers);
    _library->setSelectionBehavior(QAbstractItemView::SelectRows);
    _library->setSelectionMode(QAbstractItemView::SingleSelection);
    _library->setAlternatingRowColors(true);
    _library->setMinimumHeight(175);
    library->addWidget(_library);
    auto* libraryActions = new QGridLayout;
    library->addLayout(libraryActions);
    auto* play = new QPushButton(tr("Play Selected"));
    auto* exportSelected = new QPushButton(tr("Export Selected Video…"));
    auto* openExternal = new QPushButton(tr("Open External BIN…"));
    auto* refresh = new QPushButton(tr("Refresh"));
    _saveReplayButton = new QPushButton(tr("Save Replay As…"));
    _memoryReplayButton = new QPushButton(tr("Play Memory Replay"));
    auto* exportCurrent = new QPushButton(tr("Export Current Replay…"));
    libraryActions->addWidget(play, 0, 0);
    libraryActions->addWidget(exportSelected, 0, 1);
    libraryActions->addWidget(openExternal, 0, 2);
    libraryActions->addWidget(_saveReplayButton, 1, 0);
    libraryActions->addWidget(exportCurrent, 1, 1);
    libraryActions->addWidget(refresh, 1, 2);
    libraryActions->addWidget(_memoryReplayButton, 2, 0);
    connect(play, &QPushButton::clicked, this, [this] { openSelectedReplay(false); });
    connect(exportSelected, &QPushButton::clicked, this, [this] { openSelectedReplay(true); });
    connect(openExternal, &QPushButton::clicked, this, [this] { openReplay(); });
    connect(exportCurrent, &QPushButton::clicked, this, [this] { _exportVideo(); });
    connect(_saveReplayButton, &QPushButton::clicked, this, [this] { saveReplayAs(); });
    connect(_memoryReplayButton, &QPushButton::clicked, this, [this] {
        _toggleMemoryReplay();
        refreshRecordings();
        _simulator.requestActivate();
    });
    connect(refresh, &QPushButton::clicked, this, [this] { refreshLibrary(); });
    connect(_library, &QTableWidget::cellDoubleClicked, this, [this](int, int) { openSelectedReplay(false); });
    refreshRecordings();
}

void AerodynamicDiagnosticsWindow::buildControls()
{
    using namespace SimulatorShortcuts;
    auto* root = page(_tabs, tr("Keyboard Controls"));
    const auto bindings = [&](const QString& title,
                              std::initializer_list<std::pair<QString, QString>> entries) {
        auto* grid = new QGridLayout;
        grid->setHorizontalSpacing(18);
        grid->setVerticalSpacing(8);
        grid->setColumnMinimumWidth(0, 155);
        grid->setColumnStretch(1, 1);
        section(root, title)->addLayout(grid);
        int index = 0;
        for (const auto& [keys, description] : entries)
        {
            auto* key = new QLabel(keys);
            key->setStyleSheet("color: #69dbea");
            key->setTextInteractionFlags(Qt::TextSelectableByMouse);
            auto* action = new QLabel(description);
            action->setWordWrap(true);
            grid->addWidget(key, index, 0, Qt::AlignTop);
            grid->addWidget(action, index++, 1);
        }
    };

    bindings(tr("Aircraft selection and flight controls"), {
        {tr("F / Shift+F"), tr("Focus the next / previous aircraft or vehicle.")},
        {tr("3 / 4"), tr("Airbus and Harrier elevator input. SR22 roll input.")},
        {keyText(a320TrimDown, Qt::ControlModifier) + QStringLiteral(" / ") + keyText(a320TrimUp, Qt::ControlModifier),
            tr("A320 nose-down / nose-up stabiliser trim. On the A380 and Harrier, these keys retain their existing stabiliser controls.")},
        {keyText(a320TrimNeutral, Qt::ControlModifier), tr("Return A320 stabiliser trim to neutral at the actuator rate.")},
        {tr("[ / ]"), tr("SR22 manual nose-down / nose-up trim.")},
        {tr("5 / 6"), tr("Airbus roll input. SR22 elevator input.")},
        {tr("7 / 8"), tr("Airbus rudder and nosewheel steering. SR22 rudder.")},
        {tr("0"), tr("Centre Airbus controls and steering. A320 trim holds its setting. On the Harrier, select 0° nozzle angle.")},
        {tr("Mouse · Relative Mouse"), tr("Click the joystick rectangle to capture at neutral. Middle-click to centre pitch and roll while keeping control engaged. Left-click again or press Escape to release.")},
        {tr("Mouse · Virtual Joystick"), tr("Click the joystick rectangle, then move the pointer to the crosshair to take control. Click it again or press Escape to release.")},
    });
    bindings(tr("Throttle, high lift and landing"), {
        {tr("Page Up / Page Down"), tr("Increase / decrease throttle on the Airbus and SR22.")},
        {tr("Mouse wheel"), tr("Adjust throttle on the Airbus, Harrier and SR22.")},
        {tr("Left drag · throttle"), tr("Move the cockpit throttle quadrant or the exterior throttle slider.")},
        {tr("0–9 · Harrier"), tr("Select nozzle angle from 0° through 90° in 10° steps. The held 3/4 keys also have an elevator or trim binding.")},
        {tr("F1 / F2"), tr("Retract / extend flaps by one detent where supported.")},
        {tr("F3 / F4"), tr("Toggle Airbus left / right diagnostic spoilers.")},
        {tr("Shift+G"), tr("Arm or disarm Airbus automatic ground spoilers.")},
        {tr("Ctrl+F3"), tr("Toggle the scheduled Airbus speedbrake request.")},
        {tr("Shift+F3"), tr("Toggle the Airbus fixed half-travel symmetric diagnostic command.")},
        {tr("Shift+F4"), tr("Toggle Airbus diagnostic ground lift dump with both main gear sides on the ground and thrust at idle.")},
        {keyText(landingGear), tr("Command Airbus gear up or down. The cockpit gear lever issues the same command.")},
        {tr("B / Shift+B"), tr("Partial / full braking on Airbus and SR22. Existing progressive / full brake controls on Harrier and Audi.")},
        {tr("B+7 / B+8"), tr("Apply left / right differential braking on the SR22.")},
        {tr("Left click · BRAKES"), tr("Toggle the toolbar brake command for the focused vehicle.")},
    });
    bindings(tr("Camera, ILS and approach"), {
        {tr("F6 / Shift+F6"), tr("Next / previous camera. The toolbar CAM buttons do the same.")},
        {tr("Left / Right · Up / Down"), tr("Adjust camera roll and pitch. Shift increases the adjustment.")},
        {tr("Z / X"), tr("Adjust camera yaw. Shift and Ctrl change the step.")},
        {tr("Q / A · C / V · W / S"), tr("Move forward / back, left / right, or up / down. Shift increases translation and Ctrl reduces it.")},
        {tr("C / V · W / S · . / ,"), tr("Also adjust chase azimuth, height and distance respectively.")},
        {tr("Space"), tr("Level camera roll.")},
        {tr("− / + or ="), tr("Zoom out / in.")},
        {tr("F5"), tr("Reset the selected aircraft to its parking stand if clear. Also available as RESET POS.")},
        {keyText(resetApproach), tr("Place the selected aircraft on the selected ILS approach. With ILS off, use Heathrow 09R or Gibraltar 09. Also available as RESET APPR.")},
        {keyText(ils) + QStringLiteral(" / ") + keyText(ils, Qt::ShiftModifier),
            tr("Cycle the airport’s ILS selections / turn ILS off.")},
    });
    bindings(tr("Simulation, recording and playback"), {
        {tr("R"), tr("Pause / resume the simulation.")},
        {keyText(csvRecord, csvModifier), tr("Start / stop native recording with paired CSV on the A320.")},
        {tr("Shift+R"), tr("Start / stop native recording. Also available as RECORD.")},
        {tr("Alt+R"), tr("Open the Recording Library. Also available as PLAYBACK.")},
        {tr("Left click or drag · replay"), tr("Seek on the timeline. Panel buttons play or pause, jump to either end, skip five seconds or change playback speed.")},
        {keyText(diagnostics), tr("Open or focus diagnostics from the simulator. Press again in diagnostics to hide it.")},
        {keyText(windTunnel, windTunnelModifiers), tr("Toggle the isolated Wind Tunnel.")},
        {tr("Esc"), tr("Exit the Wind Tunnel or release aircraft mouse control when active. Otherwise, close the simulator window.")},
    });
    bindings(tr("Environment and rendering"), {
        {keyText(landingLights), tr("Toggle the A320 landing lights. The LAND LIGHTS switch does the same.")},
        {keyText(livery) + QStringLiteral(" / ") + keyText(livery, Qt::ShiftModifier),
            tr("Change livery where available / cycle the forced aircraft exterior LOD.")},
        {tr("P"), tr("Toggle wireframe rendering.")},
        {tr("D / Shift+D"), tr("Toggle force-generator debug rendering / information overlay.")},
        {tr("F8 / Shift+F8"), tr("Cycle force-line overlays forward / backward.")},
        {tr("Left click · HIDE / ENV"), tr("Hide / show environmental controls.")},
        {tr("Left click · SKY / TIME / LIVE"), tr("Choose sky preset, open the UTC timeline, or switch back to live UTC.")},
        {tr("Timeline / UTC date"), tr("Click or drag the time track to scrub. Click the UTC date to select it.")},
        {tr("Left click · WX / RWY / AIRPORT"), tr("Open weather settings, toggle runway lights, or switch airports.")},
    });
    bindings(tr("Vehicle and simulator test inputs"), {
        {tr("I / M"), tr("Audi drive / reverse. Debug forward / aft force on Airbus and Harrier.")},
        {tr("L · J / K"), tr("Debug lift and opposite lateral forces on Airbus, Harrier and Audi.")},
        {tr("# · 1 / 2"), tr("Debug upward force at the nose and on each side of the Airbus or Harrier.")},
        {tr("9 · Airbus"), tr("Drive the wheel-speed test input.")},
        {tr("1 / 2 · Carrier"), tr("Increase / decrease vertical deck velocity.")},
        {tr("3 / 4 · 5 / 6 · 7 / 8"), tr("Adjust carrier deck rotation rates about X, Y and Z when the carrier is focused.")},
        {tr("Shift · Carrier"), tr("Double the deck adjustment rate. 0 clears the rates and Shift+0 also resets deck orientation.")},
    });
    note(tr("Held flight and camera controls follow the active vehicle and camera. Windows enables the simulator’s extended keyboard camera controls."), root);
    root->addStretch();
}

void AerodynamicDiagnosticsWindow::buildMouseControls()
{
    auto* root = page(_tabs, tr("Mouse Controls"));
    auto* response = section(root, tr("Virtual joystick response"));
    auto* layout = new QHBoxLayout;
    response->addLayout(layout);
    auto* settings = new QGridLayout;
    layout->addLayout(settings);
    _mouseResponsePlot = new MouseResponsePlot;
    layout->addWidget(_mouseResponsePlot, 1);
    _mouseProfile = new QComboBox;
    for (const auto* name : mouseJoystickProfileNames)
        _mouseProfile->addItem(QString::fromLatin1(name));
    _mouseProfile->setCurrentIndex(static_cast<int>(_simulator.activeMouseJoystickProfile().value_or(MouseJoystickProfile::A320)));
    auto* profileLabel = new QLabel(tr("Aircraft profile"));
    profileLabel->setBuddy(_mouseProfile);
    settings->addWidget(profileLabel, 0, 0);
    settings->addWidget(_mouseProfile, 0, 1);
    auto* mouseMode = new QComboBox;
    mouseMode->addItem(tr("Relative Mouse"), static_cast<int>(MouseFlightMode::RelativeMouse));
    mouseMode->addItem(tr("Virtual Joystick"), static_cast<int>(MouseFlightMode::VirtualJoystick));
    auto* modeLabel = new QLabel(tr("Control mode"));
    modeLabel->setBuddy(mouseMode);
    settings->addWidget(modeLabel, 1, 0);
    settings->addWidget(mouseMode, 1, 1);

    struct Field
    {
        QDoubleSpinBox* box;
        double MouseJoystickSettings::* member;
        double scale;
    };
    const auto setting = [this, settings](int row, const QString& label, const QString& suffix,
        double MouseJoystickSettings::* member, double scale, double minimum, double maximum, double step) {
        auto* caption = new QLabel(label);
        auto* field = new QDoubleSpinBox;
        field->setSuffix(suffix);
        field->setRange(minimum, maximum);
        field->setSingleStep(step);
        field->setKeyboardTracking(false);
        caption->setBuddy(field);
        settings->addWidget(caption, row, 0);
        settings->addWidget(field, row, 1, Qt::AlignLeft);
        connect(field, &QDoubleSpinBox::valueChanged, this, [this, member, scale](double value) {
            const auto profile = static_cast<MouseJoystickProfile>(_mouseProfile->currentIndex());
            auto settings = _simulator.mouseJoystickSettings(profile);
            settings.*member = value / scale;
            _simulator.setMouseJoystickSettings(profile, settings);
            _mouseResponsePlot->setSettings(_simulator.mouseJoystickSettings(profile));
        });
        return Field{field, member, scale};
    };
    const std::array fields{
        setting(2, tr("Dead zone"), tr(" %"), &MouseJoystickSettings::deadzone, 100.0,
            0.0, MouseJoystickSettings::maxDeadzone * 100.0, 0.5),
        setting(3, tr("Roll sensitivity"), tr(" ×"), &MouseJoystickSettings::rollSensitivity, 1.0,
            MouseJoystickSettings::minSensitivity, MouseJoystickSettings::maxSensitivity, 0.05),
        setting(4, tr("Pitch sensitivity"), tr(" %"), &MouseJoystickSettings::pitchSensitivity, 100.0,
            MouseJoystickSettings::minSensitivity * 100.0, MouseJoystickSettings::maxSensitivity * 100.0, 5.0),
        setting(5, tr("Roll expo"), tr(" %"), &MouseJoystickSettings::rollExpo, 100.0, 0.0, 100.0, 5.0),
        setting(6, tr("Pitch expo"), tr(" %"), &MouseJoystickSettings::pitchExpo, 100.0, 0.0, 100.0, 5.0),
        setting(7, tr("Mouse travel gain"), tr(" %"), &MouseJoystickSettings::travelGain, 100.0,
            MouseJoystickSettings::minTravelGain * 100.0, 100.0, 5.0)
    };
    auto* recommended = new QPushButton(tr("Use Recommended A320 Pitch"));
    response->addWidget(recommended, 0, Qt::AlignLeft);
    note(tr("The A320 preset sets pitch sensitivity to 50%, pitch expo to 90% and the shared dead zone to 2%. Roll sensitivity and expo stay as set."), response);

    auto* position = section(root, tr("Cockpit joystick position"));
    auto* showIndicator = new QCheckBox(tr("Show Relative Mouse indicator"));
    position->addWidget(showIndicator);
    auto* positionFields = new QGridLayout;
    position->addLayout(positionFields);
    const auto layoutField = [this, positionFields](int row, int column, const QString& label,
                                                   double MouseJoystickLayout::* member, int minimum) {
        auto* caption = new QLabel(label);
        auto* field = new QSpinBox;
        field->setRange(minimum, 100);
        field->setSuffix(tr(" %"));
        field->setSingleStep(5);
        field->setKeyboardTracking(false);
        caption->setBuddy(field);
        positionFields->addWidget(caption, row, column);
        positionFields->addWidget(field, row, column + 1, Qt::AlignLeft);
        connect(field, &QSpinBox::valueChanged, this, [this, member](int value) {
            const auto profile = static_cast<MouseJoystickProfile>(_mouseProfile->currentIndex());
            auto layout = _simulator.mouseJoystickLayout(profile);
            layout.*member = value / 100.0;
            _simulator.setMouseJoystickLayout(profile, layout);
        });
        return field;
    };
    constexpr int minSizePercent = static_cast<int>(MouseJoystickLayout::minSize * 100.0);
    auto* horizontal = layoutField(0, 0, tr("Left to right"), &MouseJoystickLayout::x, 0);
    auto* vertical = layoutField(1, 0, tr("Top to bottom"), &MouseJoystickLayout::y, 0);
    auto* width = layoutField(0, 2, tr("Width"), &MouseJoystickLayout::width, minSizePercent);
    auto* height = layoutField(1, 2, tr("Height"), &MouseJoystickLayout::height, minSizePercent);
    auto* resetPosition = new QPushButton(tr("Reset Position and Size"));
    position->addWidget(resetPosition, 0, Qt::AlignLeft);
    note(tr("Both modes use the saved rectangle. Show the Relative Mouse indicator to click and capture there."), position);

    auto* feedback = section(root, tr("Relative Mouse feedback and centring"));
    auto* centring = new QWidget;
    feedback->addWidget(centring);
    auto* centringFields = new QGridLayout(centring);
    centringFields->setContentsMargins(0, 0, 0, 0);
    const auto flagField = [this, centringFields](int row, const QString& name, bool RelativeMouseSettings::* member) {
        auto* field = new QCheckBox(name);
        centringFields->addWidget(field, row, 0);
        connect(field, &QCheckBox::toggled, this, [this, member](bool enabled) {
            const auto profile = static_cast<MouseJoystickProfile>(_mouseProfile->currentIndex());
            auto settings = _simulator.relativeMouseSettings(profile);
            settings.*member = enabled;
            _simulator.setRelativeMouseSettings(profile, settings);
        });
        return field;
    };
    const auto secondsField = [this, centringFields](int row, int column, const QString& name, double minimum,
                                                    double RelativeMouseSettings::* member) {
        auto* label = new QLabel(name);
        auto* field = new QDoubleSpinBox;
        field->setRange(minimum, RelativeMouseSettings::maxSeconds);
        field->setSingleStep(0.05);
        field->setSuffix(tr(" s"));
        field->setKeyboardTracking(false);
        label->setBuddy(field);
        centringFields->addWidget(label, row, column);
        centringFields->addWidget(field, row, column + 1, Qt::AlignLeft);
        connect(field, &QDoubleSpinBox::valueChanged, this, [this, member](double value) {
            const auto profile = static_cast<MouseJoystickProfile>(_mouseProfile->currentIndex());
            auto settings = _simulator.relativeMouseSettings(profile);
            settings.*member = value;
            _simulator.setRelativeMouseSettings(profile, settings);
        });
        return field;
    };
    auto* showRaw = flagField(0, tr("Show amber raw displacement marker"), &RelativeMouseSettings::showRawDisplacement);
    auto* rollSpring = flagField(1, tr("Enable roll spring"), &RelativeMouseSettings::rollSpring);
    auto* pitchSpring = flagField(2, tr("Enable pitch spring"), &RelativeMouseSettings::pitchSpring);
    auto* rollTime = secondsField(1, 1, tr("Roll time constant"), RelativeMouseSettings::minTimeConstant,
                                  &RelativeMouseSettings::rollTimeConstant);
    auto* pitchTime = secondsField(2, 1, tr("Pitch time constant"), RelativeMouseSettings::minTimeConstant,
                                   &RelativeMouseSettings::pitchTimeConstant);
    auto* delay = secondsField(3, 0, tr("Inactivity delay"), 0.0, &RelativeMouseSettings::inactivityDelay);
    const auto enableSpringFields = [rollSpring, pitchSpring, rollTime, pitchTime, delay] {
        rollTime->setEnabled(rollSpring->isChecked());
        pitchTime->setEnabled(pitchSpring->isChecked());
        delay->setEnabled(rollSpring->isChecked() || pitchSpring->isChecked());
    };
    connect(rollSpring, &QCheckBox::toggled, this, enableSpringFields);
    connect(pitchSpring, &QCheckBox::toggled, this, enableSpringFields);
    note(tr("Amber shows raw mouse travel. Cyan shows the resulting command. Middle-click centres both axes while control stays engaged. Springs are off by default."), feedback);

    const auto showProfile = [this, fields, mouseMode, recommended, showIndicator,
                              centring, showRaw, rollSpring, pitchSpring, rollTime, pitchTime, delay, enableSpringFields,
                              horizontal, vertical, width, height, resetPosition](int index) {
        const auto profile = static_cast<MouseJoystickProfile>(index);
        const auto settings = _simulator.mouseJoystickSettings(profile);
        const auto mode = _simulator.mouseFlightMode(profile);
        const bool relative = mode == MouseFlightMode::RelativeMouse;
        const bool indicator = _simulator.relativeMouseIndicatorVisible(profile);
        const QSignalBlocker modeBlocker(mouseMode);
        const QSignalBlocker indicatorBlocker(showIndicator);
        mouseMode->setCurrentIndex(mouseMode->findData(static_cast<int>(mode)));
        showIndicator->setChecked(indicator);
        showIndicator->setEnabled(relative);
        centring->setEnabled(relative);
        showRaw->setEnabled(indicator);
        const auto relativeSettings = _simulator.relativeMouseSettings(profile);
        for (const auto& [field, checked] : {std::pair{showRaw, relativeSettings.showRawDisplacement},
                                            std::pair{rollSpring, relativeSettings.rollSpring},
                                            std::pair{pitchSpring, relativeSettings.pitchSpring}})
        {
            const QSignalBlocker blocker(field);
            field->setChecked(checked);
        }
        for (const auto& [field, value] : {std::pair{rollTime, relativeSettings.rollTimeConstant},
                                          std::pair{pitchTime, relativeSettings.pitchTimeConstant},
                                          std::pair{delay, relativeSettings.inactivityDelay}})
        {
            const QSignalBlocker blocker(field);
            field->setValue(value);
        }
        enableSpringFields();
        for (const auto& field : fields)
        {
            const QSignalBlocker blocker(field.box);
            field.box->setValue(settings.*field.member * field.scale);
        }
        const auto layout = _simulator.mouseJoystickLayout(profile);
        for (const auto& [field, value] : {std::pair{horizontal, layout.x}, std::pair{vertical, layout.y},
                                          std::pair{width, layout.width}, std::pair{height, layout.height}})
        {
            const QSignalBlocker blocker(field);
            field->setValue(qRound(value * 100.0));
            field->setEnabled(!relative || indicator);
        }
        resetPosition->setEnabled(!relative || indicator);
        recommended->setEnabled(profile == MouseJoystickProfile::A320);
        _mouseResponsePlot->setSettings(settings);
        refreshMouseControls();
    };
    connect(showIndicator, &QCheckBox::toggled, this, [this, showProfile](bool visible) {
        const int index = _mouseProfile->currentIndex();
        _simulator.setRelativeMouseIndicatorVisible(static_cast<MouseJoystickProfile>(index), visible);
        showProfile(index);
    });
    connect(mouseMode, &QComboBox::currentIndexChanged, this, [this, mouseMode, showProfile](int index) {
        const int profileIndex = _mouseProfile->currentIndex();
        _simulator.setMouseFlightMode(static_cast<MouseJoystickProfile>(profileIndex),
            static_cast<MouseFlightMode>(mouseMode->itemData(index).toInt()));
        showProfile(profileIndex);
    });
    connect(resetPosition, &QPushButton::clicked, this, [this, showProfile] {
        const int index = _mouseProfile->currentIndex();
        const auto profile = static_cast<MouseJoystickProfile>(index);
        _simulator.setMouseJoystickLayout(profile, MouseJoystickLayout::defaultsFor(profile));
        showProfile(index);
    });
    connect(recommended, &QPushButton::clicked, this, [this, showProfile] {
        const auto profile = MouseJoystickProfile::A320;
        const auto defaults = MouseJoystickSettings::defaultsFor(profile);
        auto settings = _simulator.mouseJoystickSettings(profile);
        settings.pitchSensitivity = defaults.pitchSensitivity;
        settings.pitchExpo = defaults.pitchExpo;
        settings.deadzone = defaults.deadzone;
        _simulator.setMouseJoystickSettings(profile, settings);
        showProfile(static_cast<int>(profile));
    });
    connect(_mouseProfile, &QComboBox::currentIndexChanged, this, showProfile);
    note(tr("Hover over the graph to preview commands. Lower mouse travel gain softens both axes while preserving full control at the edges. Live dots appear while flying the selected profile."), response);

    auto* telemetry = section(root, tr("Live input and control surfaces"));
    _mouseStatus = note({}, telemetry);
    _mouseTelemetry = table(telemetry,
        {tr("Stage"), tr("Roll / left aileron"), tr("Right aileron"), tr("Pitch / left elevator")}, 7, 112, 245);
    showProfile(_mouseProfile->currentIndex());
    root->addStretch();
}

void AerodynamicDiagnosticsWindow::refreshMouseControls()
{
    auto* body = _focusedBody();
    const auto surfaces = body ? body->flightControlDeflections() : std::nullopt;
    const auto& input = _simulator.mouseFlightInput();
    const bool playback = body && body->getState() == JSONRigidBody::STATE::PLAYBACK;
    const bool live = surfaces && !playback && body->isUsingMouse() && !input.suppressed;
    const auto activeProfile = _simulator.activeMouseJoystickProfile();
    const bool relative = activeProfile && _simulator.mouseFlightMode(*activeProfile) == MouseFlightMode::RelativeMouse;
    const auto shownProfile = static_cast<MouseJoystickProfile>(_mouseProfile->currentIndex());
    _mouseResponsePlot->setLiveInput(live && activeProfile == shownProfile
        ? std::optional<MouseJoystickInput>(input) : std::nullopt);
    if (!surfaces)
        status(_mouseStatus, tr("Flight-control telemetry is unavailable for this vehicle."), muted);
    else if (playback)
        status(_mouseStatus, tr("Replay active. Live mouse input is disabled."), muted);
    else if (!body->isUsingMouse())
        status(_mouseStatus, relative && !_simulator.relativeMouseIndicatorVisible(*activeProfile)
            ? tr("Enable the Relative Mouse indicator to click and engage.")
            : tr("Mouse control is off. Click the joystick rectangle to engage."), muted);
    else if (_simulator.mouseJoystickAwaitingCentre())
        status(_mouseStatus, tr("Mouse control is on. Return the pointer to the crosshair to resume flight input."), amber);
    else if (input.suppressed)
        status(_mouseStatus, tr("Mouse control is on. Flight input is currently suspended."), amber);
    else
        status(_mouseStatus, relative ? tr("Relative Mouse is active. Middle-click to centre. Left-click or press Escape to release.")
                                      : tr("Mouse control is active."), green);

    const QString unavailable = QStringLiteral("—");
    const auto values = [this, &unavailable](int index, const QString& name, MouseJoystickAxes axes,
                                            int decimals, bool available, std::optional<double> right = std::nullopt) {
        const auto number = [decimals, &unavailable](std::optional<double> axis) {
            if (!axis)
                return unavailable;
            return (*axis > 0.0 ? QStringLiteral("+") : QString()) + QString::number(*axis, 'f', decimals);
        };
        row(_mouseTelemetry, index, {name, available ? number(axes.roll) : unavailable,
                                    available ? number(right) : unavailable,
                                    available ? number(axes.pitch) : unavailable});
    };
    const auto percentage = [](MouseJoystickAxes axes) { return MouseJoystickAxes{axes.roll * 100, axes.pitch * 100}; };
    const auto deflection = surfaces.value_or(FlightControlDeflections{});
    values(0, relative ? tr("Accumulated raw mouse counts") : tr("Raw displacement (logical px)"),
           input.displacement, 2, !playback);
    values(1, tr("Normalised raw displacement (%)"), percentage(input.normalised), 2, !playback);
    values(2, tr("Processed mouse command (%)"), percentage(live ? input.processed : MouseJoystickAxes{}),
           2, surfaces && !playback);
    values(3, tr("Target deflection (°)"), deflection.commanded, 3, surfaces && !playback, deflection.rightAileronTarget);
    values(4, tr("Actual surface deflection (°)"), deflection.actual, 3, surfaces.has_value(), deflection.rightAileronActual);
    const auto limit = [this, &unavailable](int index, const QString& label, double angle, bool available) {
        const auto text = available ? tr("±%1").arg(angle, 0, 'f', 3) : unavailable;
        row(_mouseTelemetry, index, {label, text, text, unavailable});
    };
    limit(5, tr("Configured mouse limit (°)"), deflection.mouseAileronLimit, surfaces.has_value());
    limit(6, tr("Available mouse limit (°)"), deflection.currentMouseAileronLimit, surfaces && !playback);
}

void AerodynamicDiagnosticsWindow::buildPerformance()
{
    auto* root = page(_tabs, tr("Performance"));
    auto* benchmark = section(root, tr("Replay performance benchmark"));
    auto* benchmarkActions = new QHBoxLayout;
    benchmark->addLayout(benchmarkActions);
    _runBenchmark = new QPushButton(tr("Run Performance Benchmark"));
    _cancelBenchmark = new QPushButton(tr("Cancel"));
    _openBenchmark = new QPushButton(tr("Open Benchmark Folder"));
    _exportBenchmark = new QPushButton(tr("Export Benchmark ZIP"));
    for (auto* button : {_runBenchmark, _cancelBenchmark, _openBenchmark, _exportBenchmark})
        benchmarkActions->addWidget(button);
    benchmarkActions->addStretch();
    _benchmarkProgress = new QProgressBar;
    _benchmarkProgress->setRange(0, 100);
    benchmark->addWidget(_benchmarkProgress);
    _benchmarkInfo = note(tr("Load a BIN replay and seek to the starting point. Leave at least 15 seconds of footage."), benchmark);
    _cancelBenchmark->setEnabled(false);
    _openBenchmark->setEnabled(false);
    _exportBenchmark->setEnabled(false);
    connect(_runBenchmark, &QPushButton::clicked, this, [this] {
        const auto error = _simulator.startPerformanceBenchmark(_directory);
        if (!error.isEmpty())
            QMessageBox::warning(this, tr("Performance benchmark"), error);
        refreshPerformance();
    });
    connect(_cancelBenchmark, &QPushButton::clicked, this, [this] {
        _simulator.cancelPerformanceBenchmark();
        refreshPerformance();
    });
    connect(_openBenchmark, &QPushButton::clicked, this, [this] {
        if (!QDesktopServices::openUrl(QUrl::fromLocalFile(_simulator.benchmarkFolder())))
            QMessageBox::warning(this, tr("Performance benchmark"), tr("Could not open the benchmark folder."));
    });
    connect(_exportBenchmark, &QPushButton::clicked, this, [this] {
        const auto archive = _simulator.benchmarkZip();
        if (archive.isEmpty())
            return;
        const auto fileName = QFileInfo(_simulator.benchmarkFolder()).fileName() + QStringLiteral(".zip");
        auto path = QFileDialog::getSaveFileName(this, tr("Export Benchmark ZIP"),
            QDir(_directory).filePath(fileName), tr("ZIP archives (*.zip)"));
        if (path.isEmpty())
            return;
        if (QFileInfo(path).absoluteFilePath().compare(QFileInfo(archive).absoluteFilePath(), Qt::CaseInsensitive) == 0)
            return;
        QFile source(archive);
        QSaveFile destination(path);
        if (!source.open(QIODevice::ReadOnly) || !destination.open(QIODevice::WriteOnly))
        {
            QMessageBox::warning(this, tr("Export Benchmark ZIP"),
                source.isOpen() ? destination.errorString() : source.errorString());
            return;
        }
        while (!source.atEnd())
        {
            const auto bytes = source.read(65536);
            if (bytes.isEmpty() || destination.write(bytes) != bytes.size())
            {
                QMessageBox::warning(this, tr("Export Benchmark ZIP"),
                    bytes.isEmpty() ? source.errorString() : destination.errorString());
                return;
            }
        }
        if (!destination.commit())
            QMessageBox::warning(this, tr("Export Benchmark ZIP"), destination.errorString());
    });

    auto* frame = section(root, tr("Frame timings"));
    _renderViewportInfo = note({}, frame);
    _renderCounterInfo = note({}, frame);
    auto* capture = new QHBoxLayout;
    frame->addLayout(capture);
    _performanceCaptureButton = new QPushButton(tr("Start Performance Capture"));
    _performanceSave = new QPushButton(tr("Save Performance CSV"));
    capture->addWidget(_performanceCaptureButton);
    capture->addWidget(_performanceSave);
    capture->addStretch();
    _performanceCaptureInfo = note(tr("Capture up to 6,000 frames. GPU measurements are sampled and matched by frame ID."), frame);
    connect(_performanceCaptureButton, &QPushButton::clicked, this, [this] {
        if (_simulator.benchmarkRunning())
            return;
        auto& capture = _simulator.performanceCapture();
        if (capture.capturing())
            capture.stopCapture();
        else
        {
            if (capture.capturedFrames() && QMessageBox::question(this, tr("Replace performance capture"),
                tr("Start a new capture and replace the current performance samples?")) != QMessageBox::Yes)
                return;
            capture.startCapture();
        }
        refreshPerformance();
    });
    connect(_performanceSave, &QPushButton::clicked, this, [this] {
        if (_simulator.benchmarkRunning())
            return;
        const auto& capture = _simulator.performanceCapture();
        if (!capture.capturedFrames())
        {
            QMessageBox::information(this, tr("Performance CSV"), tr("Start a capture to collect performance frames."));
            return;
        }
        const QString name = QStringLiteral("FlightPerformance_%1.csv")
            .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss")));
        const auto path = QFileDialog::getSaveFileName(this, tr("Save Performance CSV"),
            QDir(_directory).filePath(name), tr("CSV files (*.csv)"));
        if (path.isEmpty())
            return;
        QString error;
        if (capture.saveCapture(path, error))
            _performanceCaptureInfo->setText(tr("Saved %1 frames to %2.").arg(capture.capturedFrames()).arg(path));
        else
            QMessageBox::warning(this, tr("Performance CSV"), error);
    });
    _frameTimings = table(frame, {tr("Stage"), tr("Wall (ms)"), tr("GPU (ms)")},
                          6 + FramePerformance::StageCount, 226, 245);
    note(tr("Rows marked inclusive contain the indented rows beneath them. Scene rows cover the main view unless named shadow or reflection. "
            "Landing-light shading is included in the receiving passes. Draw counts cover simulator GL draws across passes. "
            "Qt painter internals and direct binds outside the tracked paths are excluded."), frame);
    note(tr("Render-thread CPU time uses Windows thread accounting. It is coarse per frame, so compare averages. "
            "A wall-time gap may include driver waits or OS scheduling. Paint end to frameSwapped includes Qt presentation work "
            "and is an estimate. GPU timestamps may include idle gaps and are independent of wall time."), frame);
    auto* instruments = section(root, tr("Instrument timings and refresh rates"));
    _instrumentTimings = table(instruments, {tr("Instrument"), tr("Last paint (ms)"), tr("Redraws (Hz)"), tr("Texture"),
                                           tr("Renders"), tr("Hits"), tr("Misses")}, 3, 108, 185);
    auto* rates = new QHBoxLayout;
    instruments->addLayout(rates);
    const QString names[] = {tr("PFD"), tr("ND"), tr("Engine display")};
    for (int index = 0; index < 3; ++index)
    {
        const auto display = static_cast<AirbusCockpitDisplays::Display>(index);
        auto* label = new QLabel(names[index]);
        auto* rate = new QSpinBox;
        rate->setRange(5, 60);
        rate->setSuffix(tr(" Hz"));
        rate->setValue(_simulator.instrumentRefreshRate(display));
        label->setBuddy(rate);
        rates->addWidget(label);
        rates->addWidget(rate);
        connect(rate, &QSpinBox::valueChanged, this, [this, display](int hz) {
            _simulator.setInstrumentRefreshRate(display, hz);
        });
    }
    rates->addStretch();
    auto* reset = new QPushButton(tr("Reset Instrument Layout"));
    rates->addWidget(reset);
    connect(reset, &QPushButton::clicked, &_simulator, &QtSimulatorWindow::resetInstrumentLayout);
    note(tr("The limits and cache counters apply to A320 displays. Reusing a texture counts as a hit. Rendering a fresh texture counts as a miss."), instruments);
    root->addStretch();
}

void AerodynamicDiagnosticsWindow::refreshPerformance()
{
    _performanceRefresh.start();
    const bool benchmarking = _simulator.benchmarkRunning();
    _runBenchmark->setEnabled(!benchmarking && !_simulator.benchmarkPackaging() && !_simulator.performanceCapture().capturing());
    _cancelBenchmark->setEnabled(benchmarking);
    _openBenchmark->setEnabled(!_simulator.benchmarkFolder().isEmpty());
    _exportBenchmark->setEnabled(!_simulator.benchmarkZip().isEmpty());
    _benchmarkProgress->setValue(_simulator.benchmarkProgress());
    const auto benchmarkStatus = _simulator.benchmarkStatus();
    if (!benchmarkStatus.isEmpty())
        _benchmarkInfo->setText(benchmarkStatus);
    _performanceCaptureButton->setEnabled(!benchmarking);
    _performanceSave->setEnabled(!benchmarking);
    const auto& sample = _simulator.performanceSample();
    const auto value = [](std::optional<double> ms) { return ms ? number(*ms) : unavailable; };
    const auto size = [](QSize value) {
        return value.isValid() ? QStringLiteral("%1 × %2").arg(value.width()).arg(value.height()) : unavailable;
    };
    row(_frameTimings, 0, {tr("Frame interval"), number(sample.intervalMs), unavailable});
    row(_frameTimings, 1, {tr("Frame work (inclusive)"), number(sample.frameCpuMs), value(sample.gpuFrameMs)});
    row(_frameTimings, 2, {tr("Frame render-thread CPU"), value(sample.frameThreadMs), unavailable});
    row(_frameTimings, 3, {tr("Scene render-thread CPU"), value(sample.sceneThreadMs), unavailable});
    row(_frameTimings, 4, {tr("Physics / replay world update"), number(sample.physicsCpuMs), unavailable});
    row(_frameTimings, 5, {tr("Paint end to frameSwapped"), value(sample.presentationMs), unavailable});
    const QString stages[] = {
        tr("3D scene (inclusive)"), tr("  Sky and atmosphere"), tr("  Environment setup"),
        tr("  Replay effects reconstruction"), tr("  Aircraft LOD preparation"), tr("  Ocean reflection"),
        tr("  Shadow depth"), tr("  Terrain"), tr("  Runways and taxiways"), tr("  Static airport scenery"),
        tr("  Aircraft exteriors"), tr("  Other vehicles"), tr("  Main ocean surface"), tr("  Runway and aircraft lights"),
        tr("  Clouds"), tr("  Particles and decals"), tr("  GL state and setup"), tr("Cockpit (inclusive)"),
        tr("  Instrument updates"), tr("UI (inclusive)"), tr("  Enlarged instrument quads"), tr("  Unclassified scene"),
        tr("  Cockpit composition (exclusive)"), tr("  Other UI (exclusive)"), tr("  Aerodynamic flow")
    };
    static_assert(std::size(stages) == FramePerformance::StageCount);
    int timingRow = 6;
    const auto addStage = [&](FramePerformance::Stage stage) {
        row(_frameTimings, timingRow++, {stages[stage], value(sample.cpu[stage]), value(sample.gpu[stage])});
    };
    for (int stage = FramePerformance::Scene; stage <= FramePerformance::GlState; ++stage)
        addStage(static_cast<FramePerformance::Stage>(stage));
    addStage(FramePerformance::AerodynamicFlow);
    addStage(FramePerformance::SceneRemainder);
    addStage(FramePerformance::Cockpit);
    addStage(FramePerformance::InstrumentUpdate);
    addStage(FramePerformance::CockpitComposition);
    addStage(FramePerformance::Ui);
    addStage(FramePerformance::InstrumentOverlays);
    addStage(FramePerformance::UiRemainder);
    _renderViewportInfo->setText(tr("%1 · %2 · framebuffer %3 px · 3D viewport %4 px · DPR %5\n"
        "Redraw %6 ms · swap interval %7 · shadows %8 / %9 / %10 · reflection %11\n"
        "%12 FPS · average %13 ms · p95 %14 ms · GPU frame %15 · pending %16 · ready after %17 ms")
        .arg(sample.camera, sample.airport, size(sample.framebuffer), size(sample.sceneViewport), number(sample.pixelRatio))
        .arg(sample.redrawIntervalMs).arg(sample.swapInterval)
        .arg(size(sample.shadowSizes[0]), size(sample.shadowSizes[1]), size(sample.shadowSizes[2]), size(sample.reflectionSize))
        .arg(sample.intervalMs > 0.0 ? number(1000.0 / sample.intervalMs, 1) : unavailable)
        .arg(number(sample.meanIntervalMs), number(sample.p95IntervalMs))
        .arg(sample.gpuFrameId ? QString::number(sample.gpuFrameId) : unavailable)
        .arg(sample.pendingGpuFrames).arg(value(sample.gpuResultLagMs)));
    _renderCounterInfo->setText(tr("Frame %1 · %2 tracked draw calls · %3 submitted triangles · %4 visible scene mesh instances\n"
        "%5 tracked texture binds · %6 tracked shader binds · %7")
        .arg(sample.id).arg(sample.draws).arg(sample.triangles).arg(sample.visibleMeshes)
        .arg(sample.textures).arg(sample.shaders).arg(sample.aircraftLods.join(QStringLiteral(" | "))));
    const auto& capture = _simulator.performanceCapture();
    _performanceCaptureButton->setText(capture.capturing() ? tr("Stop Performance Capture") : tr("Start Performance Capture"));
    if (capture.capturing())
        _performanceCaptureInfo->setText(tr("Capturing · %1 frames").arg(capture.capturedFrames()));
    else if (capture.capturedFrames() && !_performanceCaptureInfo->text().startsWith(tr("Saved")))
        _performanceCaptureInfo->setText(tr("%1 frames ready to export.").arg(capture.capturedFrames()));
    const QString names[] = {tr("PFD"), tr("ND"), tr("Engine display")};
    for (int index = 0; index < 3; ++index)
    {
        const auto stats = _simulator.instrumentStatistics(static_cast<AirbusCockpitDisplays::Display>(index));
        const QString texture = stats.size.isValid() ? tr("%1 × %2").arg(stats.size.width()).arg(stats.size.height()) : unavailable;
        row(_instrumentTimings, index, {names[index], sample.instrumentCpuMs[index] ? number(*sample.instrumentCpuMs[index]) : unavailable,
                                       number(sample.instrumentHz[index], 1), texture, QString::number(stats.misses),
                                       QString::number(stats.hits), QString::number(stats.misses)});
    }
}

void AerodynamicDiagnosticsWindow::buildSpoilers()
{
    auto* root=page(_tabs,tr("Spoilers"));
    _spoilerStatus=new QLabel;
    _spoilerStatus->setWordWrap(true);
    root->addWidget(_spoilerStatus);
    _spoilerPanel=new QWidget;
    auto* layout=new QVBoxLayout(_spoilerPanel);
    layout->setContentsMargins(0,0,0,0);
    root->addWidget(_spoilerPanel);
    auto* requests=section(layout,tr("Spoiler commands"));
    _spoilerRoll=new QCheckBox(tr("Roll Spoiler Assistance"));
    _spoilerGround=new QCheckBox(tr("Automatic Ground Spoilers"));
    _spoilerArmed=new QCheckBox(tr("Ground spoilers armed"));
    _speedbrake=new QSlider(Qt::Horizontal);
    _speedbrake->setRange(0,100);
    _speedbrakeValue=new QLabel;
    for (auto* field : {_spoilerRoll,_spoilerGround,_spoilerArmed})
        requests->addWidget(field);
    requests->addWidget(_speedbrakeValue);
    requests->addWidget(_speedbrake);
    const auto setting=[this](QCheckBox* box,bool AirbusSpoilers::Controller::*member) {
        connect(box,&QCheckBox::toggled,this,[this,member](bool enabled) {
            if (auto* body=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody());
                body && body->getState()!=JSONRigidBody::STATE::PLAYBACK)
                body->spoilerController().*member=enabled;
        });
    };
    setting(_spoilerRoll,&AirbusSpoilers::Controller::rollEnabled);
    setting(_spoilerGround,&AirbusSpoilers::Controller::groundEnabled);
    setting(_spoilerArmed,&AirbusSpoilers::Controller::armed);
    connect(_speedbrake,&QSlider::valueChanged,this,[this](int value) {
        if (auto* body=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody());
            body && body->getState()!=JSONRigidBody::STATE::PLAYBACK)
            body->spoilerController().speedbrake=value*.01;
        _speedbrakeValue->setText(tr("Speedbrake command %1%").arg(value));
    });
    _spoilerAngles=table(section(layout,tr("Actuator positions")),
                         {tr("Group"),tr("Target (°)"),tr("Actual (°)")},AirbusSpoilers::maximumGroups);
    root->addStretch();
}

void AerodynamicDiagnosticsWindow::refreshSpoilers()
{
    auto* body=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody());
    _spoilerPanel->setVisible(body!=nullptr);
    if (!body)
    {
        _spoilerStatus->setText(tr("Select an A320 or A380 to view spoiler controls."));
        return;
    }
    const auto& state=body->spoilerController();
    const bool playback=body->getState()==JSONRigidBody::STATE::PLAYBACK;
    const bool a380=dynamic_cast<BAAirbus380JSONRigidBody*>(body)!=nullptr;
    _spoilerPanel->setEnabled(!playback);
    const QSignalBlocker rollBlock(_spoilerRoll), groundBlock(_spoilerGround), armBlock(_spoilerArmed), brakeBlock(_speedbrake);
    _spoilerRoll->setChecked(state.rollEnabled);
    _spoilerGround->setChecked(state.groundEnabled);
    _spoilerArmed->setChecked(state.armed);
    _speedbrake->setValue(qRound(state.speedbrake*100));
    _speedbrakeValue->setText(tr("Speedbrake command %1%").arg(_speedbrake->value()));
    const QStringList ground={tr("Disabled"),tr("Disarmed"),tr("Awaiting both main gear sides"),tr("Thrust above idle"),
                              tr("Awaiting a qualifying landing or rejected takeoff"),tr("Deployed"),tr("Bounce · retracting")};
    const QStringList speed={tr("Available"),tr("Main gear on ground"),tr("Thrust interlock"),tr("Flap interlock"),
                             tr("Outside scheduled speed range"),tr("Limited by flap setting or speed")};
    _spoilerStatus->setText(playback
        ? tr("Replay · %1").arg(a380 ? tr("No spoiler angles in the recording") : tr("Recorded actuator positions"))
        : tr("Ground dump %1 · %2\nMain gear L %3 / R %4 · Speedbrakes %5%6")
            .arg(state.groundEligible ? tr("eligible") : tr("inhibited"),ground.at(int(state.groundStatus)),
                 state.contact.left ? tr("ground") : tr("air"),state.contact.right ? tr("ground") : tr("air"),
                 speed.at(int(state.speedbrakeStatus)),state.diagnosticActive() ? tr("\nManual spoiler diagnostic active") : QString{}));
    const auto count=body->spoilerCount();
    _spoilerAngles->setFixedHeight(48+26*static_cast<int>(count));
    for (unsigned i=0;i<AirbusSpoilers::maximumGroups;++i)
    {
        _spoilerAngles->setRowHidden(i,i>=count);
        if (i<count)
            row(_spoilerAngles,i,{tr("%1 %2").arg(i<count/2 ? tr("Left") : tr("Right")).arg(i%(count/2)+1),
                playback ? QStringLiteral("—") : QString::number(body->spoilerTarget(i),'f',1),
                playback && a380 ? QStringLiteral("—") : QString::number(body->spoilerAngle(i),'f',1)});
    }
}

void AerodynamicDiagnosticsWindow::buildMassProperties()
{
    auto* layout=page(_tabs,tr("Mass Properties"));
    auto* root=layout->parentWidget();
    auto* options=new QHBoxLayout;
    layout->addLayout(options);
    _massModel=new QComboBox(root);
    _massModel->addItems({QStringLiteral("A320"),QStringLiteral("A380"),QStringLiteral("SR22")});
    _massPreset=new QComboBox(root);
    _massDistribution=new QComboBox(root);
    for (int i=0;i<5;++i)
        _massDistribution->addItem(QString::fromLatin1(MassProperties::name(static_cast<MassProperties::Distribution>(i))));
    _massDistribution->setCurrentIndex(1);
    options->addWidget(new QLabel(tr("Isolated preset"),root));
    options->addWidget(_massModel);
    options->addWidget(_massPreset);
    options->addWidget(_massDistribution);
    options->addStretch();
    _massReport=new QPlainTextEdit(root);
    _massReport->setReadOnly(true);
    layout->addWidget(_massReport,1);
    const auto presets=[this] {
        const QSignalBlocker blocker(_massPreset);
        _massPreset->clear();
        for (double mass : MassProperties::testMasses(static_cast<MassProperties::Aircraft>(_massModel->currentIndex())))
            _massPreset->addItem(tr("%1 kg").arg(mass,0,'f',mass==std::round(mass) ? 0 : 1),mass);
        refreshMassProperties();
    };
    connect(_massModel,&QComboBox::currentIndexChanged,this,presets);
    connect(_massPreset,&QComboBox::currentIndexChanged,this,&AerodynamicDiagnosticsWindow::refreshMassProperties);
    connect(_massDistribution,&QComboBox::currentIndexChanged,this,&AerodynamicDiagnosticsWindow::refreshMassProperties);
    presets();
}

void AerodynamicDiagnosticsWindow::refreshMassProperties()
{
    namespace mp=MassProperties;
    QString result;
    QTextStream out(&result);
    const auto write=[&](const mp::State& s) {
        out << tr("Mass %1 kg   CG X/Y/Z %2 m").arg(number(s.mass,2),vectorText(s.cg,4)) << '\n';
        const auto c=mp::conventional(s.inertia);
        out << tr("Roll / pitch / yaw  %1 / %2 / %3 kg m²").arg(number(c.e11,1),number(c.e22,1),number(c.e33,1)) << '\n';
        out << tr("Body inertia tensor (kg m², X right / Y up / Z aft)") << '\n';
        for (const auto& v : {Vector3D(s.inertia.e11,s.inertia.e12,s.inertia.e13),
                             Vector3D(s.inertia.e21,s.inertia.e22,s.inertia.e23),
                             Vector3D(s.inertia.e31,s.inertia.e32,s.inertia.e33)})
            out << "   " << vectorText(v,2) << '\n';
        if (const auto p=mp::principal(s.inertia); p && mp::realizable(*p) && s.mass>0)
        {
            for (int i=0;i<3;++i)
                out << tr("Principal %1   %2 kg m²   axis %3   radius %4 m")
                    .arg(i+1).arg(number(p->moments[i],1),vectorText(p->axes[i],4),number(std::sqrt(p->moments[i]/s.mass),3)) << '\n';
        }
        else
            out << tr("Invalid mass or inertia tensor") << '\n';
    };
    auto* body=_focusedBody();
    std::optional<mp::Aircraft> active;
    if (dynamic_cast<const BAAirbus320JSONRigidBody*>(body)) active=mp::Aircraft::A320;
    else if (dynamic_cast<const BAAirbus380JSONRigidBody*>(body)) active=mp::Aircraft::A380;
    else if (dynamic_cast<const SR22RigidBody*>(body)) active=mp::Aircraft::SR22;
    if (active)
    {
        const auto& p=mp::profile(*active);
        const auto s=mp::read(*body);
        out << tr("%1 current aircraft · read only").arg(QString::fromLatin1(p.name)) << '\n';
        out << tr("Simulator reference %1 kg   Calibration range %2–%3 kg")
            .arg(number(p.authoredMass,0),number(p.minimumTestMass,0),number(p.maximumTestMass,1)) << '\n';
        out << (s.mass>=p.minimumTestMass && s.mass<=p.maximumTestMass ? tr("Within scalar calibration mass range") :
            tr("Outside scalar calibration mass range")) << '\n';
        write(s);
        if (const auto mac=FlightCalibration::projectedMac(*body))
            out << tr("CG %1% of projected simulator MAC (%2 m), model datum only.")
                .arg(number(mac->percentage(s.cg.z),1),number(mac->chord,3)) << '\n';
        out << tr("Fuel and payload breakdown is unavailable for the active aircraft.") << "\n\n";
    }
    else
        out << tr("Select an A320, A380 or SR22 to see current mass properties.") << "\n\n";
    if (_massPreset->currentIndex()<0)
        return;
    const auto aircraft=static_cast<mp::Aircraft>(_massModel->currentIndex());
    const auto estimate=mp::loading(aircraft,_massPreset->currentData().toDouble(),
        static_cast<mp::Distribution>(_massDistribution->currentIndex()));
    out << tr("Isolated loading estimate · engineering assumptions") << '\n';
    out << QString::fromLatin1(estimate.status) << '\n';
    out << tr("Assumed empty %1 kg   Fuel %2 kg   Payload %3 kg")
        .arg(number(mp::profile(aircraft).estimatedEmpty,0),number(estimate.fuel,1),number(estimate.payload,1)) << '\n';
    if (estimate.state)
        write(*estimate.state);
    for (const auto& c : estimate.components)
        out << tr("%1   %2 kg   %3 m").arg(QString::fromLatin1(c.name),number(c.mass,1),vectorText(c.position,2)) << '\n';
    out << '\n' << tr("Simulator estimates. Flight Calibration continues to use the accepted CG and inertia. Its Apply Trim action sets the tested scalar mass.");
    out.flush();
    if (_lastMassReport!=result)
    {
        _lastMassReport=result;
        const int scroll=_massReport->verticalScrollBar()->value();
        _massReport->setPlainText(result);
        _massReport->verticalScrollBar()->setValue(scroll);
    }
}

void AerodynamicDiagnosticsWindow::refreshActiveTab()
{
    switch (_tabs->currentIndex())
    {
    case Overview: refreshOverview(); break;
    case Forces: refreshForces(); break;
    case Engines: refreshEngines(); break;
    case Recordings: refreshRecordings(); break;
    case Controls: break;
    case MouseControls: refreshMouseControls(); break;
    case Performance: refreshPerformance(); break;
    case Spoilers: refreshSpoilers(); break;
    case MassPropertyTab: refreshMassProperties(); break;
    case RotationTab: break; // The rotation page has its own visible-only timer.
    case GroundPhysicsTab: refreshGroundPhysics(); break;
    case FlightControlTab: refreshFlightControl(); break;
    case AtmosphereTab: refreshAtmosphere(); break;
    }
}

void AerodynamicDiagnosticsWindow::buildAtmosphere()
{
    auto* root = page(_tabs, tr("Atmosphere"));
    auto* profile = section(root, tr("Wind field"));
    note(tr("Controls affect live aerodynamic airflow. Apply starts a new synthetic gust and turbulence sequence. "
            "WX continues to control cloud cover and visibility."), profile);
    auto* fields = new QFormLayout;
    profile->addLayout(fields);
    auto* source = new QComboBox;
    source->addItems({tr("Calm"),tr("Manual"),tr("METAR surface wind")});
    fields->addRow(tr("Wind source"),source);
    const auto value = [fields](const QString& name,const QString& units,double min,double max,double initial) {
        auto* spin = new QDoubleSpinBox;
        spin->setRange(min,max);
        spin->setSuffix(units);
        spin->setValue(initial);
        fields->addRow(name,spin);
        return spin;
    };
    auto* surfaceFrom = value(tr("Surface wind from true"),tr(" °"),0,360,270);
    auto* surfaceSpeed = value(tr("Surface wind speed"),tr(" kt"),0,250,0);
    auto* up = value(tr("Surface updraught"),tr(" m/s"),-30,30,0);
    auto* upper = new QCheckBox(tr("Interpolate to upper-air wind"));
    fields->addRow(upper);
    auto* upperHeight = value(tr("Upper layer altitude MSL"),tr(" m"),1,20000,3000);
    auto* upperFrom = value(tr("Upper wind from true"),tr(" °"),0,360,270);
    auto* upperSpeed = value(tr("Upper wind speed"),tr(" kt"),0,250,0);
    auto* upperUp = value(tr("Upper updraught"),tr(" m/s"),-30,30,0);
    auto* event = new QCheckBox(tr("Enable one diagnostic gust"));
    fields->addRow(event);
    auto* gustFrom = value(tr("Gust from true"),tr(" °"),0,360,270);
    auto* gustSpeed = value(tr("Gust peak horizontal"),tr(" kt"),0,80,0);
    auto* gustUp = value(tr("Gust peak vertical"),tr(" m/s"),-30,30,0);
    auto* gustDuration = value(tr("Gust duration"),tr(" s"),0.1,60,8);
    auto* propagation = value(tr("Gust front speed (0 for uniform)"),tr(" m/s"),0,150,0);
    auto* metarGust = new QCheckBox(tr("Synthetic METAR gusts"));
    fields->addRow(metarGust);
    auto* turbulent = new QCheckBox(tr("Enable synthetic turbulence"));
    fields->addRow(turbulent);
    auto* rms = value(tr("Horizontal RMS per axis"),tr(" m/s"),0,15,0.7);
    auto* scale = value(tr("Turbulence length scale"),tr(" m"),20,3000,160);
    auto* seed = new QSpinBox;
    seed->setRange(0,std::numeric_limits<int>::max());
    fields->addRow(tr("Deterministic seed"),seed);

    const auto load = [=](const Atmosphere::Settings& settings) {
        const auto setWind = [](const Vector3D& wind,QDoubleSpinBox* from,QDoubleSpinBox* speed,QDoubleSpinBox* vertical) {
            if (wind.MagnitudeXZ() > 1.e-8)
                from->setValue(std::fmod(std::atan2(-wind.x,wind.z)*degreesPerRad+360.,360.));
            speed->setValue(wind.MagnitudeXZ()*knotsPerMps);
            vertical->setValue(wind.y);
        };
        source->setCurrentIndex(int(settings.source));
        setWind(settings.layers[0].velocity,surfaceFrom,surfaceSpeed,up);
        upper->setChecked(settings.layerCount>1);
        upperHeight->setValue(settings.layerCount>1 ? settings.layers[1].altitudeMsl : 3000);
        setWind(settings.layers[1].velocity,upperFrom,upperSpeed,upperUp);
        event->setChecked(settings.gust.peak.Magnitude()>0);
        setWind(settings.gust.peak,gustFrom,gustSpeed,gustUp);
        gustDuration->setValue(settings.gust.durationSeconds);
        propagation->setValue(settings.gust.propagationMps);
        metarGust->setChecked(settings.metarGusts);
        turbulent->setChecked(settings.turbulenceRms>0);
        rms->setValue(settings.turbulenceRms>0 ? settings.turbulenceRms : .7);
        scale->setValue(settings.turbulenceScaleM);
        seed->setValue(int(std::min<std::uint32_t>(settings.seed,std::numeric_limits<int>::max())));
    };
    load(_simulator.atmosphere().field().settings());
    auto* actions = new QHBoxLayout;
    auto* presets = new QComboBox;
    presets->addItems({tr("Custom"),tr("Calm"),tr("Light steady"),tr("Crosswind"),tr("Gusty"),tr("Light turbulence"),
                      tr("Moderate turbulence"),tr("METAR surface"),tr("Use WX manual wind")});
    auto* apply = new QPushButton(tr("Apply Wind"));
    auto* reset = new QPushButton(tr("Reset to Calm"));
    actions->addWidget(presets);
    actions->addWidget(apply);
    actions->addWidget(reset);
    profile->addLayout(actions);
    note(tr("Simulator presets. METAR wind is held constant above the station unless an upper layer is configured. "
            "Variable direction uses the selected surface heading. Synthetic gusts use only the excess above mean wind."),profile);
    connect(presets,&QComboBox::currentIndexChanged,this,[this,load](int preset) {
        if (!preset)
            return;
        Atmosphere::Settings settings;
        if (preset==8)
            settings=_simulator.manualWxWind();
        else if (preset>1)
        {
            settings.source = preset==7 ? Atmosphere::Source::Metar : Atmosphere::Source::Manual;
            settings.layerCount=1;
            settings.layers[0].velocity=Atmosphere::fromMeteorological(preset==3 ? 0 : 270,preset==3 ? 14 : 8);
            if (preset==4)
                settings.gust.peak=Atmosphere::fromMeteorological(0,12,2);
            if (preset==5 || preset==6)
                settings.turbulenceRms=preset==5 ? .7 : 1.7;
        }
        load(settings);
    });
    connect(apply,&QPushButton::clicked,this,[=] {
        Atmosphere::Settings settings;
        settings.source=static_cast<Atmosphere::Source>(source->currentIndex());
        settings.layerCount=upper->isChecked() ? 2 : 1;
        settings.layers[0]={0,Atmosphere::fromMeteorological(surfaceFrom->value(),surfaceSpeed->value(),up->value())};
        settings.layers[1]={upperHeight->value(),Atmosphere::fromMeteorological(upperFrom->value(),upperSpeed->value(),upperUp->value())};
        if (event->isChecked())
            settings.gust={Atmosphere::fromMeteorological(gustFrom->value(),gustSpeed->value(),gustUp->value()),
                1,gustDuration->value(),propagation->value()};
        settings.metarGusts=metarGust->isChecked();
        settings.turbulenceRms=turbulent->isChecked() ? rms->value() : 0;
        settings.turbulenceScaleM=scale->value();
        settings.seed=std::uint32_t(seed->value());
        _simulator.configureAtmosphere(settings);
        refreshAtmosphere();
    });
    connect(reset,&QPushButton::clicked,this,[this,load,presets] {
        presets->setCurrentIndex(1);
        load({});
        _simulator.configureAtmosphere({});
        refreshAtmosphere();
    });
    auto* diagnostics=section(root,tr("Airflow at the selected vehicle"));
    _atmosphereReading=new QLabel;
    _atmosphereReading->setWordWrap(true);
    _atmosphereReading->setTextInteractionFlags(Qt::TextSelectableByMouse);
    _atmosphereReading->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    diagnostics->addWidget(_atmosphereReading);
    _atmosphereProbes=new QCheckBox(tr("Show representative wing and tail samples"));
    diagnostics->addWidget(_atmosphereProbes);
    root->addStretch();
}

void AerodynamicDiagnosticsWindow::refreshAtmosphere()
{
    const auto* body=_focusedBody();
    if (!body)
    {
        _atmosphereReading->setText(tr("Select a vehicle to sample the field."));
        return;
    }
    const auto& weather=_simulator.atmosphere();
    const auto& field=weather.field();
    const bool replay=body->getState()==JSONRigidBody::STATE::PLAYBACK;
    const auto time=replay ? body->recordedAtmosphereSeconds() : weather.seconds();
    const auto pos=body->position();
    const auto recorded=body->instrumentWindWorld();
    if (replay && !recorded)
    {
        _atmosphereReading->setText(tr("This BIN has no recorded atmospheric wind. Replay instruments use a still-air estimate."));
        return;
    }
    const auto sample=replay ? Atmosphere::Sample{} : field.sample(pos,time);
    const auto wind=replay ? *recorded : sample.total();
    const auto text=[&](const Vector3D& vector) {
        const auto enu=Atmosphere::toGeographic(pos,vector);
        return QStringLiteral("%1 / %2 / %3 m/s").arg(number(enu.x),number(-enu.z),number(enu.y));
    };
    const auto settings=field.settings();
    const QStringList sources{tr("Calm"),tr("Manual"),tr("METAR surface")};
    QString reading=replay ? tr("BIN recorded CG wind · simulation time %1 s\n").arg(number(time)) :
        tr("%1 · simulation time %2 s · seed %3\n").arg(sources[int(settings.source)],number(time)).arg(settings.seed);
    if (!replay)
        reading+=tr("East / North / Up\nMean %1\nGust %2\nTurbulence %3\n").arg(text(sample.mean),text(sample.gust),text(sample.turbulence));
    reading+=tr("Total east / north / up  %1\n").arg(text(wind));
    const auto ground=Atmosphere::toGeographic(pos,body->velocity());
    const auto air=ground-Atmosphere::toGeographic(pos,wind);
    const auto heading=body->getEuler().y;
    const auto relative=QVRotate(~MathSupport<double>::MakeQHeading(heading), Atmosphere::toGeographic(pos,wind));
    const double track=std::fmod(GPSLocation::calcBearingXZ({},ground)+360.,360.);
    reading+=tr("Headwind %1 kt · crosswind toward right %2 kt · updraught %3 m/s\n"
                "TAS %4 kt · ground speed %5 kt · heading %6° · track %7°").arg(
        signedNumber(relative.z*knotsPerMps,1),signedNumber(relative.x*knotsPerMps,1),signedNumber(relative.y,1),
        number(air.Magnitude()*knotsPerMps,1),number(ground.MagnitudeXZ()*knotsPerMps,1),number(heading,1),number(track,1));
    if (!replay && _atmosphereProbes->isChecked())
    {
        const double span=dynamic_cast<const BAAirbus380JSONRigidBody*>(body) ? 79.75 :
            dynamic_cast<const BAAirbus320JSONRigidBody*>(body) ? 34.1 :
            dynamic_cast<const SR22RigidBody*>(body) ? 11.67 :
            dynamic_cast<const HarrierJSONRigidBody*>(body) ? 9.25 : 0;
        if (span>0)
        {
            const auto local=[&](const Vector3D& displacement) {
                return text(field.sample(pos+body->toNonLocalFrame(displacement),time).total());
            };
            reading+=tr("\nLeft wing %1\nRight wing %2\nAft probe %3").arg(
                local({-.4*span,0,0}),local({.4*span,0,0}),local({0,0,.28*span}));
        }
    }
    _atmosphereReading->setText(reading);
}

void AerodynamicDiagnosticsWindow::refreshOverview()
{
    const auto aircraft = _simulator.flightEnvelopeAircraft();
    _envelopePanel->setVisible(aircraft.has_value());
    if (aircraft)
    {
        const QSignalBlocker blocker(_alphaAdvisory);
        _alphaAdvisory->setChecked(_simulator.alphaAdvisory(*aircraft));
        const auto& envelope = _simulator.flightEnvelope();
        const auto value = [&](std::optional<double> reading, int decimals = 1) {
            return envelope && reading ? number(*reading, decimals) : unavailable;
        };
        const auto reading = envelope.value_or(FlightEnvelope::Reading{});
        const auto& tape = reading.tape;
        using Manoeuvre = SpeedTapeEnvelope::Manoeuvre;
        const QString manoeuvre = tape.manoeuvre == Manoeuvre::GreenDot ? tr("Green Dot (kt)")
            : tape.manoeuvre == Manoeuvre::Slat ? tr("S speed (kt)")
            : tape.manoeuvre == Manoeuvre::Flap ? tr("F speed (kt)") : tr("Manoeuvring speed (kt)");
        row(_envelopeTable, 0, {tr("PFD calibrated airspeed (kt)"), value(reading.casKnots)});
        row(_envelopeTable, 1, {tr("Mach"), value(reading.mach, 3)});
        row(_envelopeTable, 2, {manoeuvre, value(tape.manoeuvreKnots)});
        row(_envelopeTable, 3, {tr("VFE NEXT (kt)"), value(tape.nextFlapKnots)});
        row(_envelopeTable, 4, {tr("VMAX (kt)"), value(reading.vmaxKnots)});
        row(_envelopeTable, 5, {tr("Estimated 1 g stall speed (kt)"), value(reading.stallKnots)});
        row(_envelopeTable, 6, {tr("Estimated VLS (kt)"), value(reading.vlsKnots)});
        row(_envelopeTable, 7, {tr("Actual body AoA (°)"), value(reading.aoaDeg)});
        row(_envelopeTable, 8, {tr("Reference zero-lift body AoA (°)"),
            reading.sampledPeakAlphaDeg ? value(reading.zeroLiftDeg) : unavailable});
        row(_envelopeTable, 9, {tr("Alpha Prot / Max body AoA (°)"),
            reading.sampledPeakAlphaDeg ? tr("%1 / %2").arg(value(reading.alphaProtDeg), value(reading.alphaMaxDeg))
                                        : unavailable});
        row(_envelopeTable, 10, {tr("Estimated Alpha Prot speed (kt)"), value(reading.estimatedProtKnots)});
        row(_envelopeTable, 11, {tr("Estimated Alpha Max speed (kt)"), value(reading.estimatedMaxKnots)});
        const QStringList configurations{tr("0"), tr("1"), tr("1+F"), tr("2"), tr("3"), tr("FULL")};
        row(_envelopeTable, 12, {tr("Flap lever / configuration"),
            envelope ? tr("%1 / %2").arg(reading.lever).arg(configurations.value(reading.configuration)) : unavailable});
        row(_envelopeTable, 13, {tr("Actual flap / slat (°)"),
            envelope ? tr("%1 / %2").arg(value(reading.flapDeg), value(reading.slatDeg)) : unavailable});
        row(_envelopeTable, 14, {tr("Current flap limit (kt)"), value(reading.currentFlapLimitKnots)});
        row(_envelopeTable, 15, {tr("Sampled peak-lift body AoA (°)"),
            reading.sampledPeakAlphaDeg ? value(reading.sampledPeakAlphaDeg) : tr("Outside sampled envelope")});
    }

    const bool liveSample = _sample && _sampleBody == _aircraft({});
    _overviewData->setVisible(liveSample);
    if (!liveSample)
    {
        if (aircraft == FlightEnvelope::Aircraft::A380)
            status(_overviewStatus, _simulator.flightEnvelope() ? tr("A380 PFD speed envelope")
                                                                : tr("A380 speed-envelope data unavailable"), muted);
        else
            status(_overviewStatus, tr("Waiting for a completed step from a focused, live A320."), muted);
        return;
    }
    const auto& s = *_sample;
    status(_overviewStatus, tr("Live A320 sample   ·   Simulation %1 s").arg(number(s.simulationSeconds)), green);
    const auto optionalAngle = [](std::optional<double> angle) { return angle ? number(*angle, 1) : unavailable; };
    row(_flight, 0, {tr("Solver EAS proxy (kt)"), number(s.ias * knotsPerMps, 1)});
    row(_flight, 1, {tr("TAS (kt)"), number(s.tas * knotsPerMps, 1)});
    row(_flight, 2, {tr("Groundspeed (kt)"), number(s.groundSpeed * knotsPerMps, 1)});
    row(_flight, 3, {tr("Mach"), number(s.mach, 3)});
    row(_flight, 4, {tr("Altitude (m)"), number(s.altitude, 1)});
    row(_flight, 5, {tr("Angle of attack (°)"), signedNumber(s.aoa)});
    row(_flight, 6, {tr("Sideslip (°)"), signedNumber(s.sideslip)});
    row(_flight, 7, {tr("Rates XYZ (°/s)"), vectorText(s.rates * degreesPerRad)});
    row(_atmosphere, 0, {tr("Mass (kg)"), number(s.mass, 1)});
    row(_atmosphere, 1, {tr("Air density (kg/m³)"), number(s.density, 4)});
    row(_atmosphere, 2, {tr("Dynamic pressure (Pa)"), number(s.dynamicPressure, 1)});
    row(_atmosphere, 3, {tr("CG XYZ (m)"), vectorText(s.cg)});
    row(_atmosphere, 4, {tr("Simulation time (s)"), number(s.simulationSeconds)});
    row(_configuration, 0, {tr("Flap lever"), QString::number(s.flapLever)});
    row(_configuration, 1, {tr("Active configuration"), configurations.value(s.flapConfiguration, unavailable)});
    row(_configuration, 2, {tr("Actual flaps (°)"), optionalAngle(s.flap)});
    row(_configuration, 3, {tr("Actual slats (°)"), optionalAngle(s.slat)});
    row(_configuration, 4, {tr("Commanded elevator (°)"), signedNumber(s.elevatorCommand)});
    row(_configuration, 5, {tr("Actual elevator left (°)"), signedNumber(s.elevatorLeft)});
    row(_configuration, 6, {tr("Actual elevator right (°)"), signedNumber(s.elevatorRight)});
    row(_configuration, 7, {tr("Actual stabiliser left (°)"), signedNumber(s.trimLeft)});
    row(_configuration, 8, {tr("Actual stabiliser right (°)"), signedNumber(s.trimRight)});
    row(_configuration, 9, {tr("Gear extension (%)"), number(s.gearExtension * 100, 0)});
}

void AerodynamicDiagnosticsWindow::refreshForces()
{
    const bool liveSample = _sample && _sampleBody == _aircraft({});
    _forceData->setVisible(liveSample);
    if (!liveSample)
    {
        status(_forceStatus, tr("Force and moment data require a focused, live A320."), muted);
        return;
    }
    const auto& s = *_sample;
    status(_forceStatus, tr("Live A320 loads   ·   Signed bars share a scale within each panel"), green);
    constexpr double kilo = 0.001;
    const auto wing = subtotal(s, {ForceGroup::LeftWing, ForceGroup::RightWing});
    const auto tail = subtotal(s, {ForceGroup::LeftTail, ForceGroup::RightTail});
    const auto thrust = subtotal(s, {ForceGroup::LeftEngine, ForceGroup::RightEngine});
    static_cast<SignedBars*>(_pitchBars)->setValues({wing.moment.x * kilo, tail.moment.x * kilo, thrust.moment.x * kilo});
    static_cast<SignedBars*>(_forceBars)->setValues({s.total.force.x * kilo, s.total.force.y * kilo, s.total.force.z * kilo});
    static_cast<SignedBars*>(_momentBars)->setValues({s.total.moment.x * kilo, s.total.moment.y * kilo, s.total.moment.z * kilo});
    static_cast<ForceDiagram*>(_forceDiagram)->setSample(s);
    for (std::size_t i = 0; i < s.components.size(); ++i)
    {
        const auto& c = s.components[i];
        const QString drag = number(c.drag * kilo, 1);
        const bool gear = i == static_cast<std::size_t>(ForceGroup::GearDrag);
        const auto liftDrag = c.area > 0 ? number(c.lift * kilo, 1) + QStringLiteral(" / ") + drag
            : gear ? unavailable + QStringLiteral(" / ") + drag : unavailable;
        row(_components, static_cast<int>(i), {QString::fromLatin1(forceGroupNames[i]),
            vectorText(c.wrench.force * kilo, 1), vectorText(c.wrench.moment * kilo, 1),
            c.area > 0 ? vectorText(c.intrinsicMoment * kilo, 1) : unavailable,
            liftDrag, c.positionWeight > 0 ? vectorText(representativePoint(c), 1) : unavailable});
    }
    const auto balance = [&](int index, const QString& label, const DiagnosticWrench& wrench, int precision = 1) {
        row(_balance, index, {label, vectorText(wrench.force * kilo, precision), vectorText(wrench.moment * kilo, precision)});
    };
    balance(0, tr("Aerodynamic"), subtotal(s, {ForceGroup::LeftWing, ForceGroup::RightWing, ForceGroup::LeftTail,
                                              ForceGroup::RightTail, ForceGroup::Fin, ForceGroup::GearDrag}));
    balance(1, tr("Thrust"), thrust);
    balance(2, tr("Gravity"), component(s, ForceGroup::Gravity).wrench);
    balance(3, tr("Ground"), component(s, ForceGroup::Ground).wrench);
    balance(4, tr("Other"), component(s, ForceGroup::Other).wrench);
    balance(5, tr("Solver net"), s.total);
    balance(6, tr("Residual"), s.residual, 3);
    balance(7, tr("Integration adjustment"), s.integrationAdjustment, 3);
    const auto unexplained = s.residual - s.integrationAdjustment;
    balance(8, tr("Unexplained"), unexplained, 3);
    const auto visible = [](const Vector3D& v) {
        // Reconciliation is shown to 0.001 kN and kN·m.
        return std::abs(v.x) >= .5 || std::abs(v.y) >= .5 || std::abs(v.z) >= .5;
    };
    const bool limited = visible(s.integrationAdjustment.moment);
    const bool unresolved = visible(unexplained.force) || visible(unexplained.moment);
    const auto limiter = limited ? tr("Torque limiter intervention") : tr("No torque adjustment at display precision");
    status(_limiter, unresolved ? tr("%1   ·   Unexplained residual").arg(limiter) : limiter,
           limited || unresolved ? amber : green);
    for (int index = 0; index < 2; ++index)
    {
        const auto& c = component(s, index == 0 ? ForceGroup::LeftTail : ForceGroup::RightTail);
        row(_tail, index, {index == 0 ? tr("Left") : tr("Right"),
            c.area > 0 ? vectorText(c.wakeSum * (1.0 / c.area)) : unavailable,
            c.area > 0 ? signedNumber(c.aoaSum / c.area) : unavailable});
    }
}

void AerodynamicDiagnosticsWindow::refreshEngines()
{
    auto* body = _focusedBody();
    const bool replay = body && body->getState() == JSONRigidBody::STATE::PLAYBACK;
    auto* harrier=dynamic_cast<HarrierJSONRigidBody*>(body);
    _harrierPropulsionPanel->setVisible(harrier!=nullptr);
    if (!harrier)
        _harrierHoverPanel->hide();
    QString name;
    int count = 0;
    const auto spoolRow = [&](int index, const TurbofanDynamics::State& state, bool n3, bool proxy = false,
                              std::optional<double> pitch = std::nullopt) {
        const bool recordedOrLive = !replay || state.recorded;
        row(_engineTable, index, {QString::number(index + 1),
            recordedOrLive ? number(state.throttlePercent, 1) : unavailable,
            recordedOrLive ? number(state.commandedN1, 1) : unavailable,
            recordedOrLive || proxy ? number(state.n1, 1) : unavailable,
            recordedOrLive || proxy ? number(state.n2, 1) : unavailable,
            recordedOrLive && n3 ? number(state.n3, 1) : unavailable, unavailable,
            recordedOrLive ? number(state.thrustNewtons * .001, 2) : unavailable,
            pitch ? signedNumber(*pitch * .001) : unavailable});
    };
    if (const auto* a320 = dynamic_cast<const BAAirbus320JSONRigidBody*>(body))
    {
        name = tr("A320 · CFM56-5B");
        count = 2;
        const bool liveSample = !replay && _sample && _sampleBody == a320;
        for (int i = 0; i < count; ++i)
        {
            const auto group = i == 0 ? ForceGroup::LeftEngine : ForceGroup::RightEngine;
            const auto state = a320->engineState(i == 0, replay);
            const bool proxy = replay && !state.recorded;
            if (proxy)
                name = tr("A320 · Legacy replay spool estimates");
            spoolRow(i, liveSample ? _sample->engines[i] : state, false, proxy,
                     liveSample ? std::optional<double>(component(*_sample, group).wrench.moment.x) : std::nullopt);
        }
    }
    else if (const auto* a380 = dynamic_cast<const BAAirbus380JSONRigidBody*>(body))
    {
        name = tr("A380 · Trent 970");
        count = 4;
        for (int i = 0; i < count; ++i)
            spoolRow(i, a380->engineState(i, replay), true);
    }
    else if (harrier)
    {
        name = tr("Harrier · Pegasus");
        count = 1;
        const auto engine=harrier->engineState(replay);
        spoolRow(0,engine,false);
        _harrierNozzleCommand->setEnabled(!replay);
        _harrierNozzleApply->setEnabled(!replay);
        _harrierNozzles->setVisible(!replay);
        _harrierReactionJets->setVisible(!replay);
        {
            const QSignalBlocker modeBlocker(_harrierAssistanceMode), budgetBlocker(_harrierThrustManagement);
            const QSignalBlocker transitionBlocker(_harrierTransition);
            const auto& feeder=harrier->_engineFG;
            const auto mode=feeder.assistanceMode;
            const auto& settings=feeder.hoverSettings;
            const auto& hover=feeder.hoverState();
            const bool selected=settings.mode!=HarrierHover::Mode::Off;
            const bool landing=settings.mode==HarrierHover::Mode::Landing;
            _harrierAssistanceMode->setCurrentIndex(selected?2+int(settings.mode):int(mode));
            _harrierAssistanceMode->setEnabled(!replay);
            _harrierTransition->setChecked(feeder.transitionEnabled);
            _harrierTransition->setEnabled(!replay);
            _harrierThrustManagement->setChecked(selected || feeder.transitionEnabled || feeder.manageReactionBudget);
            _harrierThrustManagement->setEnabled(!replay && !selected && !feeder.transitionEnabled &&
                                                mode!=HarrierAssistance::Mode::Stage5);
            _harrierAssistanceReset->setEnabled(!replay);
            _harrierHoverPanel->setVisible(selected || replay || hover.drivingThrottle);
            const QSignalBlocker verticalBlock(_harrierVerticalTarget), altitudeBlock(_harrierAltitudeTarget),
                descentBlock(_harrierDescentRate), positionBlock(_harrierPositionHold), landingBlock(_harrierLandingArmed);
            _harrierVerticalTarget->setEnabled(!replay && settings.mode==HarrierHover::Mode::VerticalSpeed);
            _harrierVerticalTarget->setValue(settings.verticalSpeed);
            _harrierAltitudeTarget->setEnabled(!replay && (settings.mode==HarrierHover::Mode::Altitude ||
                                                           settings.mode==HarrierHover::Mode::Hover));
            if (!_harrierAltitudeTarget->hasFocus())
                _harrierAltitudeTarget->setValue(settings.altitude.value_or(hover.altitudeCaptured?
                                                hover.altitudeTarget:harrier->Height()));
            _harrierDescentRate->setEnabled(!replay && landing);
            _harrierDescentRate->setValue(settings.descentSpeed);
            _harrierPositionHold->setEnabled(!replay && HarrierHover::isHorizontal(settings.mode));
            _harrierPositionHold->setChecked(settings.positionHold);
            _harrierLandingArmed->setEnabled(!replay && landing);
            _harrierLandingArmed->setChecked(settings.landingArmed);
            _harrierCaptureHover->setEnabled(!replay && selected);
            _harrierCancelLanding->setEnabled(!replay && landing);
        }
        if (replay)
        {
            _harrierPropulsionStatus->setText(engine.recorded
                ? tr("Recorded actual nozzle: %1°. Live command and per-nozzle loads are unavailable in this replay.")
                      .arg(number(harrier->nozzleDegrees(true),1))
                : tr("Extended nozzle and engine diagnostics are unavailable in this legacy replay."));
            _harrierReactionStatus->setText(tr("Historical reaction-control forces and pilot demands are unavailable."));
            _harrierAssistanceStatus->setText(tr("Historical assistance state is unavailable."));
            _harrierHoverStatus->setText(tr("Historical hover and landing telemetry is unavailable."));
            _harrierTransitionStatus->setText(tr("Historical transition-controller telemetry is unavailable."));
        }
        else
        {
            const auto target=harrier->commandedNozzleDegrees(),actual=harrier->nozzleDegrees();
            const auto movement=std::abs(target-actual)<.01f ? tr("Holding") :
                target>actual ? tr("Deploying") : tr("Retracting");
            auto telemetry=tr("Command %1° · actual %2° · %3\nTravel %4–%5° · rate %6°/s · limit %7°/s\n"
                              "Available %8 kN · engine output %9 kN")
                .arg(number(target,1),number(actual,1),movement,
                     number(HarrierJSONRigidBody::minimumNozzleDegrees,0),number(HarrierJSONRigidBody::maximumNozzleDegrees,0),
                     signedNumber(harrier->actualNozzleRate(),1),number(harrier->nozzleRateLimit(),0),
                     number(engine.availableThrustNewtons*.001,2),
                     number(engine.thrustNewtons*.001,2));
            const auto components=[](const Vector3D& v) {
                return QStringLiteral("%1 / %2 / %3").arg(signedNumber(v.x),signedNumber(v.y),signedNumber(v.z));
            };
            const QStringList names{tr("Front left"),tr("Front right"),tr("Rear left"),tr("Rear right")};
            // Sample the next production force pass while the tab is active.
            harrier->requestFlowFrame();
            const auto frame=harrier->flowFrame();
            Vector3D force,moment;
            int index=0;
            double applied=0;
            if (frame && !frame->recorded)
                for (const auto& load:frame->loads)
                    if (load.resolvedNozzle && index<4)
                    {
                        force+=load.force;
                        moment+=load.moment;
                        applied+=load.force.Magnitude();
                        row(_harrierNozzles,index,{names[index],components(load.position),
                            number(load.force.Magnitude()*.001,2),components(load.force*.001),components(load.moment*.001)});
                        ++index;
                    }
            for (int i=index;i<4;++i)
                row(_harrierNozzles,i,{names[i],unavailable,unavailable,unavailable,unavailable});
            if (index==4)
                telemetry+=tr("\nMain nozzles %1 kN · forward %2 · up %3 · right %4 kN\n"
                              "Main moment XYZ %5 kN·m · CG XYZ %6 m\nNet force XYZ %7 kN · net moment XYZ %8 kN·m")
                    .arg(number(applied*.001,2),signedNumber(-force.z*.001),signedNumber(force.y*.001),
                         signedNumber(force.x*.001),components(moment*.001),components(frame->cg),
                         components(frame->totalForce*.001),components(frame->totalMoment*.001));
            else telemetry+=tr("\nLive nozzle loads appear after the next simulation step.");
            _harrierPropulsionStatus->setText(telemetry);
            const auto& reaction=harrier->_engineFG.reactionState();
            const auto& transition=harrier->_engineFG.transitionState();
            if (transition.engagement>0.)
            {
                const auto kNm=[&](const Vector3D& moment) { return components(moment*.001); };
                QString limits;
                if ((transition.requested-transition.allocated).Magnitude()>100.)
                    limits+=tr(" · axis authority");
                if (reaction.scale<.999)
                    limits+=tr(" · shared thrust");
                if (transition.verticalMargin<0. && transition.mode!=HarrierTransition::Mode::Conventional)
                    limits+=tr(" · vertical deficit");
                _harrierTransitionStatus->setText(tr(
                    "%1 · %2% engaged%3 · dynamic pressure %4 Pa\n"
                    "Pitch / yaw / roll authority (kN·m) · aerodynamic %5 · reaction %6\n"
                    "Reaction share XYZ %7% · surface target / actual XYZ %8 / %9°\n"
                    "Moment XYZ (kN·m) · requested %10 · allocated %11\n"
                    "Estimated combined delivery %12 · residual %13\n"
                    "Net vertical margin %14 kN · throttle and nozzle remain pilot-commanded in transition")
                    .arg(QString::fromLatin1(HarrierTransition::modeLabel(transition.mode)),
                         number(100*transition.engagement,0),limits,
                         number(transition.dynamicPressure,0),kNm(transition.aerodynamic),kNm(transition.reaction),
                         components(transition.weight*100.),components(transition.surfaceTarget),
                         components(transition.surfaceActual),kNm(transition.requested),kNm(transition.allocated),
                         kNm(transition.delivered),kNm(transition.unmet),signedNumber(transition.verticalMargin*.001)));
            }
            else
                _harrierTransitionStatus->setText(!harrier->_engineFG.transitionEnabled ? tr("Transition blending off.") :
                    transition.ground ? tr("Armed · inhibited by wheel contact.") :
                                        tr("Armed · waiting for active pilot input."));
            const auto reactionNames=QStringList{tr("Left wing"),tr("Right wing"),tr("Front pitch"),tr("Rear pitch"),tr("Rear yaw")};
            const AircraftEngineNozzleBleeder* jets[]{&harrier->_leftWingBleed,&harrier->_rightWingBleed,
                &harrier->_frontPitchBleed,&harrier->_rearPitchBleed,&harrier->_rearYawBleed};
            Vector3D reactionMoment;
            double requested=0,delivered=0;
            for (int i=0;i<5;++i)
            {
                const auto& load=jets[i]->reactionLoad();
                requested+=std::abs(load.requested);
                delivered+=std::abs(load.delivered);
                reactionMoment+=load.moment;
                row(_harrierReactionJets,i,{reactionNames[i],signedNumber(load.requested,1),signedNumber(load.delivered,1),
                    components(load.force),components(load.moment)});
            }
            QString availability;
            if (!reaction.enabled) availability=tr("Inhibited · no active pilot input source");
            else if (reaction.nozzleFactor==0) availability=tr("Inhibited · actual main nozzles forward");
            else if (reaction.speedFactor==0) availability=tr("Inhibited · airspeed outside reaction envelope");
            else if (reaction.budget<=0) availability=tr("Inhibited · no engine thrust budget");
            else if (reaction.scale<.9999) availability=tr("Saturated · shared proportional limit");
            else availability=tr("Available");
            _harrierReactionStatus->setText(tr("Reaction control · %1\nPilot pitch / yaw / roll %2 · body rates XYZ %3 rad/s\n"
                "Neutral-input damping XYZ %4 rad/s² · gate %5 m/s, %6% authority\n"
                "Requested %7 N · delivered %8 N · budget used %9%\nMain thrust budget %10 N · reaction moment XYZ %11 N·m")
                .arg(availability,components(reaction.pilot),
                     components(reaction.enabled?reaction.rates:harrier->angularVelocity()),components(reaction.damping),
                     reaction.enabled?number(reaction.airspeed,1):unavailable,
                     number(100*reaction.speedFactor*reaction.nozzleFactor,1),
                     number(requested,1),number(delivered,1),number(reaction.budget>0?100*delivered/reaction.budget:0,1),
                     number(std::max(0.,reaction.budget-delivered),1),components(reactionMoment)));
            const auto& control=reaction.assistance;
            if (!reaction.supportSample)
                _harrierAssistanceStatus->setText(tr("No active assistance sample."));
            else
            {
                const auto quaternion=[&](const QuarternionD& q) {
                    return number(q.n,4)+QStringLiteral(" / ")+components(q.v);
                };
                const double support=reaction.aeroUp+reaction.propulsionUp;
                QString limits;
                if (reaction.supportLimited) limits+=tr(" · main thrust reserved");
                if (support<reaction.weight) limits+=tr(" · vertical deficit");
                if ((reaction.requestedMoment-reaction.achievableMoment).Magnitude()>1.)
                    limits+=tr(" · unmet control demand");
                _harrierAssistanceStatus->setText(tr(
                    "Actual quaternion %1 · captured %2\n"
                    "Centred axes XYZ %3 · attitude error XYZ %4°\n"
                    "Commanded body rates XYZ %5 rad/s\n"
                    "Requested / achievable / delivered moments (N·m)\n%6 / %7 / %8\n"
                    "Unmet moment XYZ %9 N·m\n"
                    "Propulsion XYZ %10 kN · aero / propulsive upward %11 / %12 kN\n"
                    "Vertical support %13 kN · margin %14 kN%15")
                    .arg(quaternion(control.attitude),control.captured?quaternion(control.reference):unavailable,
                         components(control.neutral),components(control.error*degreesPerRad),
                         components(control.commandedRate),components(reaction.requestedMoment),
                         components(reaction.achievableMoment),components(reaction.deliveredMoment),
                         components(reaction.requestedMoment-reaction.deliveredMoment),
                         components(reaction.propulsionForce*.001),number(reaction.aeroUp*.001,2),
                         number(reaction.propulsionUp*.001,2),number(support*.001,2),
                         signedNumber((support-reaction.weight)*.001),limits));
            }
            const auto& hover=harrier->_engineFG.hoverState();
            using HarrierHover::Status;
            QString state;
            switch (hover.status)
            {
                case Status::WaitingInput: state=tr("Armed · engage mouse or joystick"); break;
                case Status::Nozzle: state=tr("Inhibited · nozzle angle or thrust projection"); break;
                case Status::Airspeed: state=tr("Inhibited · airspeed"); break;
                case Status::Surface: state=tr("Armed · landing switch or surface unavailable"); break;
                case Status::Ground: state=tr("Inhibited · wheel contact · rearm after manual liftoff"); break;
                case Status::Manual: state=tr("Manual throttle override · reset or reselect to rearm"); break;
                case Status::Active: state=hover.activeMode!=HarrierHover::Mode::Off?tr("Active"):tr("Armed"); break;
                case Status::Limited: state=tr("Limited · thrust or vertical acceleration"); break;
                case Status::Touchdown: state=tr("Touchdown latched · throttle returning to idle"); break;
                case Status::Transition: state=tr("Inhibited · transition conditions or nozzle override"); break;
                default: state=tr("Armed"); break;
            }
            _harrierHoverStatus->setText(tr(
                "%1 · %2 throttle %3% · manual %4%\n"
                "Altitude MSL %5 m · terrain clearance %6 m · vertical speed %7 / %8 m/s\n"
                "Altitude target %9 m · error %10 m · loaded wheels %11\n"
                "Ground velocity XYZ %12 m/s · demand %13 m/s\n"
                "Position error XYZ %14 m · maximum projected vertical margin %15 kN\n"
                "TAS %16 m/s · pitch / heading / bank XYZ %17°")
                .arg(state,hover.drivingThrottle?tr("Automatic"):tr("Manual"),number(hover.throttle,1),
                     number(harrier->getPower(0),1),number(harrier->Height(),1),
                     hover.ground.valid?number(hover.ground.clearance,2):unavailable,
                     signedNumber(hover.verticalSpeed),signedNumber(hover.verticalDemand),
                     hover.altitudeCaptured?number(hover.altitudeTarget,1):unavailable,
                     hover.altitudeCaptured?signedNumber(hover.altitudeTarget-hover.altitude):unavailable,
                     QString::number(hover.ground.contacts),components(hover.groundVelocity),
                     components(hover.velocityDemand),components(hover.positionError),signedNumber(hover.maximumMargin*.001),
                     number(harrier->relativeAirflow(harrier->_engineFG.getWeather(),harrier->cg()).Magnitude(),1),
                     components(harrier->getEuler())));
        }
    }
    else if (auto* sr22 = dynamic_cast<SR22RigidBody*>(body))
    {
        name = tr("SR22 · Piston propeller");
        count = 1;
        const auto thrust = sr22->thrustNewtons(replay);
        row(_engineTable, 0, {QStringLiteral("1"), thrust ? number(sr22->getPower(0), 1) : unavailable,
            unavailable, unavailable, unavailable, unavailable, number(sr22->rpm(), 0),
            thrust ? number(*thrust * .001, 2) : unavailable, unavailable});
    }
    _engineTable->setVisible(count != 0);
    for (int i = 0; i < _engineTable->rowCount(); ++i)
        if (_engineTable->isRowHidden(i) != (i >= count))
            _engineTable->setRowHidden(i, i >= count);
    _engineTable->setFixedHeight(48 + count * 26);
    status(_engineStatus, count == 0 ? tr("Engine telemetry is unavailable for the selected vehicle.")
        : replay ? tr("%1   ·   Replay").arg(name) : name, count == 0 ? muted : replay ? amber : green);
}

void AerodynamicDiagnosticsWindow::refreshRecordings()
{
    auto* focus = _focusedBody();
    const bool unsaved = focus && focus->hasUnsavedReplay();
    status(_recordingMode, isRecording() ? toolbarStatus() : unsaved ? tr("Unsaved recording in memory") : tr("Ready"),
           isRecording() ? red : unsaved ? amber : green);
    _recordButton->setText(isRecording() ? tr("Stop Recording") : tr("Record"));
    const auto folder = tr("Recording folder · %1").arg(QDir::toNativeSeparators(_directory));
    if (_recordingFolder->text() != folder)
        _recordingFolder->setText(folder);
    const bool hasCsv = dynamic_cast<BAAirbus320JSONRigidBody*>(focus) != nullptr;
    _csvButton->setEnabled(isRecording() ? !_nativeRecording : hasCsv);
    _saveAsButton->setEnabled(!isRecording() && hasCsv);
    _saveReplayButton->setEnabled(!isRecording() && focus && focus->getFlightRecorder().hasRecording());
    _memoryReplayButton->setEnabled(_saveReplayButton->isEnabled());
    _memoryReplayButton->setText(focus && focus->getState() == JSONRigidBody::STATE::PLAYBACK
        ? tr("Exit Replay") : tr("Play Memory Replay"));
}

void AerodynamicDiagnosticsWindow::showRecordingLibrary()
{
    if (_tabs->currentIndex() == Recordings)
        refreshLibrary();
    else
        _tabs->setCurrentIndex(Recordings);
    refreshRecordings();
    showAndActivate();
}

void AerodynamicDiagnosticsWindow::showAndActivate()
{
    if (isMinimized())
        setWindowState(windowState() & ~Qt::WindowMinimized);
    show();
    raise();
    activateWindow();
}

void AerodynamicDiagnosticsWindow::refreshLibrary(const QString& newlySavedPath)
{
    const int oldRow = _library->currentRow();
    const auto* oldItem = oldRow >= 0 ? _library->item(oldRow, 0) : nullptr;
    const auto oldPath = oldItem ? oldItem->data(Qt::UserRole).toString() : QString();
    if (!newlySavedPath.isEmpty())
        _lastSavedReplayPath = QFileInfo(newlySavedPath).absoluteFilePath();
    const auto samePath = [](const QString& first, const QString& second) {
        return first.compare(second, Qt::CaseInsensitive) == 0;
    };
    auto files = QDir(_directory).entryInfoList({QStringLiteral("*.bin")}, QDir::Files, QDir::Time);
    // Save Replay As can publish outside the library folder. Keep that BIN
    // available during this session without changing the recording directory.
    const QFileInfo lastSaved(_lastSavedReplayPath);
    if (lastSaved.isFile() && std::none_of(files.cbegin(), files.cend(), [&](const QFileInfo& file) {
            return samePath(file.absoluteFilePath(), _lastSavedReplayPath);
        }))
        files.prepend(lastSaved);
    const int count = static_cast<int>(files.size());
    _library->setRowCount(count);
    int selected = -1;
    int newlySaved = -1;
    for (int row = 0; row < count; ++row)
    {
        const auto& file = files[row];
        const auto entry = ReplayLibrary::inspect(file.absoluteFilePath());
        const auto duration = entry.native ? tr("%1 s").arg(entry.native->duration, 0, 'f', 1) : tr("Unreadable");
        const auto date = entry.date.isValid() ? entry.date.toLocalTime().toString(QStringLiteral("yyyy-MM-dd HH:mm:ss")) : tr("Unknown");
        const QString columns[] = {file.fileName(), entry.aircraft.isEmpty() ? tr("Unknown") : entry.aircraft,
            entry.airport.isEmpty() ? tr("Unknown") : entry.airport, date, duration,
            QLocale().formattedDataSize(entry.bytes), entry.csv ? tr("Yes") : tr("—"),
            entry.dynamicTest ? tr("Dynamic test") : tr("Flight")};
        for (int col = 0; col < _library->columnCount(); ++col)
        {
            auto* item = new QTableWidgetItem(columns[col]);
            item->setToolTip(col == 0 ? QDir::toNativeSeparators(entry.path) : columns[col]);
            if (col == 0)
                item->setData(Qt::UserRole, entry.path);
            _library->setItem(row, col, item);
        }
        if (samePath(entry.path, oldPath))
            selected = row;
        if (!newlySavedPath.isEmpty() && samePath(entry.path, _lastSavedReplayPath))
            newlySaved = row;
    }
    if (count > 0)
    {
        const int row = newlySaved >= 0 ? newlySaved : std::max(0, selected);
        _library->setCurrentCell(row, 0);
        if (newlySaved >= 0)
            _library->scrollToItem(_library->item(row, 0));
    }
}

QString AerodynamicDiagnosticsWindow::defaultFileName(const QString& prefix, const QDateTime& localTime) const
{
    return prefix + QLatin1Char('_') + localTime.toString(QStringLiteral("yyyyMMdd_HHmmss")) + QStringLiteral(".csv");
}

void AerodynamicDiagnosticsWindow::toggleRecording(bool native)
{
    if (isRecording())
        stopRecording();
    else
        startRecording(native);
    _simulator.requestActivate();
}

void AerodynamicDiagnosticsWindow::chooseDirectory()
{
    auto* dialog = new QFileDialog(this, tr("Choose diagnostics folder"), _directory);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowModality(Qt::NonModal);
    dialog->setFileMode(QFileDialog::Directory);
    dialog->setOption(QFileDialog::ShowDirsOnly);
    connect(dialog, &QFileDialog::fileSelected, this, [this](const QString& path) {
        if (isRecording())
            return;
        const auto selected = QDir(path).absolutePath();
        const auto error = ReplayLibrary::checkDirectory(selected);
        if (!error.isEmpty())
        {
            showNotice(error, QDir::toNativeSeparators(selected), true);
            return;
        }
        _directory = selected;
        refreshRecordings();
        refreshLibrary();
        showNotice(tr("Recordings folder updated."), _directory);
    });
    connect(dialog, &QDialog::finished, this, [this] { _simulator.requestActivate(); });
    dialog->show();
}

void AerodynamicDiagnosticsWindow::saveCsvAs()
{
    if (isRecording())
        return;
    auto* dialog = new QFileDialog(this, tr("Save aerodynamic CSV as"), _directory, tr("CSV files (*.csv)"));
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowModality(Qt::NonModal);
    dialog->setAcceptMode(QFileDialog::AcceptSave);
    dialog->setOption(QFileDialog::DontConfirmOverwrite);
    dialog->setDefaultSuffix(QStringLiteral("csv"));
    dialog->selectFile(defaultFileName(QStringLiteral("A320_") + _airportCode(), QDateTime::currentDateTime()));
    connect(dialog, &QFileDialog::fileSelected, this, [this](const QString& path) {
        startRecording(false, path);
    });
    connect(dialog, &QDialog::finished, this, [this] { _simulator.requestActivate(); });
    dialog->show();
}

void AerodynamicDiagnosticsWindow::openReplay()
{
    if (isRecording())
    {
        showNotice(tr("Stop recording before opening a replay."));
        return;
    }
    const auto path = QFileDialog::getOpenFileName(this, tr("Open Native Flight Replay"), _directory,
                                                   tr("Flight replay (*.bin)"));
    if (!path.isEmpty())
        openReplayPath(path, false);
}

void AerodynamicDiagnosticsWindow::openSelectedReplay(bool exportVideo)
{
    const int row = _library->currentRow();
    if (row < 0)
    {
        showNotice(tr("Select a recording from the library."));
        return;
    }
    openReplayPath(_library->item(row, 0)->data(Qt::UserRole).toString(), exportVideo);
}

void AerodynamicDiagnosticsWindow::playLastReplay()
{
    if (isRecording())
    {
        showNotice(tr("Stop recording before opening a replay."));
        return;
    }

    auto path = _lastSavedReplayPath;
    if (!QFileInfo(path).isFile())
    {
        const auto files = QDir(_directory).entryInfoList({QStringLiteral("*.bin")}, QDir::Files, QDir::Time);
        if (files.isEmpty())
        {
            showNotice(tr("No saved BIN recordings found."), QDir::toNativeSeparators(_directory));
            return;
        }
        path = files.front().absoluteFilePath();
    }
    if (openReplayPath(path, false) && !_simulator.isRunning())
        _simulator.setRunning(true);
}

bool AerodynamicDiagnosticsWindow::openReplayPath(const QString& path, bool exportVideo)
{
    if (isRecording())
    {
        showNotice(tr("Stop recording before opening a replay."));
        return false;
    }
    const auto entry = ReplayLibrary::inspect(path);
    if (!entry.native)
    {
        showNotice(tr("Could not read the recording header."), QDir::toNativeSeparators(path));
        return false;
    }
    const auto error = _loadReplay(entry);
    if (!error.isEmpty())
    {
        showNotice(error, QDir::toNativeSeparators(path));
        return false;
    }
    showNotice(tr("Opened %1").arg(QFileInfo(path).fileName()), QDir::toNativeSeparators(path));
    if (exportVideo)
        _exportVideo();
    else
        _simulator.requestActivate();
    return true;
}

void AerodynamicDiagnosticsWindow::saveReplayAs()
{
    auto* body = _focusedBody();
    if (isRecording() || !body || !body->getFlightRecorder().hasRecording())
        return;
    const auto stem = ReplayLibrary::unusedStem(_directory,
        ReplayLibrary::aircraftCode(QString::fromStdString(body->getID())) + QLatin1Char('_') + _airportCode() +
        QLatin1Char('_') + QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss")));
    auto path = QFileDialog::getSaveFileName(this, tr("Save Replay As"), stem + QStringLiteral(".bin"),
        tr("Flight replay (*.bin)"), nullptr, QFileDialog::DontConfirmOverwrite);
    if (path.isEmpty() || isRecording() || body != _focusedBody())
        return;
    if (!path.endsWith(QStringLiteral(".bin"), Qt::CaseInsensitive))
        path += QStringLiteral(".bin");
    QString error;
    if (ReplayLibrary::save(*body, path, _airportCode(), {}, &error))
    {
        showNotice(tr("Saved %1 · %2 s").arg(QFileInfo(path).fileName())
                   .arg(body->getFlightRecorder().totalTime(), 0, 'f', 2), QDir::toNativeSeparators(path));
        refreshLibrary(path);
    }
    else
        showNotice(tr("Could not save the replay. It is still in memory."),
                   error + QLatin1Char('\n') + QDir::toNativeSeparators(path), true);
    refreshRecordings();
}

void AerodynamicDiagnosticsWindow::startRecording(bool native, const QString& manualPath)
{
    if (isRecording() || _simulator.benchmarkRunning())
        return;
    auto* body = _focusedBody();
    auto* a320 = dynamic_cast<BAAirbus320JSONRigidBody*>(body);
    if (!body || body->getState() != JSONRigidBody::STATE::NORMAL || !body->getShowState() || (!native && !a320))
    {
        showNotice(native ? tr("Select a live vehicle to record.") : tr("Select a live A320 to record a diagnostic CSV."),
                   {}, true);
        return;
    }
    if (native && body->hasUnsavedReplay() &&
        QMessageBox::warning(this, tr("Unsaved replay"),
            tr("This vehicle has a replay in memory. Use Save Replay As to keep it, or discard it and start recording."),
            QMessageBox::Discard | QMessageBox::Cancel, QMessageBox::Cancel) != QMessageBox::Discard)
        return;
    if (isRecording() || body != _focusedBody() || body->getState() != JSONRigidBody::STATE::NORMAL)
        return;

    const QString destination = manualPath.isEmpty() ? _directory : QFileInfo(manualPath).absolutePath();
    if (const auto error = ReplayLibrary::checkDirectory(destination); !error.isEmpty())
    {
        showNotice(error, QDir::toNativeSeparators(destination), true);
        return;
    }
    _recordingDate = QDateTime::currentDateTime();
    _recordingAirport = _airportCode();
    _csvError.clear();
    _incompleteCsvPath.clear();
    const auto prefix = ReplayLibrary::aircraftCode(QString::fromStdString(body->getID())) + QLatin1Char('_') +
        _recordingAirport + QLatin1Char('_') + _recordingDate.toString(QStringLiteral("yyyyMMdd_HHmmss"));
    const auto stem = manualPath.isEmpty() ? ReplayLibrary::unusedStem(destination, prefix) : QString();
    if (manualPath.isEmpty() && stem.isEmpty())
    {
        showNotice(tr("Could not find an unused recording filename."), QDir::toNativeSeparators(destination), true);
        return;
    }
    _replayPath = native ? stem + QStringLiteral(".bin") : QString();
    const auto csvPath = manualPath.isEmpty() ? stem + QStringLiteral(".csv") : manualPath;
    if (a320 && (csvPath.isEmpty() || !startCsv(csvPath)))
    {
        _csvError = tr("Could not start the diagnostic CSV.");
        if (!native)
        {
            showNotice(_csvError, csvPath, true);
            return;
        }
    }
    if (native)
        body->startRecording();
    _simulator.cancelPendingApproachResets();
    _recordingBody = body;
    _nativeRecording = native;
    _simulationStart = a320 ? a320->diagnosticSimulationSeconds() : 0.0;
    if (_csv.isOpen() && a320)
    {
        a320->consumeAerodynamicSnapshot();
        a320->requestAerodynamicSnapshot();
    }
    _recordingTime.start();
    _lastToolbarSecond = -1;
    _csvButton->setText(native ? tr("Start CSV Only") : tr("Stop CSV"));
    const auto message = _csvError.isEmpty() ? tr("Recording %1").arg(prefix)
                                           : tr("Recording native BIN. %1").arg(_csvError);
    _csvStatus->setText(message);
    _csvStatus->setToolTip(message);
    refreshRecordings();
    _simulator.resetTimer();
    _simulator.requestActivate();
    _simulator.requestUpdate();
    updatePolling();
}

bool AerodynamicDiagnosticsWindow::startCsv(const QString& path)
{
    _csv.setFileName(path);
    if (!_csv.open(QIODevice::WriteOnly | QIODevice::NewOnly | QIODevice::Text))
        return false;
    _csvStream.setDevice(&_csv);
    _csvStream.resetStatus();
    _csvStream.setRealNumberPrecision(17);
    _csvStream << "utc,simulation_s,ias_mps,tas_mps,ground_speed_mps,mach,altitude_m,density_kg_m3,q_pa,aoa_deg,"
           "sideslip_deg,mass_kg,cg_x_m,cg_y_m,cg_z_m,rate_x_rad_s,rate_y_rad_s,rate_z_rad_s,flap_lever,flap_configuration,"
           "flap_deg,slat_deg,elevator_left_deg,elevator_right_deg,trim_left_deg,trim_right_deg,"
           "throttle_left_fraction,throttle_right_fraction,gear_extension_fraction,gear_commanded_down,group,"
           "fx_n,fy_n,fz_n,mx_nm,my_nm,mz_nm,cm_x_nm,cm_y_nm,cm_z_nm,lift_n,drag_n,point_x_m,point_y_m,point_z_m,"
           "tail_aoa_deg,wake_x_mps,wake_y_mps,wake_z_mps,net_fx_n,net_fy_n,net_fz_n,net_mx_nm,net_my_nm,net_mz_nm,"
           "residual_fx_n,residual_fy_n,residual_fz_n,residual_mx_nm,residual_my_nm,residual_mz_nm,"
           "integration_fx_n,integration_fy_n,integration_fz_n,integration_mx_nm,integration_my_nm,integration_mz_nm,"
           "left_commanded_n1_pct,left_n1_pct,left_n2_pct,left_thrust_n,left_engine_mx_nm,"
           "right_commanded_n1_pct,right_n1_pct,right_n2_pct,right_thrust_n,right_engine_mx_nm,recording_s\n";

    if (flushCsv())
        return true;
    _csvStream.setDevice(nullptr);
    _csv.close();
    _csv.remove();
    return false;
}

bool AerodynamicDiagnosticsWindow::flushCsv()
{
    _csvStream.flush();
    _bufferTime.start();
    return _csvStream.status() == QTextStream::Ok && _csv.flush();
}

void AerodynamicDiagnosticsWindow::stopRecording()
{
    if (!isRecording())
        return;
    QString error;
    if (_csv.isOpen())
        if (auto* a320 = dynamic_cast<BAAirbus320JSONRigidBody*>(_recordingBody))
            if (const auto sample = a320->consumeAerodynamicSnapshot(); sample && !writeCsv(*sample))
                error = tr("Could not write the final CSV sample.");
    finishRecording(error);
}

void AerodynamicDiagnosticsWindow::handleCsvWriteFailure(const QString& error)
{
    if (!_nativeRecording)
    {
        finishRecording(error);
        return;
    }
    _csvError = tr("%1 The CSV may be incomplete.").arg(error);
    _incompleteCsvPath = QDir::toNativeSeparators(_csv.fileName());
    _csvStream.setDevice(nullptr);
    _csv.close();
    showNotice(tr("%1 Native recording continues.").arg(_csvError), _incompleteCsvPath);
}

void AerodynamicDiagnosticsWindow::finishRecording(const QString& error)
{
    QStringList messages, locations;
    QString savedBin;
    bool failed = !error.isEmpty() || !_csvError.isEmpty();
    if (!_csvError.isEmpty())
        messages << _csvError;
    if (!_incompleteCsvPath.isEmpty())
        locations << _incompleteCsvPath;
    if (_csv.isOpen())
    {
        const auto path = _csv.fileName();
        const bool csvSaved = flushCsv() && error.isEmpty();
        _csvStream.setDevice(nullptr);
        _csv.close();
        if (csvSaved)
            messages << tr("Saved %1.").arg(QFileInfo(path).fileName());
        else
        {
            failed = true;
            messages << (error.isEmpty() ? tr("CSV write failed. The file may be incomplete.") : error);
        }
        locations << QDir::toNativeSeparators(path);
    }

    if (_nativeRecording)
    {
        auto& body = *_recordingBody;
        if (body.getState() == JSONRigidBody::STATE::RECORDING)
            body.setState(JSONRigidBody::STATE::NORMAL);
        QString saveError;
        if (!body.getFlightRecorder().hasRecording())
        {
            failed = true;
            messages.prepend(tr("No valid flight samples were captured. No BIN was saved."));
        }
        else if (ReplayLibrary::save(body, _replayPath, _recordingAirport, _recordingDate, &saveError))
        {
            savedBin = _replayPath;
            messages.prepend(tr("Saved %1 · %2 s.").arg(QFileInfo(_replayPath).fileName())
                             .arg(body.getFlightRecorder().totalTime(), 0, 'f', 2));
            locations.prepend(QDir::toNativeSeparators(_replayPath));
        }
        else
        {
            failed = true;
            messages.prepend(tr("BIN save failed. The replay is still in memory. Use Save Replay As."));
            locations.prepend(saveError);
            if (!_replayPath.isEmpty())
                locations.prepend(QDir::toNativeSeparators(_replayPath));
        }
    }
    _recordingBody = nullptr;
    _nativeRecording = false;
    _replayPath.clear();
    _csvError.clear();
    _incompleteCsvPath.clear();
    _csvButton->setText(tr("Start CSV Only"));
    showNotice(messages.join(QLatin1Char(' ')), locations.join(QLatin1Char('\n')), failed);
    refreshRecordings();
    refreshLibrary(savedBin);
    _simulator.resetTimer();
    updatePolling();
}

void AerodynamicDiagnosticsWindow::showNotice(const QString& message, const QString& detail, bool failed)
{
    _csvStatus->setText(detail.isEmpty() ? message : message + QLatin1Char('\n') + detail);
    _csvStatus->setToolTip(detail.isEmpty() ? message : message + QLatin1Char('\n') + detail);
    _lastNotice = message;
    _noticeFailed = failed;
    _noticeTime.start();
    _simulator.requestUpdate();
    QTimer::singleShot(6000, this, [this] { _simulator.requestUpdate(); });
}

QString AerodynamicDiagnosticsWindow::toolbarStatus() const
{
    if (!isRecording())
        return _noticeFailed || (_noticeTime.isValid() && _noticeTime.elapsed() < 6000) ? _lastNotice : QString();
    const auto seconds = isNativeRecording() ? static_cast<qint64>(_recordingBody->getFlightRecorder().totalTime())
                                             : _recordingTime.elapsed() / 1000;
    const auto elapsed = QStringLiteral("%1:%2").arg(seconds / 60, 2, 10, QLatin1Char('0'))
                                                  .arg(seconds % 60, 2, 10, QLatin1Char('0'));
    return isNativeRecording() ? (_csv.isOpen() ? tr("REC BIN + CSV  %1") : tr("REC BIN  %1")).arg(elapsed)
                               : tr("CSV REC  %1").arg(elapsed);
}

bool AerodynamicDiagnosticsWindow::writeCsv(const AerodynamicSnapshot& s)
{
    if (isNativeRecording() && !s.nativeRecordingSeconds)
        return true;
    const auto relativeSeconds = isNativeRecording() ? *s.nativeRecordingSeconds : s.simulationSeconds - _simulationStart;
    auto& csv = _csvStream;
    const auto vector = [&csv](const Vector3D& v) { csv << v.x << ',' << v.y << ',' << v.z; };
    const auto timestamp = QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs);
    for (std::size_t i = 0; i < s.components.size(); ++i)
    {
        const auto& c = s.components[i];
        csv << timestamp << ',' << s.simulationSeconds << ',' << s.ias << ',' << s.tas << ',' << s.groundSpeed << ','
            << s.mach << ',' << s.altitude << ',' << s.density << ',' << s.dynamicPressure << ',' << s.aoa << ','
            << s.sideslip << ',' << s.mass << ',';
        vector(s.cg);
        csv << ',';
        vector(s.rates);
        csv << ',' << s.flapLever << ',' << configurations.value(s.flapConfiguration) << ',';
        if (s.flap)
            csv << *s.flap;
        csv << ',';
        if (s.slat)
            csv << *s.slat;
        csv << ',' << s.elevatorLeft << ',' << s.elevatorRight << ',' << s.trimLeft << ',' << s.trimRight << ','
            << s.engines[0].throttlePercent * 0.01 << ',' << s.engines[1].throttlePercent * 0.01 << ','
            << s.gearExtension << ',' << s.gearCommandedDown << ','
            << forceGroupNames[i] << ',';
        vector(c.wrench.force);
        csv << ',';
        vector(c.wrench.moment);
        csv << ',';
        if (c.area > 0)
        {
            vector(c.intrinsicMoment);
            csv << ',' << c.lift << ',' << c.drag;
        }
        else
        {
            csv << ",,,,";
            if (i == static_cast<std::size_t>(ForceGroup::GearDrag))
                csv << c.drag;
        }
        csv << ',';
        if (c.positionWeight > 0)
            vector(representativePoint(c));
        else
            csv << ",,";
        csv << ',';
        if (c.area > 0 && (i == static_cast<std::size_t>(ForceGroup::LeftTail) ||
                           i == static_cast<std::size_t>(ForceGroup::RightTail)))
        {
            csv << c.aoaSum / c.area << ',';
            vector(c.wakeSum * (1.0 / c.area));
        }
        else
            csv << ",,,";
        csv << ',';
        vector(s.total.force);
        csv << ',';
        vector(s.total.moment);
        csv << ',';
        vector(s.residual.force);
        csv << ',';
        vector(s.residual.moment);
        csv << ',';
        vector(s.integrationAdjustment.force);
        csv << ',';
        vector(s.integrationAdjustment.moment);
        for (int engineIndex = 0; engineIndex < 2; ++engineIndex)
        {
            const auto& engine = s.engines[engineIndex];
            const auto group = engineIndex == 0 ? ForceGroup::LeftEngine : ForceGroup::RightEngine;
            csv << ',' << engine.commandedN1 << ',' << engine.n1 << ',' << engine.n2 << ',' << engine.thrustNewtons
                << ',' << component(s, group).wrench.moment.x;
        }
        csv << ',' << relativeSeconds << '\n';
    }
    return csv.status() == QTextStream::Ok;
}

void AerodynamicDiagnosticsWindow::buildGroundPhysics()
{
    auto* rotationPage=page(_tabs,tr("Rigid Body / Rotation"));
    auto* livePhysics=new QLabel;
    livePhysics->setWordWrap(true);
    rotationPage->addWidget(livePhysics);
    auto* refreshPhysics=new QTimer(livePhysics);
    connect(refreshPhysics,&QTimer::timeout,livePhysics,[this,livePhysics]{
        if(!livePhysics->isVisible())return;
        auto* body=_focusedBody?_focusedBody():nullptr;
        auto label=QString("Process %1  M%2 / R%3  double  T%4 %5 Hz %6 | ticks %7 leaves %8 debt %9 alpha %10")
            .arg(PhysicsMath::selected<0?"study":QString("K%1").arg(PhysicsMath::selected))
            .arg(int(PhysicsMath::backend)).arg(RotationStudy::method)
            .arg(SimulationTiming::config.mode).arg(SimulationTiming::config.hz)
            .arg(SimulationTiming::config.interpolate?"blend":"raw")
            .arg(SimulationTiming::live.ticks).arg(SimulationTiming::live.leaves)
            .arg(SimulationTiming::live.debt).arg(SimulationTiming::live.alpha,0,'f',2);
        if(SimulationTiming::config.mode){
            const auto& t=SimulationTiming::live;
            label+=QString("\nFrame %1 ms | %2 ticks in %3 ms | elapsed %4 s | mean %5 Hz | all bodies")
                .arg(t.frameMs,0,'f',2).arg(t.work).arg(t.physicsMs,0,'f',2)
                .arg(t.wall*1e-9,0,'f',2).arg(t.wall?t.ticks*1e9/t.wall:0.,0,'f',2);
        }
        if(!body || body->getState()==JSONRigidBody::STATE::PLAYBACK){
            livePhysics->setText(label+" | live measurements unavailable");
            return;
        }
        livePhysics->setText(label+QString("\nInertia %1  cond %2  |q|-1 %3  |H| %4 N m s  torque clips %5")
            .arg(body->inertiaStatus()).arg(body->inertiaCondition(),0,'g',5)
            .arg(body->getOrientation().Magnitude()-1,0,'g',3)
            .arg(RotationStudy::momentum(*body).Magnitude(),0,'g',6).arg(body->angularClips()));
    });
    refreshPhysics->start(250);
    RotationStudy::panel(rotationPage);
    auto* root=page(_tabs,tr("Ground Physics"));
#include "BrakePanel.inl"
    auto* compliance=new QComboBox;
    compliance->addItems({tr("K3 isolated impact · select model (live physics unchanged)"),
        tr("B2 rigid stop"),tr("B3 compliant 4x"),tr("B4 compliant 16x")});
    root->addWidget(compliance);
    auto* response=note(QString(),root);
    connect(compliance,&QComboBox::currentIndexChanged,response,[response](int index){
        if(!index){response->clear();return;}
        JointLab::Batch batch;
        auto& p=batch.add();
        p.n={0,1,0};p.v={0,-3,0};p.depth=p.stroke=.1;p.k=40000;p.c=2000;
        p.finiteTravel(index+1);
        p.backing=index==1?0.:index==2?4*p.k:16*p.k;
        const double h=1./180;
        batch.solve(400,Matrix3x3D(.01,0,0,0,.01,0,0,0,.01),h,{});
        const double end=p.depth-h*(p.v+batch.dv).y;
        response->setText(tr("400 kg · 3 m/s · 180 Hz · 100 mm stroke | J %1 N s · extra %2 mm · stored %3 J | %4 passes · residual %5 m/s")
            .arg(p.j,0,'f',2).arg(1000*p.extension(end),0,'f',2).arg(p.stored(end),0,'f',2)
            .arg(batch.iterations).arg(batch.error,0,'g',3));
    });
    auto* compare=new QPushButton(tr("Suspension timing · isolated spring comparison"));
    compare->setObjectName("springComparison");
    root->addWidget(compare);
    connect(compare,&QPushButton::clicked,this,[this]{
        QString text=tr("400 kg · 40 kN/m · 2 kN s/m · 30 mm release\n60 FPS · final frame 16.667 ms · 0.25 simulated seconds\n");
        for(int mode:{0,1,2}){
            SuspensionStudy::Clock clock(150);
            SuspensionStudy::Oscillator a;
            int steps=0,frameSteps=0;
            double heat=0,h=0;
            for(int frame=0;frame<15;++frame){
                frameSteps=0;
                auto step=[&](std::int64_t,double dt){
                    int n=mode==2?2:1;
                    h=dt/n;
                    for(int i=0;i<n;++i){
                        const double v=a.v;
                        a.midpoint(40000,2000,400,h,0);
                        heat+=500*h*(a.v+v)*(a.v+v);
                        ++steps;++frameSteps;
                    }
                };
                if(mode)clock.advance(12000,false,step);
                else for(int i=0;i<3;++i)step(i,1./180);
            }
            text+=tr("\nT%1 · %2 Hz · %3 ms · %4 steps this frame · %5 evaluations · remainder %6 ms\nx %7 mm · v %8 m/s · elastic %9 N · damping %10 N\nStored %11 J · loss %12 J · residual %13 J\n")
                .arg(mode).arg(1/h).arg(h*1000,0,'f',3).arg(frameSteps).arg(steps).arg(clock.alpha()*1000/150,0,'f',3)
                .arg(a.x*1000).arg(a.v).arg(-40000*a.x).arg(-2000*a.v).arg(20000*a.x*a.x).arg(heat).arg(20000*a.x*a.x+200*a.v*a.v+heat-18);
        }
        auto* box=new QMessageBox(QMessageBox::Information,tr("Suspension laboratory"),text,QMessageBox::Close,this);
        box->setAttribute(Qt::WA_DeleteOnClose);box->show();
    });
    {
        auto* controls=new QGridLayout;
        root->addLayout(controls);
        auto* vehicle=new QComboBox;
        vehicle->addItems({"Audi","SR22","A320","A380","Harrier"});
        auto* lane=new QComboBox;
        lane->addItems({tr("Centre"),tr("Inner"),tr("Outer")});
        auto* direction=new QComboBox;
        direction->addItems({tr("Clockwise"),tr("Counter-clockwise")});
        auto* speed=new QDoubleSpinBox;
        speed->setRange(0,80);
        speed->setSuffix(" m/s");
        controls->addWidget(new QLabel(tr("Circular runway · isolated Heathrow session")),0,0,1,4);
        controls->addWidget(vehicle,1,0); controls->addWidget(lane,1,1);
        controls->addWidget(direction,1,2); controls->addWidget(speed,1,3);
        auto* launch=new QPushButton(tr("Place / reset in new window"));
        auto* validate=new QPushButton(tr("Run vehicle + export CSV"));
        auto* analytical=new QPushButton(tr("Test surface + tyres"));
        controls->addWidget(launch,2,0,1,2);controls->addWidget(validate,2,2);controls->addWidget(analytical,2,3);
        auto* result=new QLabel(tr("Close the test window to return. Leave the original session paused to preserve its position."));
        result->setWordWrap(true);
        result->setTextInteractionFlags(Qt::TextSelectableByMouse);
        root->addWidget(result);
        auto* batch=new QPushButton(tr("Validate all five + ZIP"));
        controls->addWidget(batch,4,0,1,2);
        auto* surface=new QComboBox;
        surface->addItems({tr("Authored grip"),tr("Half grip · test window")});
        controls->addWidget(surface,4,2,1,2);
        connect(batch,&QPushButton::clicked,this,[=]{
            const auto dir=QDir(_directory).absoluteFilePath("RingBatch_"+QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz"));
            if(!QDir().mkpath(dir)){result->setText(tr("Cannot create folder."));return;}
            auto* job=new QProcess(this);
            auto* group=new QTimer(job);
            group->setSingleShot(true);
            batch->setEnabled(false);
            connect(job,&QProcess::errorOccurred,result,[=](QProcess::ProcessError){
                result->setText(tr("Run failed · %1 · CSV folder %2").arg(job->errorString(),dir));
                batch->setEnabled(true);job->deleteLater();
            });
            connect(job,&QProcess::finished,result,[=](int code,QProcess::ExitStatus exit){
                if(code!=0 || exit!=QProcess::NormalExit){
                    batch->setEnabled(true);result->setText(tr("Incomplete · %1").arg(dir));job->deleteLater();
                } else group->start(0);
            });
            connect(group,&QTimer::timeout,this,[=,i=0]()mutable{
                if(i<vehicle->count()){
                    auto id=vehicle->itemText(i++);
                    result->setText(tr("Running full matrix · %1 · %2").arg(id,dir));
                    job->setStandardErrorFile(dir+"/"+id+".log");
                    job->start(QCoreApplication::applicationFilePath(),QStringList{"--runtime-flow-test",dir+"/"+id,"--circle",id,"--heathrow","--circle-run"});
                } else if(i++==vehicle->count()){
                    job->setWorkingDirectory(dir);
                    job->setStandardErrorFile(QProcess::nullDevice());
                    job->start("tar",QStringList{"-a","-cf",dir+".zip","."});
                } else {
                    batch->setEnabled(true);result->setText(tr("Batch archive · %1.zip").arg(dir));job->deleteLater();
                }
            });
            group->start(0);
        });
        auto start=[=](bool interactive,bool test) {
            auto dir=QDir(_directory).absoluteFilePath("Ring_"+QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz"));
            if(!QDir().mkpath(dir)) {result->setText(tr("Cannot create output folder."));return;}
            QStringList args{"--runtime-flow-test",dir,"--circle",vehicle->currentText(),"--lane",
                QString::number(lane->currentIndex()==0?6:lane->currentIndex()==1?10:2),"--speed",QString::number(speed->value())};
            if(direction->currentIndex())args<<"--reverse";
            if(interactive)args<<"--manual";
            if(interactive && surface->currentIndex())args<<"--wet";
            if(test)args=QStringList{"--circular-test"};
            auto* job=new QProcess(this);
            if(test)job->setStandardOutputFile(dir+"/Surface.csv");
            job->setStandardErrorFile(dir+"/Run.log");
            result->setText(tr("Running in %1").arg(dir));
            connect(job,&QProcess::finished,result,[=](int code,QProcess::ExitStatus exit){
                result->setText((exit==QProcess::NormalExit && !code?tr("Finished · "):tr("Failed · "))+dir);
                job->deleteLater();
            });
            connect(job,&QProcess::errorOccurred,result,[=](QProcess::ProcessError){
                result->setText(job->errorString());
            });
            job->start(QCoreApplication::applicationFilePath(),args);
        };
        connect(launch,&QPushButton::clicked,this,[start]{start(true,false);});
        connect(validate,&QPushButton::clicked,this,[start]{start(false,false);});
        connect(analytical,&QPushButton::clicked,this,[start]{start(false,true);});
        auto* view=new QCheckBox(tr("Live wheel vectors · body front view"));
        view->setObjectName("circleView");
        auto* scale=new QDoubleSpinBox;
        scale->setRange(.1,5);scale->setValue(1);scale->setSuffix(" ×");scale->setObjectName("circleScale");
        controls->setVerticalSpacing(9);
        controls->setHorizontalSpacing(10);
        for(int i=0;i<6;++i)controls->setRowMinimumHeight(i,34);
        controls->addWidget(view,3,0,1,3);controls->addWidget(scale,3,3);
        auto* selected=new QComboBox;
        selected->setObjectName("gripWheel");
        selected->setToolTip(tr("Delivered force in the projected wheel frame"));
        controls->addWidget(new QLabel(tr("Grip circle")),5,0);
        controls->addWidget(selected,5,1,1,3);
        auto* text=new QLabel;
        text->setObjectName("circleText");text->setWordWrap(true);
        auto* diagram=new QLabel;
        diagram->setObjectName("circleDiagram");
        root->addWidget(text);root->addWidget(diagram);
    }
    _groundStatus=new QLabel;
    _groundStatus->setWordWrap(true);
    root->addWidget(_groundStatus);
    _structuralView=new QCheckBox(tr("Inspect non-wheel contacts · last integration branch"));
    _structuralView->setObjectName("structuralView");
    root->addWidget(_structuralView);
    _structuralMap=new QLabel;
    _structuralStatus=new QLabel;
    _structuralStatus->setObjectName("structuralStatus");
    _structuralStatus->setWordWrap(true);
    _structuralStatus->setTextInteractionFlags(Qt::TextSelectableByMouse);
    root->addWidget(_structuralMap);
    root->addWidget(_structuralStatus);
    auto* controls=new QHBoxLayout;
    _groundAntiSkid=new QCheckBox(tr("Airbus anti-skid"));
    _harrierGroundEffect=new QCheckBox(tr("Provisional Harrier wing ground effect"));
    _harrierGroundEffect->setObjectName("harrierWingGroundEffect");
    _harrierGroundEffectStatus=new QLabel;
    _harrierGroundEffectStatus->setWordWrap(true);
    auto* run=new QPushButton(tr("Run Ground Tests"));
    controls->addWidget(_groundAntiSkid);
    controls->addWidget(_harrierGroundEffect);
    controls->addWidget(run);
    controls->addStretch();
    root->addLayout(controls);
    root->addWidget(_harrierGroundEffectStatus);
    auto* result=new QLabel;
    result->setWordWrap(true);
    root->addWidget(result);
    connect(_groundAntiSkid,&QCheckBox::toggled,this,[this](bool enabled) {
        auto* body=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody());
        if (!body || body->getState()==JSONRigidBody::STATE::PLAYBACK)
            return;
        for (const auto& [name, force]:body->forceGeneratorMap())
            if (auto* wheel=dynamic_cast<WheelSpringForceGenerator*>(force);
                wheel && wheel->spring().usesAircraftWheelContact())
                wheel->spring().setAircraftAntiSkid(enabled);
    });
    connect(_harrierGroundEffect,&QCheckBox::toggled,this,[this](bool enabled) {
        auto* jet=dynamic_cast<HarrierJSONRigidBody*>(_focusedBody());
        if (jet && jet->getState()==JSONRigidBody::STATE::NORMAL)
            jet->enableWingGroundEffect(enabled);
    });
    connect(run,&QPushButton::clicked,this,[this,run,result] {
        if (!QDir().mkpath(_directory))
        {
            result->setText(tr("Could not create the recording folder."));
            return;
        }
        const auto output=QDir(_directory).filePath(QStringLiteral("GroundCalibration_")+
            QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss_zzz")));
        auto* process=new QProcess(this);
        process->setWorkingDirectory(QDir::currentPath());
        process->setProcessChannelMode(QProcess::ForwardedChannels);
        run->setEnabled(false);
        result->setText(tr("Running isolated A320, A380 and SR22 ground tests."));
        connect(process,&QProcess::errorOccurred,result,[process,run,result](QProcess::ProcessError error) {
            if (error==QProcess::FailedToStart)
            {
                result->setText(process->errorString());
                run->setEnabled(true);
                process->deleteLater();
            }
        });
        connect(process,&QProcess::finished,result,[process,run,result,output](int code,QProcess::ExitStatus exit) {
            run->setEnabled(true);
            result->setText(exit==QProcess::NormalExit && code==0
                ? tr("Ground test results saved to %1").arg(output)
                : tr("Ground tests exited with code %1. Partial output folder: %2").arg(code).arg(output));
            process->deleteLater();
        });
        process->start(QCoreApplication::applicationFilePath(),{QStringLiteral("--ground-calibration"),output});
    });
    _groundWheels=table(root,{tr("Assembly"),tr("Contact"),tr("Normal / static (N)"),
         tr("Spring / damping (N)"),tr("Stroke (m)"),tr("Rate (m/s)"),tr("RPM"),tr("Radius (m)"),
         tr("Slip"),tr("Side slip (m/s)"),tr("Long / side (N)"),tr("Brake / pressure (%)"),
         tr("Brake (N m)"),tr("Steer req / act (deg)"),tr("Ground normal"),tr("Grip / rolling Crr")},5);
    _groundWheels->setObjectName("groundPhysicsWheels");
    _groundWheels->setColumnCount(18);
    _groundWheels->setHorizontalHeaderItem(16,new QTableWidgetItem(tr("Bump / available (N / m)")));
    _groundWheels->setHorizontalHeaderItem(17,new QTableWidgetItem(tr("Patch velocity XYZ (m/s)")));
    _groundWheels->setFixedHeight(185);
    _groundWheels->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    root->addStretch();
}

void AerodynamicDiagnosticsWindow::refreshGroundPhysics()
{
    auto* body=_focusedBody();
    const bool replay=body && body->getState()==JSONRigidBody::STATE::PLAYBACK;
    auto* airbus=dynamic_cast<TrackerAirbusRigidBody*>(body);
    auto* harrier=dynamic_cast<HarrierJSONRigidBody*>(body);
    if (auto* view=findChild<QCheckBox*>("circleView")) {
        auto* text=findChild<QLabel*>("circleText");
        auto* diagram=findChild<QLabel*>("circleDiagram");
        const bool show=view->isChecked();
        text->setVisible(show);diagram->setVisible(show);
        if(show && (!body || replay || !body->forceSample().valid)) {
            text->setText(tr("Wheel vectors unavailable · live integration required"));
            diagram->clear();
        } else if(show) {
            using namespace CircularSurface;
            const Reading s(*body);
            auto target=radius(start(6));
            const auto& sample=body->forceSample();
            QStringList rows;
            rows<<tr("Speed %1 m/s · yaw %2 rad/s · last branch torque limiter %3")
                .arg(s.speed,0,'f',2).arg(body->angularVelocity().y,0,'f',3)
                .arg((sample.body.moment-sample.appliedMoment).Magnitude()>1?"ON":"off");
            if(s.r>1570 && s.r<1740)
                rows<<tr("Radius %1 m · centre %2 m · Δ %3 m · inward %4 vs ideal %5 m/s²")
                    .arg(s.r,0,'f',2).arg(target,0,'f',2).arg(s.r-target,0,'f',2)
                    .arg(s.accel,0,'f',2).arg(s.speed*s.speed/s.r,0,'f',2);
            const auto scale=findChild<QDoubleSpinBox*>("circleScale")->value();
            auto* selected=findChild<QComboBox*>("gripWheel");
            QStringList names;
            for(auto& [id,g]:body->forceGeneratorMap())
                if(auto* w=dynamic_cast<SpringForceGenerator*>(g);w && w->spring().hasWheels())names<<QString::fromStdString(id);
            QStringList previous;
            for(int i=0;i<selected->count();++i)previous<<selected->itemText(i);
            if(previous!=names){selected->clear();selected->addItems(names);}
            QPixmap pix(654,154);pix.fill(QColor("#142636"));
            QPainter pen(&pix);
            pen.setPen(Qt::white);
            pen.drawText(6,15,tr("Per wheel XY · normal green · tyre amber · total white · %1 px/weight").arg(120*scale));
            int count=0;
            for(auto& [id,g]:body->forceGeneratorMap()){
                auto* w=dynamic_cast<SpringForceGenerator*>(g);
                if(!w)continue;
                auto& spring=w->spring();
                if(!spring.hasWheels()&&!spring.usesAircraftWheelContact()){
                    if(w->observation().valid && w->observation().force.Magnitude()>.01)
                        rows<<tr("Structural load · %1").arg(QString::fromStdString(id));
                    continue;
                }
                Wheel x(*body,spring);
                auto name=QString::fromStdString(id);
                auto normal=QVRotate(spring.getHeightData().qNormal().toDouble(),Vector3D(0,1,0));
                if(!count && s.r>1570 && s.r<1740){
                    const double bank=std::acos(std::clamp(normal.y,0.,1.));
                    rows<<tr("First surface tilt %1° · ideal bank speed %2 m/s · normal %3 / %4 / %5")
                        .arg(RadiansToDegrees(bank),0,'f',2).arg(std::sqrt(9.80665*s.r*std::tan(bank)),0,'f',1)
                        .arg(normal.x,0,'f',3).arg(normal.y,0,'f',3).arg(normal.z,0,'f',3);
                }
                rows<<tr("%1 · %2 N · %3 mm · slip Δ %4 / side %5 m/s · grip %6 of %7 N · steer %8°")
                    .arg(name).arg(x.load,0,'f',0).arg(x.compression*1000,0,'f',0).arg(x.spin-x.vz,0,'f',2)
                    .arg(x.vx,0,'f',2).arg(x.grip<0?"—":QString::number(x.grip,'f',2))
                    .arg(x.capacity,0,'f',0).arg(spring.getSteeringAngle(),0,'f',1);
                if(name==selected->currentText()){
                    const QPointF centre(577,81);
                    pen.setPen(Qt::gray);
                    pen.drawEllipse(centre,45,45);
                    pen.drawLine(centre-QPointF(45,0),centre+QPointF(45,0));
                    pen.drawLine(centre-QPointF(0,45),centre+QPointF(0,45));
                    pen.drawText(509,15,tr("Forward ↑  right →"));
                    if(x.capacity>0){
                        pen.setPen(QPen(x.grip>1.001?Qt::red:Qt::cyan,6,Qt::SolidLine,Qt::RoundCap));
                        pen.drawPoint(centre+QPointF(x.lateral,-x.longitudinal)*(45./x.capacity));
                    }
                    QStringList flags;
                    const double slipSpeed=std::hypot(x.vz-x.spin,x.vx);
                    const auto up=QVRotate(~body->getGroundOrientation(),Vector3D(0,1,0));
                    const double cosine=std::max(1.e-9,up*x.n);
                    const double requiredForward=x.load*(up*x.forward)/cosine;
                    const double requiredSide=x.load*(up*x.side)/cosine;
                    const double required=std::hypot(requiredForward,requiredSide);
                    if(x.capacity>0){
                        pen.setPen(QPen(Qt::yellow,2));
                        pen.drawEllipse(centre+QPointF(requiredSide,-requiredForward)*(45./x.capacity),4.,4.);
                    }
                    rows<<tr("Slope demand estimate (yellow) %1 N · static margin %2 N · delivered %3 N")
                        .arg(required,0,'f',1).arg(x.capacity-required,0,'f',1).arg(std::hypot(x.longitudinal,x.lateral),0,'f',1);
                    if(x.load<=0)flags<<tr("AIRBORNE / UNLOADED");
                    else if(slipSpeed>.001) flags<<tr("SLIDING");
                    else flags<<(std::abs(x.spin)>.001?tr("ROLLING"):tr("STICKING"));
                    rows<<tr("Estimated state · patch slip %1 m/s · grip margin %2 N · bank %3° · grade %4%")
                        .arg(slipSpeed,0,'f',5).arg(x.capacity-std::hypot(x.longitudinal,x.lateral),0,'f',1)
                        .arg(RadiansToDegrees(std::atan2(up*x.side,cosine)),0,'f',2)
                        .arg(100*(up*x.forward)/cosine,0,'f',2);
                    if(x.grip>=.999)flags<<tr("GRIP LIMITED");
                    if(x.load>0 && std::abs(x.vz)>.001 && std::abs(x.spin)<.001)flags<<tr("LOCKED");
                    if(std::abs(x.spin)>std::abs(x.vz)+1)flags<<tr("spin");
                    const double power=x.longitudinal*(x.vz-x.spin)+x.lateral*x.vx;
                    if(power>1)flags<<tr("positive proxy");
                    rows<<tr("%1 · Vlong %2 · Vside %3 · Rω %4 m/s · κ %5 · slip %6° · grip proxy %7 W · %8")
                        .arg(name).arg(x.vz,0,'f',3).arg(x.vx,0,'f',3).arg(x.spin,0,'f',3)
                        .arg(WheelStudy::slip(x.vz,x.spin),0,'f',3)
                        .arg(RadiansToDegrees(WheelStudy::angle(x.vz,x.vx)),0,'f',2)
                        .arg(power,0,'f',1).arg(flags.join(" / "));
                    const double radius=spring.getWheelRadius();
                    const double inertia=spring.usesAircraftWheelContact()?spring.aircraftWheelParameters().inertia:
                        .5*spring.springMass()*radius*radius;
                    const double omega=radius>0?x.spin/radius:0.;
                    rows<<tr("Production · R %1 m · I %2 kg m² %3 · ω %4 rad/s · %5 rpm · spin %6 J")
                        .arg(radius).arg(inertia).arg(spring.usesAircraftWheelContact()?tr("group"):tr("legacy estimate"))
                        .arg(omega,0,'f',2).arg(omega*30/3.141592653589793,0,'f',1).arg(.5*inertia*omega*omega,0,'f',1);
                    rows<<tr("Tyre torque %1 Nm · contact %2 · requested forces and cumulative work require lab trace")
                        .arg(-radius*x.longitudinal).arg(x.load>0?tr("loaded"):tr("free"));
                    if(spring.usesAircraftWheelContact()){
                        const auto& c=spring.aircraftContact();
                        const double budget=c.brakeRequest*c.brakePressure*spring.aircraftWheelParameters().brakeForcePerDesignLoad*
                            spring.channelMass()*9.80665*radius;
                        rows<<tr("Brake capacity %1 Nm · reaction demand %2 Nm %3")
                            .arg(budget,0,'f',1).arg(std::abs(requiredForward)*radius,0,'f',1)
                            .arg(budget>0 && c.brakeTorque>=.999*budget?tr("BRAKE LIMITED"):QString());
                        rows<<tr("Brake request %1% · delivered %2 Nm · heat proxy %3 W · rolling %4 Nm")
                            .arg(100*c.brakeRequest).arg(c.brakeTorque).arg(c.brakeTorque*std::abs(c.omega))
                            .arg(spring.aircraftWheelParameters().rollingResistance*c.normal*radius);
                    }
                    rows<<tr("Delivered longitudinal %1 N · lateral %2 N · post-spin estimate only")
                        .arg(x.longitudinal,0,'f',1).arg(x.lateral,0,'f',1);
                }
                const QPointF base(48+count++*98,101);
                pen.setPen(Qt::lightGray);pen.drawText(base+QPointF(-38,19),name.left(12));
                auto line=[&](Vector3D f,QColor colour,int width){
                    pen.setPen(QPen(colour,width));
                    pen.drawLine(base,base+QPointF(f.x,-f.y)*(120*scale/(body->getMass()*9.80665)));
                };
                line(x.n*x.load,Qt::green,5);
                line(x.f-x.n*x.load,QColor("#ffae35"),3);
                line(x.f,x.grip>1.001?Qt::red:Qt::white,1);
            }
            pen.end();diagram->setPixmap(pix);text->setText(rows.join('\n'));
        }
    }
    const bool inspect=_structuralView->isChecked();
    _structuralStatus->setVisible(inspect);
    _structuralMap->setVisible(inspect);
    if (inspect && (!body || replay || !body->forceSample().valid))
    {
        _structuralMap->clear();
        _structuralStatus->setText(tr("Live structural contact data unavailable"));
    }
    else if (inspect)
    {
        const auto& sample=body->forceSample();
        auto xyz=[](Vector3D v){return QString("(%1, %2, %3)").arg(v.x,0,'f',3).arg(v.y,0,'f',3).arg(v.z,0,'f',3);};
        QPixmap map(450,160);
        map.fill(QColor("#132536"));
        QPainter painter(&map);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.setPen(Qt::white);
        painter.drawText(8,16,tr("XY · green normal / red force / yellow velocity / cyan tangent"));
        painter.setPen(QColor("#708398"));
        painter.drawLine(10,130,440,130);
        double scale=15.;
        for (const auto& [id,g]:body->forceGeneratorMap())
            if (auto* p=dynamic_cast<SpringForceGenerator*>(g); p && !p->spring().hasWheels() && !p->spring().usesAircraftWheelContact())
            {
                const auto pt=p->getContactPoint();
                scale=std::min({scale,197./std::max(1.,std::abs(pt.x)),80./std::max(1.,pt.y),20./std::max(1.,-pt.y)});
            }
        QStringList lines;
        Vector3D total(0,0,0);
        for (const auto& [id,g]:body->forceGeneratorMap())
        {
            auto* p=dynamic_cast<SpringForceGenerator*>(g);
            if (!p || p->spring().hasWheels() || p->spring().usesAircraftWheelContact()) continue;
            const auto pt=p->getContactPoint();
            const auto& s=p->observation();
            QPointF pos(225+scale*pt.x,130-scale*pt.y);
            const bool loaded=s.valid && s.force.Magnitude()>.01;
            painter.setPen(loaded ? QColor("#ffbc45") : QColor("#c1cad2"));
            painter.drawEllipse(pos,3.,3.);
            if (!s.valid) continue;
            total+=s.force;
            auto arrow=[&](Vector3D v,QColor color,double length){
                painter.setPen(QPen(color,2));
                if (v.Magnitude()>1e-10) painter.drawLine(pos,pos+QPointF(v.x,-v.y)*(length/v.Magnitude()));
            };
            const auto tangent=s.force-s.normal*(s.normal*s.force);
            arrow(s.normal,Qt::green,22);
            arrow(s.force,Qt::red,35);
            arrow(s.velocity,Qt::yellow,25);
            arrow(tangent,Qt::cyan,18);
            const auto offset=p->spring().suspensionAxis()*s.separator;
            painter.setPen(QPen(QColor("#ff921d"),2));
            painter.drawRect(QRectF(pos+QPointF(scale*offset.x,-scale*offset.y)-QPointF(2,2),QSizeF(4,4)));
            if (loaded && (sample.body.moment-sample.appliedMoment).Magnitude()>1) {
                painter.setPen(Qt::magenta);
                painter.drawEllipse(pos,6.,6.);
            }
            if (!loaded && s.gap>.12) continue;
            auto a=StructuralContact::evaluate(sample.mass,body->inertiaMatrix(),s.arm,s.normal,s.velocity,s.rest,s.load.step);
            lines<<tr("%1 · structural spring · %2 · anchor body %3 / world %4 m\n"
                      "Normal body %5 · sampled depression %6 m · vn %7 m/s (rotation %8)\n"
                      "Channel %9 / isolated effective %10 kg · restitution %11 · spring / damping / strut / stop %12 / %13 / %14 / %15 N\n"
                      "Impulse body %16 Ns · moment %17 Nm")
                .arg(QString::fromStdString(id),loaded?tr("loaded"):tr("near"),xyz(pt),xyz(s.pointWorld),xyz(s.normal))
                .arg(std::max(0.,-s.gap)).arg(s.load.rate).arg(s.rotational*s.normal).arg(p->spring().channelMass())
                .arg(a.valid ? QString::number(a.mass) : tr("N/A")).arg(s.rest)
                .arg(s.load.spring).arg(s.load.damper).arg(s.load.strutStop).arg(s.load.bodyStop)
                .arg(xyz(s.force*s.load.step),xyz(s.arm^s.force));
            const auto post=QVRotate(~sample.branchQ,body->velocity())+(body->angularVelocity()^s.arm);
            const auto j=s.force*s.load.step;
            const double estimate=s.velocity*j+.5*((j*j)/sample.mass+
                (s.arm^j)*(body->inertiaMatrix().Inverse()*(s.arm^j)));
            lines<<tr("Force %1 N · Jn %2 / |Jt| %3 Ns · separator %4 / gap %5 m · post vn %6 m/s (frozen, static) · isolated ΔK estimate %7 J")
                .arg(xyz(s.force)).arg(j*s.normal).arg(tangent.Magnitude()*s.load.step)
                .arg(s.separator).arg(s.gap).arg(post*s.normal).arg(estimate);
        }
        painter.end();
        _structuralMap->setPixmap(map);
        if (lines.isEmpty()) lines<<tr("No loaded or near structural springs");
        lines<<tr("Mass %1 kg · last of %2 leaves only · %3 near sites · orange query / magenta net limit · unit arrows · production, no iterations")
            .arg(sample.mass).arg(sample.branches).arg(lines.size()/2);
        lines<<tr("Structural sum %1 N (wheels excluded) · net moment %2 → applied %3 Nm · limiter %4")
            .arg(xyz(total),xyz(sample.body.moment),xyz(sample.appliedMoment),
                 (sample.body.moment-sample.appliedMoment).Magnitude()>1 ? tr("ON") : tr("off"));
        lines<<tr("Branch %1 / interval %2 g · previous legacy feedback %3 g")
            .arg(sample.specificBranch.y/ForceMeasurement::g0).arg(sample.specificEnd.y/ForceMeasurement::g0)
            .arg(airbus && airbus->flightControlMeasurements().loadMeasured ?
                 QString::number(airbus->flightControlMeasurements().nz) : tr("N/A"));
        _structuralStatus->setText(lines.join("\n"));
    }
    std::vector<WheelSpringForceGenerator*> wheels;
    std::vector<QString> labels;
    if (body)
        for (const auto& [name,force]:body->forceGeneratorMap())
            if (auto* wheel=dynamic_cast<WheelSpringForceGenerator*>(force);
                wheel && wheel->spring().usesAircraftWheelContact())
            {
                wheels.push_back(wheel);
                labels.push_back(harrier ? name=="front_wheel"?tr("Nose"):name=="middle_wheel"?tr("Main"):
                    name=="left_wheel"?tr("Left outrigger"):tr("Right outrigger") : QString::fromStdString(name));
            }
    _groundAntiSkid->setVisible(airbus!=nullptr);
    _groundAntiSkid->setEnabled(!replay);
    _groundWheels->setVisible(!wheels.empty() && !replay);
    _groundWheels->setColumnHidden(16,!harrier);
    _groundWheels->setColumnHidden(17,!harrier);
    _harrierGroundEffect->setVisible(harrier!=nullptr);
    _harrierGroundEffect->setEnabled(harrier && !replay);
    _harrierGroundEffectStatus->setVisible(harrier!=nullptr);
    if (harrier)
    {
        const QSignalBlocker effectBlocker(_harrierGroundEffect);
        _harrierGroundEffect->setChecked(harrier->wingGroundEffectEnabled());
        const auto& left=harrier->_left_wing.groundEffect();
        const auto& right=harrier->_right_wing.groundEffect();
        const auto clearance=[&](const HarrierGroundEffect::WingLoad& wing) {
            return wing.surface.valid?number(wing.surface.clearance,2):tr("unavailable");
        };
        const auto up=harrier->toLocalFrame(harrier->position().Unit());
        if (replay)
            _harrierGroundEffectStatus->setText(tr("Surface and ground-effect force telemetry are live-only."));
        else
        {
            const auto force=left.force+right.force;
            const auto moment=left.moment+right.moment;
            const auto mode=!harrier->wingGroundEffectEnabled() ? tr("Wing ground effect off") :
                left.removedDrag+right.removedDrag>0 ? tr("Provisional induced-drag correction active") :
                left.surface.valid || right.surface.valid ? tr("No induced-drag correction at this state") :
                tr("Wing surface unavailable");
            _harrierGroundEffectStatus->setText(tr("%1 · wing clearance L/R %2 / %3 m · drag reduction %4 N\n"
                "Wing force Δ XYZ %5 N · vertical %6 N · moment Δ XYZ %7 N·m · powered interaction uncalibrated")
                .arg(mode,clearance(left),clearance(right),number(left.removedDrag+right.removedDrag,1),
                     vectorText(force,1),number(force*up,1),vectorText(moment,1)));
        }
    }
    if (wheels.empty() || replay)
    {
        _groundStatus->setText(replay ? tr("Wheel load, slip and brake telemetry are live-only.")
                                    : tr("Select an A320, A380, SR22 or Harrier for ground telemetry."));
        return;
    }
    const QSignalBlocker antiSkidBlocker(_groundAntiSkid);
    _groundAntiSkid->setChecked(wheels.front()->spring().aircraftAntiSkidEnabled());
    const double weight=body->getMass()*9.80665;
    const auto mode=harrier?AircraftWheel::StaticSupportMode::UnilateralGeometry:
        dynamic_cast<BAAirbus380JSONRigidBody*>(body)?AircraftWheel::StaticSupportMode::AuthoredGeometry:
                                               AircraftWheel::StaticSupportMode::NominalTravel;
    const auto expected=AircraftWheel::staticSupport(wheels,body->cg(),weight,mode);
    const auto pair=[](double a,double b,int decimals=0) {
        return QStringLiteral("%1 / %2").arg(a,0,'f',decimals).arg(b,0,'f',decimals);
    };
    double normal=0;
    bool loaded=false;
    for (int i=0;i<_groundWheels->rowCount();++i)
    {
        _groundWheels->setRowHidden(i,i>=static_cast<int>(wheels.size()));
        if (i>=static_cast<int>(wheels.size()))
            continue;
        auto& spring=wheels[i]->spring();
        const auto& state=spring.aircraftContact();
        const auto axis=QVRotate(spring.getHeightData().qNormal().toDouble(),Vector3D(0,1,0));
        const bool contact=spring.isGroundContact();
        const double springLoad=contact ? AircraftWheel::normalLoad(state.compression*axis.y,spring.aircraftStroke(),
            0,spring.aircraftSpringStiffness(),spring.aircraftDamping(),spring.channelMass()*9.80665) : 0;
        loaded|=contact;
        normal+=state.normal;
        row(_groundWheels,i,{labels[i],contact ? tr("Loaded") : tr("Clear"),
            expected.empty() ? number(state.normal,0) : pair(state.normal,expected[i].normal),
            harrier?pair(state.spring,state.damper):pair(springLoad,state.normal-springLoad),
            number(state.compression,3),number(state.compressionRate,2),
            number(state.omega*60/(2*3.141592653589793),0),number(spring.getWheelRadius(),2),number(state.slip,3),
            number(state.lateralSpeed,2),pair(state.longitudinal,state.lateral),
            pair(state.brakeRequest*100,state.brakePressure*100),number(state.brakeTorque,0),
            pair(spring.aircraftSteeringRequest(),spring.getSteeringAngle(),1),
            vectorText(axis),
            pair(state.surfaceFriction,spring.aircraftWheelParameters().rollingResistance,3),
            QStringLiteral("%1 / %2").arg(number(state.bumpStop,0),number(std::max(0.,spring.aircraftStroke()-state.compression),3)),
            vectorText(spring.getVelocityBody())});
    }
    _groundStatus->setText(tr("Weight %1 N · Normal reaction %2 N · Weight on wheels %3%4")
        .arg(number(weight,0),number(normal,0),loaded ? tr("YES") : tr("NO"),
            airbus ? (airbus->spoilerController().groundEligible ? tr(" · Ground spoilers eligible")
                : tr(" · Ground spoilers inhibited")) :
            harrier ? (harrier->_engineFG.hoverState().status==HarrierHover::Status::Touchdown
                ? tr(" · Touchdown latched") : tr(" · Touchdown latch clear")) : QString{}));
}

namespace
{
constexpr bool AirbusFBW::Settings::*flightControlOptions[]{
    &AirbusFBW::Settings::alpha,&AirbusFBW::Settings::load,&AirbusFBW::Settings::pitch,
    &AirbusFBW::Settings::bank,&AirbusFBW::Settings::yaw,&AirbusFBW::Settings::coordination,
    nullptr,&AirbusFBW::Settings::automaticTrim,&AirbusFBW::Settings::flare,
    &AirbusFBW::Settings::independentAilerons,&AirbusFBW::Settings::recovery,&AirbusFBW::Settings::sustained,
    &AirbusFBW::Settings::handover
};
}

void AerodynamicDiagnosticsWindow::buildFlightControl()
{
    auto* root=page(_tabs,tr("Flight Controls"));
    _fbwStatus=new QLabel;
    root->addWidget(_fbwStatus);
    _fbwLaw=new QComboBox;
    _fbwLaw->addItems({tr("Direct control"),tr("Normal Law (simulator)")});
    root->addWidget(_fbwLaw);
    connect(_fbwLaw,qOverload<int>(&QComboBox::currentIndexChanged),this,[this](int index) {
        if (auto* aircraft=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody());
            aircraft && aircraft->getState()!=JSONRigidBody::STATE::PLAYBACK)
        {
            auto settings=aircraft->flightControlSettings();
            settings.law=index ? AirbusFBW::Law::Normal : AirbusFBW::Law::Direct;
            aircraft->setFlightControlSettings(settings);
            aircraft->saveFlightControlPreferences();
        }
    });
    auto* apRow=new QHBoxLayout;
    _apEngage=new QPushButton(tr("Engage AP · capture attitude"));
    _apDisconnect=new QPushButton(tr("Disconnect AP (Backspace)"));
    _apEngage->setObjectName("airbusApEngage");
    _apDisconnect->setObjectName("airbusApDisconnect");
    apRow->addWidget(_apEngage);
    apRow->addWidget(_apDisconnect);
    root->addLayout(apRow);
    _apModes=new QWidget;
    auto* grid=new QGridLayout(_apModes);
    grid->setContentsMargins(0,0,0,0);
    root->addWidget(_apModes);
    auto target=[&](int row,const char* id,const QString& unit,double lo,double hi,int step) {
        auto* value=new QDoubleSpinBox;
        value->setObjectName(id);
        value->setRange(lo,hi);
        value->setValue(0);
        value->setDecimals(0);
        value->setSingleStep(step);
        value->setSuffix(unit);
        value->setWrapping(hi==359);
        grid->addWidget(value,row,0);
        return value;
    };
    auto* heading=target(0,"apHeading",tr("° TRUE"),0,359,1);
    auto* track=target(1,"apTrack",tr("° TRUE"),0,359,1);
    auto* climb=target(2,"apSpeed",tr(" ft/min"),-6000,6000,100);
    auto* altitude=target(3,"apAltitude",tr(" ft MSL"),-1000,50000,100);
    auto button=[&](int row,int col,const char* id,const QString& label,auto action){
        auto* b=new QPushButton(label);
        b->setObjectName(id);
        grid->addWidget(b,row,col);
        connect(b,&QPushButton::clicked,this,[this,action](){
            auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody());
            if (jet && jet->getState()!=JSONRigidBody::STATE::PLAYBACK && jet->cue().active())
                action(*jet);
        });
    };
    using L=AirbusAP::Lateral;
    using V=AirbusAP::Vertical;
    button(0,1,"apHdgSelect",tr("Select HDG"),[heading](auto& j){j.selectGuidance(L::Heading,heading->value());});
    button(0,2,"apHdgHold",tr("Hold heading"),[](auto& j){j.selectGuidance(L::HeadingHold);});
    button(1,1,"apTrkSelect",tr("Select TRK"),[track](auto& j){j.selectGuidance(L::Track,track->value());});
    button(1,2,"apTrkHold",tr("Hold track"),[](auto& j){j.selectGuidance(L::TrackHold);});
    button(2,1,"apVsSelect",tr("Select V/S only"),[climb](auto& j){j.selectGuidance(V::Speed,climb->value()*.3048/60);});
    button(2,2,"apAltHold",tr("Hold current altitude"),[](auto& j){j.selectGuidance(V::Altitude);});
    button(3,1,"apArm",tr("Select V/S + arm ALT"),[climb,altitude](auto& j){
        j.selectGuidance(V::Speed,climb->value()*.3048/60,altitude->value()*.3048);
    });
    button(3,2,"apCancel",tr("Cancel ALT → hold V/S"),[](auto& j){
        j.selectGuidance(V::Speed,j.cue().path.nav.climb);
    });
    button(0,3,"apBank",tr("Capture bank"),[](auto& j){j.selectGuidance(L::Attitude);});
    button(1,3,"apPitch",tr("Capture pitch"),[](auto& j){j.selectGuidance(V::Attitude);});
    button(2,3,"apAtt",tr("Capture attitude"),[](auto& j){
        j.selectGuidance(L::Attitude);
        j.selectGuidance(V::Attitude);
    });

    _apStatus=new QLabel;
    _apStatus->setWordWrap(true);
    root->addWidget(_apStatus);

    _atControls=new QWidget;
    auto* atGrid=new QGridLayout(_atControls);
    atGrid->setContentsMargins(0,0,0,0);
    atGrid->addWidget(new QLabel(tr("Autothrust · independent of AP")),0,0,1,2);
    auto atButton=[&](int row,int col,const char* id,const QString& label,auto action) {
        auto* b=new QPushButton(label);
        b->setObjectName(id);
        atGrid->addWidget(b,row,col);
        connect(b,&QPushButton::clicked,this,[this,action] {
            auto* j=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody());
            if (j && j->getState()!=JSONRigidBody::STATE::PLAYBACK) action(*j);
        });
    };
    atButton(0,2,"atDisconnect",tr("Disconnect A/THR"),[](auto& j){j.disconnectAutothrust();});
    atButton(0,3,"atReset",tr("Reset"),[](auto& j){j.resetAutothrust();});
    for (int row : {1,2})
    {
        const bool mach=row==2;
        auto* value=new QDoubleSpinBox;
        value->setObjectName(mach?"atMach":"atSpeed");
        value->setDecimals(mach?3:0);
        value->setRange(mach?.1:60,mach?.99:450);
        value->setSingleStep(mach?.001:1);
        value->setValue(mach?.78:210);
        value->setSuffix(mach?tr(" Mach"):tr(" kt CAS"));
        atGrid->addWidget(value,row,0);
        atButton(row,1,mach?"atSelectMach":"atSelectSpeed",tr("Engage selected"),
            [mach,value](auto& j){j.selectAutothrust(mach,value->value());});
        atButton(row,2,mach?"atCaptureMach":"atCaptureSpeed",mach?tr("Capture Mach"):tr("Capture CAS"),
            [mach](auto& j){j.selectAutothrust(mach);});
    }
    const char* targetNames[]={"atSpeed","atMach","apHeading","apTrack","apAltitude","apSpeed"};
    for (int i=0;i<6;++i) {
        auto* box=(i<2?_atControls:_apModes)->findChild<QDoubleSpinBox*>(targetNames[i]);
        connect(box,&QDoubleSpinBox::valueChanged,this,[this,i](double value){
            auto* j=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody());
            if (j && j->getState()!=JSONRigidBody::STATE::PLAYBACK)
                j->fcu.targets.set(AirbusFCU::Field(i),std::round(value*(i==1?1000:1)));
        });
    }
    for (bool energy:{false,true})
    {
        auto* box=new QCheckBox(energy ? tr("Energy-aware V/S") : tr("Cruise turbulence filter"));
        box->setObjectName(energy?"atEnergy":"atSmooth");
        atGrid->addWidget(box,3,energy?2:0,1,2);
        connect(box,&QCheckBox::clicked,this,[this,energy](bool enabled) {
            if (auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody()))
                (energy ? jet->thrustOptions.coordinate : jet->thrustOptions.smooth)=enabled;
        });
    }
    auto* prediction=new QCheckBox(tr("AP pressure reserve + predictive relief (requires Energy-aware V/S)"));
    prediction->setObjectName("atPredict");
    atGrid->addWidget(prediction,4,0,1,4);
    connect(prediction,&QCheckBox::clicked,this,[this](bool enabled) {
        if (auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody()))
            jet->thrustOptions.robust=enabled;
    });
    root->addWidget(_atControls);
    _atStatus=new QLabel;
    _atStatus->setWordWrap(true);
    root->addWidget(_atStatus);
    _feedbackMode=new QComboBox;
    _feedbackMode->setObjectName("airbusFeedback");
    _feedbackMode->addItems({"F0 legacy feedback","Experimental F1 branch","Experimental F3 end",
                             "Experimental F2 start","Experimental F4 leaf mean","Experimental F5 filtered"});
    root->addWidget(_feedbackMode);
    connect(_feedbackMode,qOverload<int>(&QComboBox::activated),this,[this](int i) {
        if (auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody()))
            jet->selectFeedback(static_cast<ForceMeasurement::Feedback>(i));
    });
    _recoveryStudy=new QComboBox;
    _recoveryStudy->setObjectName("recoveryStudy");
    _recoveryStudy->addItems({"Original controller","G2 conditional integral","G3 trim gate",
                              "G4 combined","G5 combined + reserve","G6 reserve only",
                              "G7 trim transfer","G8 transfer + reserve"});
    _recoveryStudy->setToolTip(tr("Experimental 4G-B requires Normal, F4 and 4D handover. Select Original to revert."));
    root->addWidget(_recoveryStudy);
    connect(_recoveryStudy,qOverload<int>(&QComboBox::activated),this,[this](int index) {
        if (auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody())) {
            auto config=jet->flightControlSettings();
            config.study=static_cast<AirbusFBW::RecoveryStudy>(index>=6 ? index+4 : index);
            jet->setFlightControlSettings(config);
        }
    });
    _forceMeasurement=new QLabel;
    _forceMeasurement->setObjectName("forceMeasurement");
    _forceMeasurement->setWordWrap(true);
    _forceMeasurement->setTextInteractionFlags(Qt::TextSelectableByMouse);
    root->addWidget(_forceMeasurement);
    connect(_apEngage,&QPushButton::clicked,this,[this] {
        if (auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody()))
            jet->requestAutopilot();
        refreshFlightControl();
    });
    connect(_apDisconnect,&QPushButton::clicked,this,[this] {
        if (auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody()))
            jet->disconnectAutopilot("F11 disconnect");
        refreshFlightControl();
    });
    auto* options=new QGridLayout;
    const QStringList labels{tr("Alpha"),tr("Load factor"),tr("Pitch attitude"),tr("Bank"),
        tr("Yaw damping"),tr("Turn coordination"),tr("Roll spoiler assistance"),tr("Automatic pitch trim"),
        tr("Landing flare mode"),tr("Independent aileron scheduling"),tr("Stage 4B alpha recovery"),tr("Stage 4C energy unloading"),tr("Stage 4D handover (experimental)")};
    for (int i=0;i<labels.size();++i)
    {
        _fbwOptions[i]=new QCheckBox(labels[i]);
        options->addWidget(_fbwOptions[i],i/3,i%3);
        connect(_fbwOptions[i],&QCheckBox::toggled,this,[this,i](bool enabled) {
            auto* aircraft=dynamic_cast<TrackerAirbusRigidBody*>(_focusedBody());
            if (!aircraft || aircraft->getState()==JSONRigidBody::STATE::PLAYBACK)
                return;
            if (i==6)
            {
                aircraft->spoilerController().rollEnabled=enabled;
                aircraft->saveFlightControlPreferences();
            }
            else
            {
                auto settings=aircraft->flightControlSettings();
                settings.*flightControlOptions[i]=enabled;
                if (enabled && i>=10)
                for (int other=10;other<int(std::size(_fbwOptions));++other)
                {
                    if (i==other) continue;
                    settings.*flightControlOptions[other]=false;
                    const QSignalBlocker block(_fbwOptions[other]);
                    _fbwOptions[other]->setChecked(false);
                }
                aircraft->setFlightControlSettings(settings);
                aircraft->saveFlightControlPreferences();
            }
        });
    }
    root->addLayout(options);
    _aileronAllocationStatus=new QLabel;
    _aileronAllocationStatus->setWordWrap(true);
    root->addWidget(_aileronAllocationStatus);
    _aileronAllocation=new QTableWidget(6,7);
    _aileronAllocation->setHorizontalHeaderLabels({tr("Surface"),tr("Target (°)"),tr("Actual (°)"),
        tr("Rate (°/s)"),tr("Scheduled limit (°)"),tr("Moment weight"),tr("Status")});
    _aileronAllocation->verticalHeader()->hide();
    _aileronAllocation->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    _aileronAllocation->setEditTriggers(QAbstractItemView::NoEditTriggers);
    const QStringList surfaceNames{tr("Left inboard"),tr("Left middle"),tr("Left outboard"),
        tr("Right inboard"),tr("Right middle"),tr("Right outboard")};
    for (int row=0;row<6;++row)
        for (int col=0;col<_aileronAllocation->columnCount();++col)
            _aileronAllocation->setItem(row,col,new QTableWidgetItem(col==0 ? surfaceNames[row] : QString{}));
    _aileronAllocation->setMinimumHeight(_aileronAllocation->horizontalHeader()->sizeHint().height()+
        6*_aileronAllocation->verticalHeader()->defaultSectionSize()+4);
    root->addWidget(_aileronAllocation);
    _fbwOptions[12]->setObjectName("handover4D");
    _fbwOptions[12]->setToolTip(tr("Experimental flight-phase lockout. Clear all recovery options for Stage 4."));
    _fbwOptions[11]->setObjectName("energyRecovery4C");
    _fbwOptions[11]->setToolTip(tr("Experimental manual Normal Law unloading. All recovery switches off selects Stage 4."));
    _fbwOptions[10]->setObjectName("alphaRecovery4B");
    _fbwOptions[7]->setToolTip(tr("Normal Law only. Manual pitch trim takes priority. "
        "Switch automatic trim off and on to re-arm it after manual trim."));
    const QStringList barLabels{tr("Demand g"),tr("Measured g"),tr("Demand deg/s"),tr("Measured deg/s")};
    auto* response=new QGridLayout;
    for (int i=0;i<barLabels.size();++i)
    {
        _fbwBars[i]=new QProgressBar;
        _fbwBars[i]->setRange(i<2 ? -100 : -2500,i<2 ? 300 : 2500);
        _fbwBarLabels[i]=new QLabel(barLabels[i]);
        response->addWidget(_fbwBarLabels[i],i,0);
        response->addWidget(_fbwBars[i],i,1);
    }
    root->addLayout(response);
    _fbwTelemetry=new QLabel;
    _fbwTelemetry->setTextFormat(Qt::PlainText);
    _fbwTelemetry->setTextInteractionFlags(Qt::TextSelectableByMouse);
    _fbwTelemetry->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    root->addWidget(_fbwTelemetry);
    root->addStretch();
}

void AerodynamicDiagnosticsWindow::refreshFlightControl()
{
    auto* body=_focusedBody();
    auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(body);
    _feedbackMode->setEnabled(jet && jet->getState()!=JSONRigidBody::STATE::PLAYBACK);
    _recoveryStudy->setEnabled(jet && _feedbackMode->isEnabled() && jet->flightControlSettings().law==AirbusFBW::Law::Normal &&
        jet->flightControlSettings().handover && jet->feedbackMode()==ForceMeasurement::Feedback::LeafMean);
    const int study=jet ? int(jet->flightControlSettings().study) : 0;
    _recoveryStudy->setCurrentIndex(study>=10 ? study-4 : study);
    _feedbackMode->setCurrentIndex(jet ? int(jet->feedbackMode()) : 0);
    auto* aircraft=dynamic_cast<TrackerAirbusRigidBody*>(body);
    if (!body || body->getState()==JSONRigidBody::STATE::PLAYBACK || !body->forceSample().valid)
        _forceMeasurement->setText(tr("CG force sample unavailable"));
    else
    {
        const auto& s=body->forceSample();
        auto xyz=[](const Vector3D& v) { return QString("(%1, %2, %3)").arg(v.x,0,'g',6).arg(v.y,0,'g',6).arg(v.z,0,'g',6); };
        auto text=tr("CG · valid step %1 at %2 s · last of %3 branches (age %4 ms) · q %5 %6\n")
            .arg(s.step).arg(s.end,0,'f',3).arg(s.branches).arg(1000*s.branchDt,0,'f',3)
            .arg(s.branchQ.n,0,'g',6).arg(xyz(s.branchQ.v));
        text+=tr("Net N world %1 · body %2 · moment Nm body %3\n")
            .arg(xyz(s.branch.force),xyz(s.body.force),xyz(s.body.moment));
        text+=tr("Specific m/s² end body %1 · Nz branch %2 / interval %3 g · Δp residual %4 N s")
            .arg(xyz(s.specificEnd)).arg(s.specificBranch.y/ForceMeasurement::g0,0,'f',4)
            .arg(s.specificEnd.y/ForceMeasurement::g0,0,'f',4).arg(s.residual.Magnitude(),0,'g',3);
        if (aircraft)
        {
            const auto& m=aircraft->flightControlMeasurements();
            const bool normal=aircraft->flightControlSettings().law==AirbusFBW::Law::Normal;
            text+=tr("\nPrevious interval feedback · %1 · raw %2 / filtered %3 g")
                .arg(QString::fromLatin1(ForceMeasurement::label(aircraft->feedbackMode())))
                .arg(normal && m.loadMeasured ? QString::number(m.nz,'f',4) : tr("N/A"))
                .arg(normal ? QString::number(aircraft->flightControlDiagnostic().nzFiltered,'f',4) : tr("N/A"));
            text+=tr("\nCompleted F4 %1 g / F5 %2 g, midpoint age %3 ms, %4 Hz, support detected %5")
                .arg(s.leafMean.y/ForceMeasurement::g0).arg(s.filtered.y/ForceMeasurement::g0)
                .arg(500*s.dt).arg(1/s.dt).arg(s.contributions.contact);
            if (aircraft->feedbackMode()!=ForceMeasurement::Feedback::Legacy)
                text+=tr("\nM%1 T%2 · body specific %3 m/s² · aero / engine / support Y %4 / %5 / %6 m/s² · %7")
                    .arg(int(PhysicsMath::backend)).arg(SimulationTiming::config.mode).arg(xyz(s.leafMean))
                    .arg(s.contributions.aero.y).arg(s.contributions.propulsion.y).arg(s.contributions.support.y)
                    .arg(!normal ? tr("Direct control") : m.loadMeasured ? tr("input accepted") : tr("no eligible Normal Law input"));
        }
        _forceMeasurement->setText(text);
    }
    const bool playback=aircraft && aircraft->getState()==JSONRigidBody::STATE::PLAYBACK;
    _fbwLaw->setEnabled(aircraft && !playback);
    const bool live=aircraft && !playback;
    _apEngage->setEnabled(live && !aircraft->autopilot().requested());
    _apDisconnect->setEnabled(live && aircraft->autopilot().requested());
    _apModes->setVisible(aircraft!=nullptr);
    _apModes->setEnabled(live && aircraft->cue().active());
    _apStatus->setVisible(aircraft!=nullptr);
    _atControls->setVisible(aircraft!=nullptr);
    _atControls->setEnabled(live);
    _atStatus->setVisible(aircraft!=nullptr);
    if (live)
    {
        const char* names[]={"atSpeed","atMach","apHeading","apTrack","apAltitude","apSpeed"};
        for (int i=0;i<6;++i) {
            auto* box=(i<2?_atControls:_apModes)->findChild<QDoubleSpinBox*>(names[i]);
            if (box && !box->hasFocus()) {
                QSignalBlocker guard(box);
                box->setValue(aircraft->fcu.targets.value[i]*(i==1?.001:1.));
            }
        }
        _atControls->findChild<QCheckBox*>("atEnergy")->setChecked(aircraft->thrustOptions.coordinate);
        _atControls->findChild<QCheckBox*>("atSmooth")->setChecked(aircraft->thrustOptions.smooth);
        _atControls->findChild<QCheckBox*>("atPredict")->setChecked(aircraft->thrustOptions.robust);
        const auto& a=aircraft->autothrust();
        const auto& m=aircraft->thrustSample();
        const auto* inhibit=m.inhibition();
        QString status=tr("A/THR %1%2 · %3 · %4 · Lever %5% · Effective %6%")
            .arg(a.label(),a.limit(),a.reason,inhibit?inhibit:"Eligible")
            .arg(a.active()?a.pilot:aircraft->getPower(0),0,'f',1).arg(aircraft->getPower(0),0,'f',1);
        const auto& sensor=aircraft->flightControlMeasurements();
        status+=tr("\nAP/trim q %1 Pa (margin %2) · Load %3 · Alpha table %4")
            .arg(sensor.qbar,0,'f',1).arg(sensor.qbar-1800,0,'f',1)
            .arg(sensor.loadMeasured?"valid":"unavailable")
            .arg(sensor.alphaEnvelope?"valid":AirbusAP::alphaReason(sensor,aircraft->engineCountAT()==4));
        if (a.active())
            status+=tr("\nSelected %1 · Target %2 kt · Error %3 kt · Accel %4 m/s² · Request %5% · I %6 pp %7"
                       "\nEnergy %8 kJ/kg · %9 W/kg · Thrust %10 / %11 kN")
              .arg(a.selected,0,'f',3).arg(a.target,0,'f',1).arg(a.target-m.cas,0,'f',2)
              .arg(a.acceleration,0,'f',2).arg(a.request,0,'f',1).arg(a.integral,0,'f',2)
              .arg(a.frozen?"frozen":"").arg((a.kinetic+a.potential)/1000,0,'f',1)
              .arg(a.power,0,'f',1).arg(m.thrust/1000,0,'f',1).arg(m.available/1000,0,'f',1);
        if (a.active())
        {
            const auto& air=aircraft->flightControlMeasurements();
            const auto& path=aircraft->autopilot().path;
            status+=tr("\nCAS %1 kt M%2 · VLS %3 (%4 kt) · α %5 (Prot margin %6°)"
                       "\n%7 · MAX %8 s / IDLE %9 s · Reversals %10 · Filter %11 kt")
                .arg(m.cas,0,'f',1).arg(m.mach,0,'f',3).arg(m.vls,0,'f',1).arg(m.cas-m.vls,0,'f',1)
                .arg(air.alpha,0,'f',1).arg(air.alphaProt-air.alpha,0,'f',1)
                .arg(a.energy>0?"Deficit":a.energy<0?"Excess":"Monitoring")
                .arg(a.maxSeconds,0,'f',1).arg(a.idleSeconds,0,'f',1).arg(a.reversals).arg(a.filteredCas,0,'f',1);
            if (aircraft->autopilot().active())
                status+=tr("\nV/S selected / effective / actual %1 / %2 / %3 m/s %4")
                    .arg(path.speed,0,'f',1).arg(path.speedReference,0,'f',1).arg(m.climb,0,'f',1).arg(path.verticalReason);
            if (a.pressureBound) status+=tr(" · 2050 Pa reference floor");
            status+=tr("\nRelief %1 m/s · %2 · Roughness %3 · Filter %4 · Feedback %5")
                .arg(a.relief,0,'f',2).arg(a.releasing?"Releasing":a.anticipatory?"Anticipating":a.relief?"Limited":"Clear")
                .arg(a.roughness,0,'f',2).arg(a.turbulenceWeight,0,'f',2).arg(a.feedbackWeight,0,'f',2);
        }
        for (int i=0;i<aircraft->engineCountAT();++i)
        {
            auto e=aircraft->thrustEngine(i);
            status+=tr("\nE%1  %2 kN  N1 %3%  N2 %4%").arg(i+1).arg(e.thrustNewtons/1000,0,'f',1)
                .arg(e.n1,0,'f',1).arg(e.n2,0,'f',1);
            if (e.n3>0) status+=tr("  N3 %1%").arg(e.n3,0,'f',1);
        }
        _atStatus->setText(status);
    }
    else _atStatus->setText(tr("A/THR unavailable in replay"));
    if (live)
    {
        const auto& ap=aircraft->autopilot();
        const auto& s=aircraft->flightControlMeasurements();
        const auto& law=aircraft->flightControlDiagnostic();
        QString text=tr("%1 · %2 · Request %3 · %4 · %5")
            .arg(dynamic_cast<BAAirbus380JSONRigidBody*>(aircraft) ? "A380" : "A320",
                 QString::fromLatin1(ap.status()),ap.requested() ? tr("on") : tr("off"),
                 ap.active() ? tr("AP pitch/bank") : tr("Pilot"),QString::fromLatin1(ap.reason));
        if (aircraft->flightControlSettings().law==AirbusFBW::Law::Normal)
        {
            const auto velocity=QVRotate(~aircraft->getQGps(),aircraft->velocity());
            text+=tr("\nPitch / bank %1 / %2° · Rates P/R/Y %3 / %4 / %5°/s · CAS %6 kt · Alt %7 m · Path %8°")
                .arg(number(s.pitch),number(s.bank),number(s.pitchRate),number(s.rollRate),number(s.yawRate),
                     number(s.cas),number(aircraft->Height()),number(RadiansToDegrees(std::atan2(velocity.y,velocity.MagnitudeXZ()))));
            if (ap.active())
            {
                const auto& g=ap.path;
                const auto& nav=g.nav;
                text+=tr("\n%1 / %2 · HDG %3° TRK %4° TRUE · Target %5° · Error %6° · Bank command %7° · Roll %8°/s %9")
                    .arg(g.lateralLabel(),g.verticalLabel(),number(nav.heading),nav.trackValid()?number(nav.track):tr("N/A"),
                         g.lateral==AirbusAP::Lateral::Attitude ? "—":number(g.direction),
                         g.lateral==AirbusAP::Lateral::Attitude ? "—":number(g.error),
                         number(ap.demand.bankTarget),number(law.rollDemand),
                         *g.lateralReason?QString::fromLatin1(g.lateralReason):g.lateralLimit?tr("Bank limited"):QString());
                const bool alt=g.armed || g.vertical==AirbusAP::Vertical::Altitude || g.vertical==AirbusAP::Vertical::Capture;
                text+=tr("\nALT %1 → %2 ft MSL · Error %3 ft · V/S actual / selected / reference %4 / %5 / %6 ft/min · %7")
                    .arg(number(nav.altitude/.3048),alt?number(g.altitude/.3048):"—",alt?number((g.altitude-nav.altitude)/.3048):"—",
                         number(nav.climb*60/.3048),g.vertical==AirbusAP::Vertical::Speed?number(g.speed*60/.3048):"—",
                         g.vertical==AirbusAP::Vertical::Attitude?"—":number(g.speedReference*60/.3048),
                         *g.verticalReason?QString::fromLatin1(g.verticalReason):g.verticalLimit?tr("Load request limited"):
                         g.armed?tr("ALT armed"):g.vertical==AirbusAP::Vertical::Capture?tr("Capturing"):QString());
                text+=tr("\nPitch reference %1° · Load requested / protected %2 / %3 g · Flags %4")
                    .arg(g.vertical==AirbusAP::Vertical::Attitude?number(ap.reference.pitch):tr("—"),number(law.requestedNz),
                         number(law.protectedNz),QString::number(law.flags));
            }
            if (ap.active() && !ap.path.selected())
                text+=tr("\nReference %1 / %2° · Error %3 / %4° · Δnz %5 g · Bank target %6° · Protected %7 g")
                    .arg(number(ap.reference.pitch),number(ap.reference.bank),number(ap.reference.pitch-s.pitch),
                         number(ap.reference.bank-s.bank),number(ap.demand.deltaNz),number(ap.demand.bankTarget),number(law.protectedNz));
        }
        if (aircraft->fcu.fd) {
            const auto& cue=aircraft->cue();
            text+=tr("\nFD %1 · %2 / %3 · %4").arg(cue.active()?tr("active"):tr("unavailable"),
                QString(cue.path.lateralLabel()),QString(cue.path.verticalLabel()),QString(cue.reason));
        }
        _apStatus->setText(text);
    }
    else _apStatus->setText(tr("AP status unavailable in replay"));
    for (auto* option:_fbwOptions)
        option->setEnabled(aircraft && !playback);
    const bool active=aircraft && !playback && aircraft->flightControlSettings().law==AirbusFBW::Law::Normal;
    auto* a380=dynamic_cast<BAAirbus380JSONRigidBody*>(aircraft);
    _fbwOptions[9]->setVisible(a380!=nullptr);
    _aileronAllocationStatus->setVisible(a380!=nullptr);
    _aileronAllocation->setVisible(a380!=nullptr);
    if (a380)
    {
        const auto limits=a380->aileronScheduleLimits();
        const auto& s=a380->flightControlMeasurements();
        const auto& d=a380->flightControlDiagnostic();
        const auto current=a380->aileronStates();
        const bool scheduled=a380->aileronScheduleActive();
        _aileronAllocationStatus->setText(playback ?
            (current[0].independentRecording ? tr("Six recorded physical angles") : tr("Legacy recording · one linked angle per wing")) :
            tr("%1 · Aggregate ±%2° · Physical ±25° at 80°/s · CAS %3 kt · Mach %4 · q %5 Pa\n"
               "Flap %6° / slat %7° · Roll input %8 · Rate %9 / %10 °/s · Controller %11°")
                .arg(scheduled ? tr("Independent allocation") : tr("Legacy linked commands"),number(limits.virtualTravel()),
                     active ? number(s.cas) : unavailable,active ? number(s.mach,3) : unavailable,
                     active ? number(s.qbar,0) : unavailable,number(a380->highLiftState().flap),number(a380->highLiftState().slat))
                .arg(active ? number(a380->flightControlPilot().processed.roll) : unavailable,
                     active ? number(d.rollDemand) : unavailable,active ? number(s.rollRate) : unavailable,
                     active ? number(d.command.roll) : unavailable));
        for (int row=0;row<6;++row)
        {
            const auto& surface=current[row];
            QStringList values{unavailable,unavailable,unavailable,unavailable,unavailable,tr("Geometry unavailable")};
            if (surface.available)
            {
                values={playback ? unavailable : number(surface.target),number(surface.actual),
                    playback ? unavailable : number(surface.rate),playback ? unavailable : number(surface.limit),
                    playback ? unavailable : number(surface.weight,3),
                    playback ? (surface.independentRecording ? tr("Recorded") : tr("Legacy linked")) :
                        std::abs(surface.target)>=surface.limit-1.e-5 ? tr("At limit") : tr("Available")};
            }
            for (int col=0;col<values.size();++col)
                _aileronAllocation->item(row,col+1)->setText(values[col]);
        }
    }
    for (std::size_t i=0;i<std::size(_fbwBars);++i)
    {
        _fbwBarLabels[i]->setVisible(active);
        _fbwBars[i]->setVisible(active);
    }
    if (!aircraft || playback)
    {
        _fbwStatus->setText(playback ? tr("Replay uses recorded surfaces") : tr("Select an Airbus"));
        if (playback)
        {
            const auto trim=aircraft->stabiliserDeflections();
            _fbwTelemetry->setText(tr("Recorded stabiliser L/R  %1 / %2 deg")
                .arg(number(trim[0]),number(trim[1])));
        }
        else
            _fbwTelemetry->clear();
        return;
    }
    const auto& settings=aircraft->flightControlSettings();
    const QSignalBlocker lawBlocker(_fbwLaw);
    _fbwLaw->setCurrentIndex(settings.law==AirbusFBW::Law::Normal);
    for (int i=0;i<int(std::size(_fbwOptions));++i)
    {
        const QSignalBlocker blocker(_fbwOptions[i]);
        _fbwOptions[i]->setChecked(i==6 ? aircraft->spoilerController().rollEnabled :
                                           settings.*flightControlOptions[i]);
    }
    const auto direct=aircraft->flightControlDeflections();
    if (!active)
    {
        _fbwStatus->setText(tr("Direct control"));
        _fbwTelemetry->setText(direct ? tr("Elevator target / actual %1 / %2 deg   Aileron target / actual %3 / %4 deg")
            .arg(number(direct->commanded.pitch),number(direct->actual.pitch),
                 number(direct->commanded.roll),number(direct->actual.roll)) : QString{});
        return;
    }
    const auto& d=aircraft->flightControlDiagnostic();
    const auto& s=aircraft->flightControlMeasurements();
    const auto& p=aircraft->flightControlPilot();
    const QStringList phases{tr("Initialising"),tr("Ground"),tr("Transition"),tr("Flight"),tr("Air data unavailable"),tr("Replay")};
    _fbwStatus->setText(tr("Normal Law | %1 | Flight authority %2% | Wheel load %3")
        .arg(phases.at(int(d.phase))).arg(d.blend*100,0,'f',0).arg(d.wow ? tr("Yes") : tr("No")));
    const double bars[]{d.nzDemand,d.nzFiltered,d.rollDemand,s.rollRate};
    for (int i=0;i<4;++i)
    {
        _fbwBars[i]->setValue(qRound(std::clamp(bars[i]*100,
            double(_fbwBars[i]->minimum()),double(_fbwBars[i]->maximum()))));
        _fbwBars[i]->setFormat(number(bars[i],2));
    }
    const auto axes=[](const AirbusFBW::Axes& a) {
        return QStringLiteral("%1 / %2 / %3").arg(a.pitch,0,'f',2).arg(a.roll,0,'f',2).arg(a.yaw,0,'f',2);
    };
    QStringList limits;
    const QStringList flagNames{tr("Alpha"),tr("Load"),tr("Pitch"),tr("Bank"),tr("Overspeed advisory"),
        tr("Position limit"),tr("Rate limit"),tr("Low authority")};
    for (int bit=0;bit<flagNames.size();++bit)
        if (d.flags & (1u<<bit))
            limits<<flagNames[bit];
    const auto axisNames=[&](unsigned mask) {
        QStringList names;
        if (mask & AirbusFBW::Diagnostic::Elevator) names<<tr("Elevator");
        if (mask & AirbusFBW::Diagnostic::Aileron) names<<tr("Aileron");
        if (mask & AirbusFBW::Diagnostic::Rudder) names<<tr("Rudder");
        return names.isEmpty() ? tr("None") : names.join(QStringLiteral(", "));
    };
    const auto& authority=aircraft->flightControlParameters();
    const auto priority=d.pitchPriority==AirbusFBW::Alpha ? tr("Alpha") :
        d.pitchPriority==AirbusFBW::Pitch ? tr("Pitch attitude") :
        d.pitchPriority==AirbusFBW::Load ? tr("Load factor") : tr("None");
    QStringList rows;
    const auto& trim=aircraft->automaticTrimDiagnostic();
    const auto& trimParameters=aircraft->automaticTrimParameters();
    const auto actualTrim=aircraft->stabiliserDeflections();
    const auto targetL=settings.automaticTrim ? trim.targetL : actualTrim[0];
    const auto targetR=settings.automaticTrim ? trim.targetR : actualTrim[1];
    QStringList spoilers;
    for (std::size_t i=0;i<aircraft->spoilerCount();++i)
        spoilers<<QStringLiteral("%1/%2").arg(number(aircraft->spoilerTarget(i),1),number(aircraft->spoilerAngle(i),1));
    const bool moments=_sample && _sampleBody==aircraft;
    const auto recoveryState=!d.alphaAvailable ? tr("Alpha unavailable") :
        (d.positionAxes & AirbusFBW::Diagnostic::Elevator) ? tr("Travel limit") :
        (d.rateAxes & AirbusFBW::Diagnostic::Elevator) ? tr("Rate limit") :
        (d.flags & AirbusFBW::Alpha) ? tr("Alpha limiting") : tr("Monitoring");
    const auto& engine=aircraft->thrustSample();
    if (settings.handover)
    {
        rows<<tr("4G-B %1 | integral correction %2 deg/update")
              .arg(_recoveryStudy->isEnabled() ? _recoveryStudy->currentText() : tr("inactive"))
              .arg(aircraft->flightControlDiagnostic().integralCorrection,0,'f',5);
        const auto& at=aircraft->autothrust();
        const auto reason=s.wow ? tr("Loaded") : d.contactLock ? tr("Rebound inhibited") :
            d.flare.holdTrim ? tr("Flare hold") : s.recoveryClearance<=45 ? tr("Low or unknown clearance") :
            aircraft->autopilot().active() ? tr("AP guidance") : !d.energyEligible ? tr("Law or data unavailable") :
            d.clearTime>=2 ? tr("Climb re-entry") : tr("Airborne eligible");
        rows<<tr("4D %1 · contact latch %2 · clear %3 s · authority %4")
            .arg(reason,d.contactLock ? tr("ON") : tr("OFF"),number(d.clearTime),number(d.authority))
            <<tr("Pilot %1 · protected %2 · measured %3 · filtered %4 g")
            .arg(number(d.requestedNz),number(d.protectedNz),number(s.nz),number(d.nzFiltered));
        if (at.active())
            rows<<tr("Selected %1 · bounded %2 kt · temporary floor %3 · effective %4 kt · reversals %5")
              .arg(number(at.selected,3),number(at.envelopeTarget),at.extraMargin>0 ? number(s.vls+at.extraMargin) : tr("off"),
                   number(at.target)).arg(at.reversals);
    }
    const auto mode=settings.handover ? "4D" : settings.sustained ? "4C" : settings.recovery ? "4B" : "4";
    rows<<tr("Stage %1 longitudinal protection · %2").arg(mode,recoveryState)
        <<tr("Energy unloading %1 g · %2 · pitch rate %3 deg/s")
            .arg(number(d.unload,3),d.unload>.001 ? tr("Climbing near VLS") :
              !settings.sustained && !settings.handover ? tr("Energy unloading off") : aircraft->autopilot().active() ? tr("AP guidance") :
              !d.energyEligible ? tr("Inhibited") : tr("Margin or climb released"),number(s.pitchRate))
        <<tr("Margin %1 kt · q %2 Pa · thrust %3 / %4 kN · elevator target %5 deg")
            .arg(s.vls>0 ? number(s.cas-s.vls) : unavailable,number(s.qbar),number(engine.thrust/1000),
                 number(engine.available/1000),number(d.command.pitch))
        <<tr("Useful moment unavailable live · thrust feedforward off")
        <<tr("Stick %1  |  Requested / protected / actual g   %2 / %3 / %4")
            .arg(number(p.processed.pitch),number(d.requestedNz),number(d.protectedNz),s.loadMeasured ? number(s.nz) : unavailable)
        <<tr("Alpha / Prot / Max (deg)  %1 / %2 / %3   Rate %4 deg/s")
            .arg(number(s.alpha),s.alphaEnvelope ? number(s.alphaProt) : unavailable,
                 s.alphaEnvelope ? number(s.alphaMax) : unavailable,d.alphaAvailable ? number(d.alphaRate) : unavailable)
        <<tr("Elevator demand / actual / down travel left (deg)  %1 / %2 / %3")
            .arg(number(d.normalElevatorDemand),number(s.actual.pitch),number(aircraft->flightControlParameters().elevatorTravel-s.actual.pitch))
        <<tr("Integral %1 deg · %2    Engine / net pitch (kNm) %3 / %4")
            .arg(number(d.integral.pitch),(d.antiWindupAxes & AirbusFBW::Diagnostic::Elevator) ? tr("Anti-windup") :
                 std::abs(d.integral.pitch)>=7.999 ? tr("At limit") : tr("In range"),
                 moments ? number(subtotal(*_sample,{ForceGroup::LeftEngine,ForceGroup::RightEngine}).moment.x/1000) : unavailable,
                 moments ? number(_sample->total.moment.x/1000) : unavailable)
        <<tr("AP %1 · A/THR %2").arg(aircraft->autopilot().reason,aircraft->autothrust().label());
    rows<<tr("Spoilers target/actual (deg)        %1").arg(spoilers.join("  "));
    rows<<tr("Landing flare                       %1   |   Blend %2%")
            .arg(QString::fromLatin1(AirbusFlare::modeName(d.flare.mode))).arg(100*d.flare.blend,0,'f',0)
        <<tr("Flare AGL / pitch reference         %1 m / %2 deg   Protection priority %3")
            .arg(d.flare.clearance>=0 ? number(d.flare.clearance) : unavailable,
                 d.flare.holdTrim ? number(d.flare.referencePitch) : unavailable,
                 d.flare.protectionPriority ? tr("Yes") : tr("No"))
        <<tr("Flare elevator seed / pilot / rate / cue  %1 / %2 / %3 / %4 deg")
            .arg(number(d.flare.seed),number(d.flare.pilotTerm),number(d.flare.rateTerm),number(d.flare.restoringCue))
        <<tr("Elevator Normal Law / flare / combined   %1 / %2 / %3 deg")
            .arg(number(d.normalElevatorDemand),number(d.flare.target),number(d.command.pitch))
        <<tr("Automatic trim                      %1").arg(trim.status!=AirbusAutoTrim::Status::AirData ? QString::fromLatin1(AirbusAutoTrim::statusName(trim.status)) :
            !s.loadMeasured ? tr("Load unavailable") : !s.valid ? tr("Invalid motion or air data") :
            s.qbar<1800 ? tr("Dynamic pressure below 1800 Pa") :
            !s.alphaEnvelope ? QString::fromLatin1(AirbusAP::alphaReason(s,aircraft->engineCountAT()==4)) : tr("Flight state unavailable"))
        <<tr("THS actual L/R and target L/R       %1 / %2  |  %3 / %4 deg")
            .arg(number(actualTrim[0]),number(actualTrim[1]),number(targetL),number(targetR))
        <<tr("Elevator mean / filtered           %1 / %2 deg   THS rate %3 deg/s")
            .arg(number(trim.elevator),number(trim.filtered),number(trim.rate))
        <<tr("THS travel ±%1 deg                  Auto rate limit %2 deg/s   Saturated %3")
            .arg(number(trimParameters.travel),number(trimParameters.rate,2),trim.atLimit ? tr("Yes") : tr("No"))
        <<tr("Pitch / roll / yaw                 Raw %1     Processed %2").arg(axes(p.raw),axes(p.processed))
        <<tr("Roll pilot / limited / actual      %1 / %2 / %3 deg/s")
            .arg(number(d.pilotRollDemand),number(d.rollDemand),number(s.rollRate))
        <<tr("Load request / filtered / measured     %1 / %2 / %3 g")
            .arg(number(d.requestedNz),number(d.nzDemand),d.loadMeasured ? number(s.nz) : unavailable)
        <<tr("Targets / actual (deg)             %1   |   %2").arg(axes(d.command),axes(s.actual))
        <<tr("Remaining physical travel (deg)     %1")
            .arg(axes({authority.elevatorTravel-std::abs(s.actual.pitch),authority.aileronTravel-std::abs(s.actual.roll),
                       authority.rudderTravel-std::abs(s.actual.yaw)}))
        <<tr("Position limit / command slew      %1   |   %2")
            .arg(axisNames(d.positionAxes),axisNames(d.rateAxes))
        <<tr("Pitch priority / anti-windup       %1   |   %2").arg(priority,axisNames(d.antiWindupAxes))
        <<tr("Roll spoiler input / bank g bias    %1 / %2 g")
            .arg(number(aircraft->spoilerController().rollDemand()),number(d.bankCompensation-1))
        <<tr("Yaw rate / sideslip / turn (deg)     %1")
            .arg(axes({d.yawRateTerm,d.yawBetaTerm,d.yawCoordinationTerm}))
        <<tr("Proportional / integral            %1   |   %2").arg(axes(d.proportional),axes(d.integral))
        <<tr("Damping / roll feedforward         %1").arg(axes(d.damping))
        <<tr("Gain scales                        %1 / %2 / %3").arg(number(d.pitchScale),number(d.rollScale),number(d.yawScale))
        <<tr("Pitch / bank / hold (deg)           %1 / %2 / %3").arg(number(s.pitch),number(s.bank),number(d.bankTarget))
        <<tr("Body rates (deg/s)                 %1").arg(axes({s.pitchRate,s.rollRate,s.yawRate}))
        <<tr("CAS / TAS (kt) and Mach            %1 / %2 / %3").arg(number(s.cas),number(s.tas/.514444),number(s.mach,3))
        <<tr("AoA / beta / alpha thresholds      %1 / %2 / %3 / %4 deg").arg(number(s.alpha),number(s.beta),
                s.alphaEnvelope ? number(s.alphaProt) : unavailable,s.alphaEnvelope ? number(s.alphaMax) : unavailable)
        <<tr("Alpha availability / margin         %1   |   %2 deg")
            .arg(d.alphaAvailable ? tr("Available") : tr("Unavailable"),
                 s.alphaEnvelope ? number(s.alphaProt-s.alpha) : unavailable)
        <<tr("Nose-down elevator travel left      %1 deg")
            .arg(number(authority.elevatorTravel-s.actual.pitch))
        <<tr("Manual stabiliser / margin          %1 / %2 deg")
            .arg(number(s.stabiliser),number(10-std::abs(s.stabiliser)))
        <<tr("Limiters                          %1%2").arg(limits.isEmpty() ? tr("None") : limits.join(QStringLiteral(", ")),
            d.antiWindup ? tr(" | Anti-windup") : QString{});
    for (std::size_t i=0;i<aircraft->spoilerCount();++i)
        rows<<tr("Spoiler %1 target / actual (deg)     %2 / %3").arg(i+1)
                .arg(number(aircraft->spoilerTarget(i)),number(aircraft->spoilerAngle(i)));
    _fbwTelemetry->setText(rows.join(QLatin1Char('\n')));
}

void AerodynamicDiagnosticsWindow::showWindTunnel()
{
    _tabs->setCurrentWidget(_flowPage);
    show();
    raise();
    activateWindow();
    _flowPage->activate();
}
