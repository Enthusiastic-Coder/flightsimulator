#include "stdafx.h"
#include "EnvironmentControls.h"
#include "EnvironmentSky.h"

#include <QAction>
#include <QCheckBox>
#include <QDateEdit>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QTimer>
#include <QDialog>
#include <QDialogButtonBox>
#include <QLineF>
#include <QMenu>
#include <QPainter>
#include <QVBoxLayout>
#include <QWindow>
#include <algorithm>

namespace
{
const QRectF visibility(8, 8, 46, 23);
const QRectF skyButton(58, 8, 43, 23);
const QRectF timeButton(105, 8, 47, 23);
const QRectF liveButton(156, 8, 45, 23);
const QRectF weatherButton(205, 8, 44, 23);
using Action = EnvironmentControls::Action;
struct ActionButton
{
    Action action;
    const char* label;
};
constexpr ActionButton actionButtons[] = {
    {Action::ResetPosition, "RESET POS"},
    {Action::ResetApproach, "RESET APPR"},
    {Action::ToggleInfo, "INFO"},
    {Action::Brakes, "BRAKES"},
    {Action::Record, "RECORD"},
    {Action::Playback, "PLAYBACK"},
    {Action::PlayLast, "PLAY LAST"},
};
constexpr qreal actionButtonWidth = 84;
constexpr qreal actionButtonStep = actionButtonWidth + 4;
constexpr int actionButtonCount = sizeof(actionButtons) / sizeof(actionButtons[0]);

constexpr Action navigationActions[] = {Action::PreviousCamera, Action::NextCamera};
constexpr int navigationCount = sizeof(navigationActions) / sizeof(navigationActions[0]);
constexpr qreal navigationWidth = 58;
constexpr qreal navigationStep = navigationWidth + 4;
constexpr Action instrumentActions[] = {Action::TogglePfd, Action::ToggleNd, Action::ToggleEngine};
constexpr const char* instrumentLabels[] = {"PFD", "ND", "ENG"};
constexpr qreal fpsBadgeWidth = 80;
constexpr qreal fpsBadgeHeight = 23;
constexpr qreal fpsBadgeTop = 34;

qreal fpsBadgeScale(QSizeF outsideView)
{
    return std::clamp(std::min((outsideView.width() * 0.2 - 8) / fpsBadgeWidth,
                               outsideView.height() / 65), 0.0, 1.0);
}

struct ControlsLayout
{
    explicit ControlsLayout(QSizeF outsideView)
    {
        // Keep the environmental controls and simulator toolbar in separate screen regions.
        const qreal availableWidth = outsideView.width() * 0.4;
        const bool compact = availableWidth < 614;
        const bool stackDate = availableWidth < 369;
        const int timelineTop = stackDate ? 86 : compact ? 60 : 34;
        scale = std::max(0.01, std::min({1.0, availableWidth / 257, outsideView.height() / (timelineTop + 57)}));
        runway = compact ? QRectF(8, 34, 46, 23) : QRectF(253, 8, 46, 23);
        airport = compact ? QRectF(58, 34, 121, 23) : QRectF(303, 8, 121, 23);
        date = stackDate ? QRectF(8, 60, 178, 23)
                         : compact ? QRectF(183, 34, 178, 23) : QRectF(428, 8, 178, 23);
        timeline = QRectF(8, timelineTop, std::min(473.0, availableWidth / scale - 16), 50);
        const qreal actionWidth = availableWidth - 16;
        actionColumns = actionWidth >= actionButtonStep * actionButtonCount ? actionButtonCount : 4;
        const int actionRows = (actionButtonCount + actionColumns - 1) / actionColumns;
        const qreal actionHeight = 26 * actionRows + 23;
        actionScale = std::max(0.01, std::min({1.0, actionWidth / (actionColumns * actionButtonStep - 4),
                                               (outsideView.height() - 16) / actionHeight}));
        actionOrigin = QPointF(outsideView.width() - 8 - (actionColumns * actionButtonStep - 4) * actionScale, 8);
        track = QLineF(timeline.left() + 14, timeline.top() + 19, timeline.right() - 14, timeline.top() + 19);
    }

    QRectF actionRect(int index) const
    {
        return QRectF((index % actionColumns) * actionButtonStep, 26 + (index / actionColumns) * 26,
                      actionButtonWidth, 23);
    }

    QRectF navigationRect(int index) const
    {
        const qreal right = actionColumns * actionButtonStep - 4;
        return QRectF(right - (navigationCount - 1 - index) * navigationStep - navigationWidth,
                      0, navigationWidth, 23);
    }

    QRectF landingLightsRect() const
    {
        constexpr qreal width = 130;
        return QRectF(navigationRect(0).left() - 4 - width, 0, width, 23);
    }

    QRectF instrumentRect(int index) const { return QRectF(landingLightsRect().left() - (3 - index) * 31, 0, 27, 23); }

    Action navigationAt(QPointF point) const
    {
        for (int i = 0; i < navigationCount; ++i)
        {
            if (navigationRect(i).contains(point))
                return navigationActions[i];
        }
        return Action::None;
    }

    qreal actionScale;
    int actionColumns;
    QPointF actionOrigin;
    qreal scale;
    QRectF runway;
    QRectF airport;
    QRectF date;
    QRectF timeline;
    QLineF track;
};

void setBadgeStyle(QPainter& painter)
{
    painter.setRenderHint(QPainter::Antialiasing);
    QFont font = painter.font();
    font.setPixelSize(12);
    font.setWeight(QFont::DemiBold);
    painter.setFont(font);
}

// Rounded radar badge treatment adapted from Tracker's drawRadarBadge.
void drawBadge(QPainter& painter, const QRectF& rect, const QString& text, bool selected = false,
               bool recording = false)
{
    painter.setPen(Qt::NoPen);
    painter.setBrush(recording ? QColor(104, 35, 48, 246)
        : selected ? QColor(29, 57, 112, 244) : QColor(22, 32, 44, 232));
    painter.drawRoundedRect(rect, 6, 6);
    if (recording)
    {
        painter.setBrush(QColor(255, 111, 111));
        painter.drawEllipse(QPointF(rect.left() + 10, rect.center().y()), 3, 3);
    }
    painter.setPen(QColor(235, 243, 251));
    painter.drawText(recording ? rect.adjusted(13, 0, 0, 0) : rect, Qt::AlignCenter, text);
}
}

qreal EnvironmentControls::bottomEdge(QSizeF outsideView) const
{
    const ControlsLayout layout(outsideView);
    const qreal environmentBottom = _visible
        ? (_timeline ? layout.timeline.bottom() : layout.date.bottom())
        : visibility.bottom();
    const qreal actionBottom = layout.actionOrigin.y()
        + layout.actionRect(actionButtonCount - 1).bottom() * layout.actionScale;
    return std::max({environmentBottom * layout.scale, actionBottom,
                     fpsBadgeTop + fpsBadgeHeight * fpsBadgeScale(outsideView)});
}

void EnvironmentControls::paint(QPainter& painter, QSizeF outsideView, const QDateTime& utc, Airport airport, bool brakes, bool info,
                                const QString& recordingStatus, bool recording, bool showInstruments,
                                const std::array<bool, 3>& expanded, double fps) const
{
    painter.save();
    const ControlsLayout layout(outsideView);
    setBadgeStyle(painter);

    painter.save();
    painter.translate(layout.actionOrigin);
    painter.scale(layout.actionScale, layout.actionScale);
    drawBadge(painter, layout.landingLightsRect(), _landingLightsOn
        ? QStringLiteral("LAND LIGHTS ON") : QStringLiteral("LAND LIGHTS OFF"), _landingLightsOn);
    drawBadge(painter, layout.navigationRect(0), QStringLiteral("\u2039 CAM"),
              _navigationPressed == Action::PreviousCamera);
    drawBadge(painter, layout.navigationRect(1), QStringLiteral("CAM \u203a"),
              _navigationPressed == Action::NextCamera);
    if (showInstruments)
        for (int i = 0; i < 3; ++i)
            drawBadge(painter, layout.instrumentRect(i), QString::fromLatin1(instrumentLabels[i]), expanded[i]);
    for (int i = 0; i < actionButtonCount; ++i)
    {
        const auto& button = actionButtons[i];
        const bool activeRecording = button.action == Action::Record && recording;
        const bool selected = (button.action == Action::Brakes && brakes)
                           || (button.action == Action::ToggleInfo && info);
        const auto label = activeRecording ? QStringLiteral("STOP REC") : QString::fromLatin1(button.label);
        drawBadge(painter, layout.actionRect(i), label, selected, activeRecording);
    }
    painter.restore();

    if (!recordingStatus.isEmpty())
    {
        const qreal contentWidth = painter.fontMetrics().horizontalAdvance(recordingStatus) + 30;
        const qreal badgeScale = std::min(1.0, (outsideView.width() * 0.2 - 8.0) / contentWidth);
        if (badgeScale > 0)
        {
            painter.save();
            painter.translate((outsideView.width() - contentWidth * badgeScale) * 0.5, 8);
            painter.scale(badgeScale, badgeScale);
            const QRectF badge(0, 0, contentWidth, 23);
            drawBadge(painter, badge, {});
            painter.setPen(recording ? QColor(255, 111, 111) : QColor(235, 243, 251));
            painter.drawText(badge, Qt::AlignCenter, recordingStatus);
            painter.restore();
        }
    }

    if (const qreal scale = fpsBadgeScale(outsideView); scale > 0)
    {
        painter.save();
        painter.translate((outsideView.width() - fpsBadgeWidth * scale) / 2, fpsBadgeTop);
        painter.scale(scale, scale);
        drawBadge(painter, QRectF(0, 0, fpsBadgeWidth, fpsBadgeHeight),
                  fps > 0.0 ? QStringLiteral("%1 FPS").arg(fps, 0, 'f', 1) : QStringLiteral("— FPS"));
        painter.restore();
    }

    painter.scale(layout.scale, layout.scale);
    drawBadge(painter, visibility, _visible ? QStringLiteral("HIDE") : QStringLiteral("ENV"));
    if (_visible)
    {
        drawBadge(painter, skyButton, QStringLiteral("SKY"), _preset != QStringLiteral("SkyLive"));
        drawBadge(painter, timeButton, QStringLiteral("TIME"), _timeline);
        drawBadge(painter, liveButton, QStringLiteral("LIVE"), _clock.isLive());
        drawBadge(painter, weatherButton, QStringLiteral("WX"), _weather.live);
        drawBadge(painter, layout.runway, QStringLiteral("RWY"), _runwayLightsVisible);
        drawBadge(painter, layout.airport, airport == Airport::EGLL
            ? QStringLiteral("AIRPORT EGLL") : QStringLiteral("AIRPORT LXGB"));
        drawBadge(painter, layout.date, utc.toString(QStringLiteral("yyyy-MM-dd HH:mm:ss 'UTC'")));
        if (_timeline)
        {
            drawBadge(painter, layout.timeline, {});
            painter.setPen(QPen(QColor(152, 183, 206), 1.5));
            painter.drawLine(layout.track);
            for (int h = 0; h <= 24; h += 6)
            {
                const qreal x = layout.track.pointAt(h / 24.0).x();
                const qreal y = layout.track.y1();
                painter.drawLine(QPointF(x, y), QPointF(x, y + 6));
                painter.drawText(QRectF(x - 14, y + 8, 28, 15), Qt::AlignCenter,
                                 QStringLiteral("%1").arg(h, 2, 10, QLatin1Char('0')));
            }
            painter.setPen(QColor(235, 243, 251));
            painter.setBrush(QColor(96, 194, 239));
            painter.drawEllipse(layout.track.pointAt(utc.time().msecsSinceStartOfDay() / 86400000.0), 5, 5);
        }
    }
    painter.restore();
}

void EnvironmentControls::scrub(qreal fraction)
{
    fraction = std::clamp(fraction, 0.0, 1.0);
    _clock.selectTime(QTime(0, 0).addSecs(qRound(fraction * 86399)));
}

bool EnvironmentControls::overInstrumentButton(QSizeF outsideView, QPointF point)
{
    const ControlsLayout layout(outsideView);
    const QPointF actionPoint = (point - layout.actionOrigin) / layout.actionScale;
    for (int i = 0; i < 3; ++i)
        if (layout.instrumentRect(i).contains(actionPoint))
            return true;
    return false;
}

bool EnvironmentControls::press(QPointF point, QSizeF outsideView, QWindow& window, Airport& requestedAirport, Action& action, bool showInstruments)
{
    const ControlsLayout layout(outsideView);
    const QPointF actionPoint = (point - layout.actionOrigin) / layout.actionScale;
    if (showInstruments)
        for (int i = 0; i < 3; ++i)
            if (layout.instrumentRect(i).contains(actionPoint))
            {
                action = instrumentActions[i];
                _pressed = true;
                return true;
            }
    if (layout.landingLightsRect().contains(actionPoint))
    {
        toggleLandingLights();
        _pressed = true;
        return true;
    }
    _navigationPressed = layout.navigationAt(actionPoint);
    if (_navigationPressed != Action::None)
    {
        _pressed = true;
        return true;
    }
    for (int i = 0; i < actionButtonCount; ++i)
    {
        if (!layout.actionRect(i).contains(actionPoint))
            continue;
        const auto candidate = actionButtons[i].action;
        action = candidate;
        _pressed = true;
        return true;
    }
    point /= layout.scale;
    if (visibility.contains(point))
    {
        _visible = !_visible;
    }
    else if (!_visible)
    {
        return false;
    }
    else if (skyButton.contains(point))
    {
        chooseSky(window, skyButton.bottomLeft() * layout.scale);
        return true;
    }
    else if (timeButton.contains(point))
    {
        _timeline = !_timeline;
    }
    else if (liveButton.contains(point))
    {
        _clock.selectLive();
    }
    else if (weatherButton.contains(point))
    {
        chooseWeather(window);
        return true;
    }
    else if (layout.runway.contains(point))
    {
        _runwayLightsVisible = !_runwayLightsVisible;
    }
    else if (layout.airport.contains(point))
    {
        QMenu menu;
        auto* heathrow = menu.addAction(QStringLiteral("EGLL  Heathrow"));
        auto* gibraltar = menu.addAction(QStringLiteral("LXGB  Gibraltar"));
        heathrow->setCheckable(true);
        gibraltar->setCheckable(true);
        heathrow->setChecked(requestedAirport == Airport::EGLL);
        gibraltar->setChecked(requestedAirport == Airport::LXGB);
        menu.winId();
        menu.windowHandle()->setTransientParent(&window);
        const auto* selected = menu.exec(window.mapToGlobal((layout.airport.bottomLeft() * layout.scale).toPoint()));
        if (selected)
            requestedAirport = selected == heathrow ? Airport::EGLL : Airport::LXGB;
        return true;
    }
    else if (layout.date.contains(point))
    {
        chooseUtc(window);
        return true;
    }
    else if (_timeline && layout.timeline.contains(point))
    {
        _dragging = true;
        scrub((point.x() - layout.track.x1()) / layout.track.length());
    }
    else
    {
        return false;
    }
    _pressed = true;
    return true;
}

bool EnvironmentControls::move(QPointF point, QSizeF outsideView)
{
    if (_dragging)
    {
        const ControlsLayout layout(outsideView);
        scrub((point.x() / layout.scale - layout.track.x1()) / layout.track.length());
    }
    return _pressed;
}

bool EnvironmentControls::release(QPointF point, QSizeF outsideView, Action& action)
{
    if (_navigationPressed != Action::None)
    {
        const ControlsLayout layout(outsideView);
        const QPointF actionPoint = (point - layout.actionOrigin) / layout.actionScale;
        if (layout.navigationAt(actionPoint) == _navigationPressed)
            action = _navigationPressed;
        _navigationPressed = Action::None;
    }
    const bool handled = move(point, outsideView);
    _dragging = false;
    _pressed = false;
    return handled;
}

void EnvironmentControls::chooseSky(QWindow& window, QPointF position)
{
    QMenu menu;
    for (const auto& preset : EnvironmentSky::presets())
    {
        auto* action = menu.addAction(preset);
        action->setCheckable(true);
        action->setChecked(preset == _preset);
    }
    menu.winId();
    menu.windowHandle()->setTransientParent(&window);
    if (const auto* action = menu.exec(window.mapToGlobal(position.toPoint())))
        _preset = action->text();
}

void EnvironmentControls::chooseUtc(QWindow& window)
{
    QDialog dialog;
    dialog.setWindowTitle(QStringLiteral("Environment UTC date and time"));
    auto* layout = new QVBoxLayout(&dialog);
    const auto utc = _clock.utc();
    auto* date = new QDateEdit(utc.date(), &dialog);
    date->setDisplayFormat(QStringLiteral("yyyy-MM-dd"));
    date->setCalendarPopup(true);
    date->setDateRange(QDate(1900, 1, 1), QDate(2199, 12, 31));
    layout->addWidget(date);
    auto* time = new QTimeEdit(utc.time(), &dialog);
    time->setDisplayFormat(QStringLiteral("HH:mm:ss"));
    layout->addWidget(time);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    layout->addWidget(buttons);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    dialog.winId();
    dialog.windowHandle()->setTransientParent(&window);
    if (dialog.exec() == QDialog::Accepted)
        _clock.selectUtc(date->date(), time->time());
}

void EnvironmentControls::chooseWeather(QWindow& window)
{
    QDialog dialog;
    dialog.setWindowTitle(QStringLiteral("Weather"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* form = new QFormLayout;
    layout->addLayout(form);
    auto* source = new QComboBox(&dialog);
    source->addItems({QStringLiteral("Manual"), QStringLiteral("Live METAR")});
    source->setCurrentIndex(_weather.live ? 1 : 0);
    form->addRow(QStringLiteral("Source"), source);

    auto* report = new QLabel(_weather.reportSummary(), &dialog);
    report->setTextFormat(Qt::PlainText);
    report->setWordWrap(true);
    report->setTextInteractionFlags(Qt::TextSelectableByMouse);
    report->setMinimumWidth(320);
    form->addRow(report);

    auto* manual = new QWidget(&dialog);
    auto* fields = new QFormLayout(manual);
    fields->setContentsMargins(0,0,0,0);
    form->addRow(manual);
    auto* profile = new QComboBox(manual);
    profile->addItems({QStringLiteral("Clear"), QStringLiteral("Scattered"), QStringLiteral("Broken"), QStringLiteral("Overcast")});
    profile->setCurrentIndex(static_cast<int>(_weather.profile));
    fields->addRow(QStringLiteral("Profile"), profile);
    const auto spin = [&dialog](QFormLayout* form, const QString& label, const QString& units,
                               double min, double max, double value, int decimals) {
        auto* box = new QDoubleSpinBox(&dialog);
        box->setDecimals(decimals);
        box->setRange(min, max);
        box->setValue(value);
        box->setSuffix(units);
        form->addRow(label, box);
        return box;
    };
    auto* height = spin(fields, "Cloud base (MSL)", " ft", 0, 45000, _weather.heightFeet, 0);
    auto* coverage = spin(fields, "Cloud coverage", " %", 0, 100, _weather.coverage * 100, 0);
    auto* wind = spin(fields, "Wind speed", " kt", 0, 250, _weather.windKnots, 0);
    auto* direction = spin(fields, "Wind from (true)", " deg", 0, 360, _weather.windFrom, 0);
    auto* visibility = spin(fields, "Visibility", " km", 0.05, 100, _weather.visibilityKm, 2);
    auto* opacity = spin(form, "Cloud opacity", " %", 0, 100, _weather.opacity * 100, 0);
    const auto check = [&](const QString& text, bool enabled) {
        auto* box = new QCheckBox(text, &dialog);
        box->setChecked(enabled);
        form->addRow(box);
        return box;
    };
    auto* tyreSmoke = check(QStringLiteral("Tyre smoke"), _effects.smoke);
    auto* rubber = check(QStringLiteral("Runway rubber"), _effects.rubber);
    auto* contrails = check(QStringLiteral("Engine contrails"), _effects.contrails);
    auto* moisture = spin(form, "Upper-air moisture estimate", " %", 0, 100, _effects.upperAirMoisture * 100, 0);
    moisture->setToolTip(QStringLiteral("Visual estimate for contrail formation and persistence. METAR does not measure cruise-level humidity."));
    QObject::connect(profile, &QComboBox::currentIndexChanged, coverage, [coverage](int index) {
        coverage->setValue(100 * EnvironmentWeather::coverageFor(static_cast<EnvironmentWeather::Profile>(index)));
    });
    const auto refresh = [this, source, manual, report] {
        const bool live = source->currentIndex() == 1;
        manual->setVisible(!live);
        report->setVisible(live);
        if (live)
            report->setText(_weather.reportSummary());
    };
    QObject::connect(source, &QComboBox::currentIndexChanged, &dialog, refresh);
    QTimer timer;
    QObject::connect(&timer, &QTimer::timeout, &dialog, refresh);
    timer.start(1000);
    refresh();

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    layout->addWidget(buttons);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    dialog.winId();
    dialog.windowHandle()->setTransientParent(&window);
    if (dialog.exec() == QDialog::Accepted)
    {
        _weather.configure(source->currentIndex() == 1, static_cast<EnvironmentWeather::Profile>(profile->currentIndex()),
                           height->value(), coverage->value() / 100, opacity->value() / 100,
                           wind->value(), direction->value(), visibility->value());
        _effects = {tyreSmoke->isChecked(), rubber->isChecked(), contrails->isChecked(),
                    static_cast<float>(moisture->value() / 100)};
    }
}

QJsonObject EnvironmentControls::save() const
{
    auto state = _clock.save();
    state.insert(QStringLiteral("Sky"), _preset);
    state.insert(QStringLiteral("Weather"), _weather.save());
    state.insert(QStringLiteral("Visible"), _visible);
    state.insert(QStringLiteral("RunwayLights"), _runwayLightsVisible);
    state.insert(QStringLiteral("LandingLights"), _landingLightsOn);
    state.insert(QStringLiteral("Timeline"), _timeline);
    state.insert(QStringLiteral("FlightEffects"), QJsonObject{
        {QStringLiteral("TyreSmoke"), _effects.smoke}, {QStringLiteral("RunwayRubber"), _effects.rubber},
        {QStringLiteral("Contrails"), _effects.contrails},
        {QStringLiteral("UpperAirMoisture"), _effects.upperAirMoisture}});
    return state;
}

void EnvironmentControls::restore(const QJsonObject& state)
{
    _clock.restore(state);
    _weather.restore(state.value(QStringLiteral("Weather")).toObject());
    const auto preset = state.value(QStringLiteral("Sky")).toString();
    if (EnvironmentSky::presets().contains(preset))
        _preset = preset;
    _visible = state.value(QStringLiteral("Visible")).toBool(true);
    _runwayLightsVisible = state.value(QStringLiteral("RunwayLights")).toBool(true);
    _landingLightsOn = state.value(QStringLiteral("LandingLights")).toBool(false);
    _timeline = state.value(QStringLiteral("Timeline")).toBool(false);
    const auto effects = state.value(QStringLiteral("FlightEffects")).toObject();
    _effects.smoke = effects.value(QStringLiteral("TyreSmoke")).toBool(true);
    _effects.rubber = effects.value(QStringLiteral("RunwayRubber")).toBool(true);
    _effects.contrails = effects.value(QStringLiteral("Contrails")).toBool(true);
    _effects.upperAirMoisture = static_cast<float>(
        std::clamp(effects.value(QStringLiteral("UpperAirMoisture")).toDouble(0.55), 0.0, 1.0));
}
