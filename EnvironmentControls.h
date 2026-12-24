#pragma once

#include "EnvironmentalClock.h"
#include "Airport.h"
#include "EnvironmentWeather.h"
#include "FlightEffects.h"

#include <QPointF>
#include <QRectF>
#include <QSizeF>
#include <array>

class QPainter;
class QWindow;

class EnvironmentControls
{
public:
    enum class Action { None, ResetPosition, ResetApproach, ToggleInfo, Brakes, Record, Playback, PlayLast,
                        PreviousCamera, NextCamera, TogglePfd, ToggleNd, ToggleEngine };

    const EnvironmentalClock& clock() const { return _clock; }
    bool runwayLightsVisible() const { return _runwayLightsVisible; }
    bool landingLightsOn() const { return _landingLightsOn; }
    const FlightEffectSettings& effects() const { return _effects; }
    void toggleLandingLights() { _landingLightsOn = !_landingLightsOn; }
    EnvironmentWeather& weather() { return _weather; }
    const QString& preset() const { return _preset; }
    qreal bottomEdge(QSizeF outsideView) const;
    void paint(QPainter& painter, QSizeF outsideView, const QDateTime& utc, Airport airport, bool brakes, bool info,
               const QString& recordingStatus, bool recording, bool showInstruments, const std::array<bool, 3>& expanded) const;
    void paintMouseToggle(QPainter& painter, const QRectF& rect, bool enabled, bool highlighted) const;
    static bool overInstrumentButton(QSizeF outsideView, QPointF point);
    bool press(QPointF point, QSizeF outsideView, QWindow& window, Airport& requestedAirport, Action& action, bool showInstruments);
    bool move(QPointF point, QSizeF outsideView);
    bool release(QPointF point, QSizeF outsideView, Action& action);

    QJsonObject save() const;
    void restore(const QJsonObject& state);

private:
    void scrub(qreal fraction);
    void chooseSky(QWindow& window, QPointF position);
    void chooseUtc(QWindow& window);
    void chooseWeather(QWindow& window);

    EnvironmentalClock _clock;
    EnvironmentWeather _weather;
    FlightEffectSettings _effects;
    QString _preset = QStringLiteral("SkyLive");
    bool _visible = true;
    bool _runwayLightsVisible = true;
    bool _landingLightsOn = false;
    bool _timeline = false;
    bool _dragging = false;
    bool _pressed = false;
    Action _navigationPressed = Action::None;
};
