#pragma once

#include "EnvironmentalClock.h"

#include <QPointF>
#include <QSizeF>

class QPainter;
class QWindow;

class EnvironmentControls
{
public:
    const EnvironmentalClock& clock() const { return _clock; }
    const QString& preset() const { return _preset; }
    void paint(QPainter& painter, QSizeF outsideView, const QDateTime& utc) const;
    bool press(QPointF point, QSizeF outsideView, QWindow& window);
    bool move(QPointF point, QSizeF outsideView);
    bool release(QPointF point, QSizeF outsideView);

    QJsonObject save() const;
    void restore(const QJsonObject& state);

private:
    void scrub(qreal fraction);
    void chooseSky(QWindow& window, QPointF position);
    void chooseUtc(QWindow& window);

    EnvironmentalClock _clock;
    QString _preset = QStringLiteral("SkyLive");
    bool _visible = true;
    bool _timeline = false;
    bool _dragging = false;
    bool _pressed = false;
};
