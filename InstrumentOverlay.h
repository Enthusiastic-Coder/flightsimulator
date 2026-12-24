#pragma once

#include <QJsonObject>
#include <QRectF>

class QPainter;

class InstrumentOverlay
{
public:
    InstrumentOverlay(const QString& title, QPointF placement, qreal size);
    void reset();
    bool interacting() const { return _gesture != Gesture::None; }
    bool visible() const { return _visible; }
    void toggle() { _visible = !_visible; }
    QRectF bounds(const QRectF& area) const;
    QRectF displayRect(const QRectF& area) const;
    void paintChrome(QPainter& painter, const QRectF& area) const;
    bool press(QPointF point, const QRectF& area);
    bool move(QPointF point, const QRectF& area);
    bool release();
    bool blocksMouse(QPointF point, const QRectF& area) const;
    QJsonObject save() const;
    void restore(const QJsonObject& state);

private:
    enum class Gesture { None, Move, Resize, Close };
    bool _visible = false;
    QString _title;
    QPointF _defaultPlacement;
    qreal _defaultSize;
    QPointF _placement;
    qreal _size;
    Gesture _gesture = Gesture::None;
    QPointF _anchor;
    QRectF _start;
    QRectF _dismissed;
};
