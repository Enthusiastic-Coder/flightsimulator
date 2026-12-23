#pragma once

#include <QRectF>

class QPainter;

class PlaybackPanel
{
public:
    enum class Control { None, Start, Back, PlayPause, Forward, End, Speed, Export, Exit, Timeline };

    PlaybackPanel(QSizeF viewport, qreal top);
    QRectF bounds() const { return _bounds; }
    bool contains(QPointF point) const { return _bounds.contains(point); }
    Control controlAt(QPointF point) const;
    double fractionAt(QPointF point) const;
    QPointF speedMenuAnchor() const;
    void paint(QPainter& painter, double elapsed, double duration, bool paused, double speed) const;

private:
    QRectF _bounds;
    qreal _scale = 0.0;
};
