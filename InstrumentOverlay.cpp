#include "InstrumentOverlay.h"

#include <QPainter>
#include <algorithm>

namespace
{
constexpr qreal titleHeight = 26;
constexpr qreal gripSize = 18;

qreal availableSide(const QRectF& area)
{
    return std::max(0.0, std::min(area.width(), area.height() - titleHeight));
}

QRectF closeRect(const QRectF& panel)
{
    return QRectF(panel.right() - titleHeight, panel.top(), titleHeight, titleHeight);
}

QRectF gripRect(const QRectF& panel)
{
    return QRectF(panel.right() - gripSize, panel.bottom() - gripSize, gripSize, gripSize);
}
}

InstrumentOverlay::InstrumentOverlay(const QString& title, QPointF placement, qreal size)
    : _title(title), _defaultPlacement(placement), _defaultSize(size), _placement(placement), _size(size)
{
}

void InstrumentOverlay::reset()
{
    _placement = _defaultPlacement;
    _size = _defaultSize;
    _gesture = Gesture::None;
    _dismissed = {};
}

QRectF InstrumentOverlay::bounds(const QRectF& area) const
{
    const qreal available = availableSide(area);
    if (available < 90)
        return {};
    const qreal side = std::clamp(_size * available, std::min(130.0, available * 0.85), available * 0.85);
    const QSizeF size(side, side + titleHeight);
    return QRectF(area.topLeft() + QPointF(_placement.x() * (area.width() - size.width()),
                                           _placement.y() * (area.height() - size.height())), size);
}

QRectF InstrumentOverlay::displayRect(const QRectF& area) const
{
    const auto panel = bounds(area);
    return QRectF(panel.left(), panel.top() + titleHeight, panel.width(), panel.width());
}

void InstrumentOverlay::paintChrome(QPainter& painter, const QRectF& area) const
{
    const QRectF panel = bounds(area);
    if (panel.isEmpty())
        return;
    const QColor border(95, 136, 159);
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    painter.fillRect(QRectF(panel.left(), panel.top(), panel.width(), titleHeight), QColor(17, 29, 42));
    painter.setPen(border);
    painter.drawRect(panel.adjusted(0, 0, -1, -1));
    const QRectF close = closeRect(panel);
    painter.fillRect(close.adjusted(2, 2, -2, -2), QColor(33, 53, 73));
    painter.setPen(QColor(235, 244, 251));
    painter.drawText(QRectF(panel.left() + 9, panel.top(), panel.width() - titleHeight - 9, titleHeight),
                     Qt::AlignVCenter | Qt::AlignLeft, _title);
    painter.drawText(close, Qt::AlignCenter, QStringLiteral("×"));
    const QPointF corner = panel.bottomRight() - QPointF(4, 4);
    painter.setPen(border);
    for (qreal length : {5.0, 10.0})
        painter.drawLine(corner - QPointF(length, 0), corner - QPointF(0, length));
    painter.restore();
}

bool InstrumentOverlay::press(QPointF point, const QRectF& area)
{
    const auto panel = bounds(area);
    if (!_visible || !panel.contains(point))
        return false;
    _anchor = point;
    _start = panel;
    if (closeRect(panel).contains(point))
    {
        _gesture = Gesture::Close;
        _visible = false;
        _dismissed = panel;
    }
    else
        _gesture = gripRect(panel).contains(point) ? Gesture::Resize : Gesture::Move;
    return true;
}

bool InstrumentOverlay::move(QPointF point, const QRectF& area)
{
    if (!_dismissed.contains(point))
        _dismissed = {};
    if (_gesture == Gesture::None)
        return false;
    const qreal available = availableSide(area);
    if (_gesture == Gesture::Close || available < 90)
        return true;

    const QPointF delta = point - _anchor;
    QPointF origin = _start.topLeft();
    qreal side = _start.width();
    if (_gesture == Gesture::Resize)
    {
        const qreal minimum = std::min(130.0, available * 0.85);
        side = std::clamp(side + (delta.x() + delta.y()) / 2.0, minimum, available * 0.85);
        _size = side / available;
    }
    else
    {
        origin += delta;
        side = bounds(area).width();
    }
    const qreal horizontal = std::max(1.0, area.width() - side);
    const qreal vertical = std::max(1.0, area.height() - side - titleHeight);
    _placement = QPointF(std::clamp((origin.x() - area.left()) / horizontal, 0.0, 1.0),
                         std::clamp((origin.y() - area.top()) / vertical, 0.0, 1.0));
    return true;
}

bool InstrumentOverlay::release()
{
    const bool handled = _gesture != Gesture::None;
    _gesture = Gesture::None;
    return handled;
}

bool InstrumentOverlay::blocksMouse(QPointF point, const QRectF& area) const
{
    return _gesture != Gesture::None || _dismissed.contains(point) || (_visible && bounds(area).contains(point));
}

QJsonObject InstrumentOverlay::save() const
{
    return {{QStringLiteral("X"), _placement.x()}, {QStringLiteral("Y"), _placement.y()},
            {QStringLiteral("Size"), _size}};
}

void InstrumentOverlay::restore(const QJsonObject& state)
{
    _placement.setX(std::clamp(state.value(QStringLiteral("X")).toDouble(_placement.x()), 0.0, 1.0));
    _placement.setY(std::clamp(state.value(QStringLiteral("Y")).toDouble(_placement.y()), 0.0, 1.0));
    _size = std::clamp(state.value(QStringLiteral("Size")).toDouble(_size), 0.1, 0.85);
}
