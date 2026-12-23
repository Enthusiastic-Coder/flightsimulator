#include "PlaybackPanel.h"

#include <QPainter>
#include <algorithm>
#include <cmath>
#include <cstddef>

namespace
{
using Control = PlaybackPanel::Control;
constexpr qreal panelWidth = 666;
constexpr qreal panelHeight = 82;
constexpr qreal trackLeft = 14;
constexpr qreal trackRight = panelWidth - trackLeft;
constexpr qreal trackY = 43;
const QRectF timeline(0, 33, panelWidth, panelHeight - 33);
const QRectF speedButton(252, 7, 53, 23);

struct Button
{
    Control control;
    QRectF rect;
};
const Button buttons[] = {
    {Control::Start, {8, 7, 32, 23}},
    {Control::Back, {44, 7, 44, 23}},
    {Control::PlayPause, {92, 7, 56, 23}},
    {Control::Forward, {152, 7, 44, 23}},
    {Control::End, {200, 7, 32, 23}},
    {Control::Speed, speedButton},
    {Control::Export, {312, 7, 105, 23}},
    {Control::Exit, {421, 7, 96, 23}},
};

QString timeLabel(double seconds, int decimals)
{
    if (seconds >= 3600000000.0)
        return QString::number(seconds / 3600.0, 'g', 3) + QStringLiteral("h");
    const int unitsPerSecond = decimals == 2 ? 100 : decimals == 1 ? 10 : 1;
    const auto ticks = static_cast<qint64>(seconds * unitsPerSecond + 1e-8);
    const auto whole = ticks / unitsPerSecond;
    const auto hours = whole / 3600;
    const auto minutes = whole / 60 % 60;
    const auto remainder = whole % 60;
    QString label = QStringLiteral("%1:%2").arg(minutes, hours ? 2 : 1, 10, QLatin1Char('0'))
                                           .arg(remainder, 2, 10, QLatin1Char('0'));
    if (hours)
        label.prepend(QString::number(hours) + QLatin1Char(':'));
    if (decimals > 0)
        label += QStringLiteral(".%1").arg(ticks % unitsPerSecond, decimals, 10, QLatin1Char('0'));
    return label;
}

double graduationStep(double duration)
{
    constexpr double steps[] = {0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 15, 30, 60,
                                120, 300, 600, 900, 1800, 3600};
    const double target = duration / 6;
    for (double step : steps)
    {
        if (step >= target)
            return step;
    }
    return std::ceil(target / 3600) * 3600;
}
}

PlaybackPanel::PlaybackPanel(QSizeF viewport, qreal top)
{
    _scale = std::max(0.0, std::min({1.0, (viewport.width() - 16) / panelWidth,
                                   (viewport.height() - top - 8) / panelHeight}));
    const QSizeF size(panelWidth * _scale, panelHeight * _scale);
    _bounds = QRectF(QPointF((viewport.width() - size.width()) / 2, top), size);
}

PlaybackPanel::Control PlaybackPanel::controlAt(QPointF point) const
{
    if (!contains(point) || _scale <= 0.0)
        return Control::None;
    point = (point - _bounds.topLeft()) / _scale;
    if (timeline.contains(point))
        return Control::Timeline;
    for (const auto& button : buttons)
    {
        if (button.rect.contains(point))
            return button.control;
    }
    return Control::None;
}

double PlaybackPanel::fractionAt(QPointF point) const
{
    if (_scale <= 0.0)
        return 0.0;
    const qreal x = (point.x() - _bounds.left()) / _scale;
    return std::clamp((x - trackLeft) / (trackRight - trackLeft), 0.0, 1.0);
}

QPointF PlaybackPanel::speedMenuAnchor() const
{
    return _bounds.topLeft() + speedButton.bottomLeft() * _scale;
}

void PlaybackPanel::paint(QPainter& painter, double elapsed, double duration, bool paused, double speed) const
{
    if (_scale <= 0.0)
        return;

    painter.save();
    painter.translate(_bounds.topLeft());
    painter.scale(_scale, _scale);
    painter.setRenderHint(QPainter::Antialiasing);
    QFont font = painter.font();
    font.setPixelSize(12);
    font.setWeight(QFont::DemiBold);
    painter.setFont(font);

    const QColor text(235, 243, 251);
    const QColor cyan(88, 218, 246);
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(22, 32, 44, 232));
    painter.drawRoundedRect(QRectF(0, 0, panelWidth, panelHeight), 6, 6);

    const QString labels[] = {
        QStringLiteral("|\u2039"), QStringLiteral("\u22125 s"),
        paused ? QStringLiteral("PLAY") : QStringLiteral("PAUSE"),
        QStringLiteral("+5 s"), QStringLiteral("\u203a|"),
        QString::number(speed) + QStringLiteral("\u00d7"),
        QStringLiteral("EXPORT VIDEO"), QStringLiteral("EXIT REPLAY")
    };
    for (std::size_t i = 0; i < sizeof(buttons) / sizeof(buttons[0]); ++i)
    {
        painter.setPen(Qt::NoPen);
        painter.setBrush(buttons[i].control == Control::PlayPause && !paused
            ? QColor(29, 57, 112, 244) : QColor(37, 52, 69, 235));
        painter.drawRoundedRect(buttons[i].rect, 6, 6);
        painter.setPen(text);
        painter.drawText(buttons[i].rect, Qt::AlignCenter, labels[i]);
    }
    const int decimals = duration < 1 ? 2 : duration < 10 ? 1 : 0;
    painter.drawText(QRectF(522, 7, 132, 23), Qt::AlignRight | Qt::AlignVCenter,
                     timeLabel(elapsed, decimals) + QStringLiteral(" / ") + timeLabel(duration, decimals));

    const double fraction = duration > 0 ? std::clamp(elapsed / duration, 0.0, 1.0) : 0.0;
    const qreal playhead = trackLeft + fraction * (trackRight - trackLeft);
    painter.setPen(QPen(QColor(123, 150, 170, 155), 2));
    painter.drawLine(QPointF(trackLeft, trackY), QPointF(trackRight, trackY));
    painter.setPen(QPen(cyan, 2));
    painter.drawLine(QPointF(trackLeft, trackY), QPointF(playhead, trackY));

    font.setPixelSize(10);
    painter.setFont(font);
    const double step = graduationStep(duration);
    const auto drawTick = [&](qreal x, double seconds)
    {
        painter.setPen(QColor(152, 183, 206));
        painter.drawLine(QPointF(x, trackY + 5), QPointF(x, trackY + 11));
        painter.drawText(QRectF(x - 32, trackY + 13, 64, 16), Qt::AlignCenter,
                         timeLabel(seconds, decimals));
    };
    for (int index = 1; index <= 6 && step * index < duration; ++index)
    {
        const double seconds = step * index;
        const qreal x = trackLeft + (seconds / duration) * (trackRight - trackLeft);
        if (x - trackLeft >= 48 && trackRight - x >= 48)
            drawTick(x, seconds);
    }
    painter.setPen(QColor(152, 183, 206));
    painter.drawText(QRectF(trackLeft, trackY + 13, 64, 16), Qt::AlignLeft | Qt::AlignVCenter,
                     timeLabel(0.0, decimals));
    painter.drawText(QRectF(trackRight - 64, trackY + 13, 64, 16), Qt::AlignRight | Qt::AlignVCenter,
                     timeLabel(duration, decimals));

    painter.setPen(QPen(cyan, 1.5));
    painter.drawLine(QPointF(playhead, trackY - 5), QPointF(playhead, trackY + 7));
    painter.setPen(Qt::NoPen);
    painter.setBrush(cyan);
    painter.drawEllipse(QPointF(playhead, trackY), 3.5, 3.5);
    painter.restore();
}
