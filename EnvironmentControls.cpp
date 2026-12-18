#include "stdafx.h"
#include "EnvironmentControls.h"
#include "EnvironmentSky.h"

#include <QAction>
#include <QDateEdit>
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
struct ControlsLayout
{
    explicit ControlsLayout(QSizeF outsideView)
    {
        // The simulator's existing camera buttons begin at 40% of the window.
        const qreal availableWidth = outsideView.width() * 0.4;
        const bool compact = availableWidth < 391;
        scale = std::max(0.01, std::min({1.0, availableWidth / 209, outsideView.height() / (compact ? 117 : 91)}));
        date = compact ? QRectF(8, 34, 193, 23) : QRectF(205, 8, 178, 23);
        timeline = QRectF(8, compact ? 60 : 34, std::min(375.0, availableWidth / scale - 16), 50);
        track = QLineF(timeline.left() + 14, timeline.top() + 19, timeline.right() - 14, timeline.top() + 19);
    }

    qreal scale;
    QRectF date;
    QRectF timeline;
    QLineF track;
};

// Rounded radar badge treatment adapted from Tracker's drawRadarBadge.
void drawBadge(QPainter& painter, const QRectF& rect, const QString& text, bool selected = false)
{
    painter.setPen(Qt::NoPen);
    painter.setBrush(selected ? QColor(29, 57, 112, 244) : QColor(22, 32, 44, 232));
    painter.drawRoundedRect(rect, 6, 6);
    painter.setPen(QColor(235, 243, 251));
    painter.drawText(rect, Qt::AlignCenter, text);
}
}

void EnvironmentControls::paint(QPainter& painter, QSizeF outsideView, const QDateTime& utc) const
{
    painter.save();
    const ControlsLayout layout(outsideView);
    painter.scale(layout.scale, layout.scale);
    painter.setRenderHint(QPainter::Antialiasing);
    QFont font = painter.font();
    font.setPixelSize(12);
    font.setWeight(QFont::DemiBold);
    painter.setFont(font);

    drawBadge(painter, visibility, _visible ? QStringLiteral("HIDE") : QStringLiteral("ENV"));
    if (_visible)
    {
        drawBadge(painter, skyButton, QStringLiteral("SKY"), _preset != QStringLiteral("SkyLive"));
        drawBadge(painter, timeButton, QStringLiteral("TIME"), _timeline);
        drawBadge(painter, liveButton, QStringLiteral("LIVE"), _clock.isLive());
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

bool EnvironmentControls::press(QPointF point, QSizeF outsideView, QWindow& window)
{
    const ControlsLayout layout(outsideView);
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

bool EnvironmentControls::release(QPointF point, QSizeF outsideView)
{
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

QJsonObject EnvironmentControls::save() const
{
    auto state = _clock.save();
    state.insert(QStringLiteral("Sky"), _preset);
    state.insert(QStringLiteral("Visible"), _visible);
    state.insert(QStringLiteral("Timeline"), _timeline);
    return state;
}

void EnvironmentControls::restore(const QJsonObject& state)
{
    _clock.restore(state);
    const auto preset = state.value(QStringLiteral("Sky")).toString();
    if (EnvironmentSky::presets().contains(preset))
        _preset = preset;
    _visible = state.value(QStringLiteral("Visible")).toBool(true);
    _timeline = state.value(QStringLiteral("Timeline")).toBool(false);
}
