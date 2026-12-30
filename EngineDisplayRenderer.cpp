#include "EngineDisplayRenderer.h"
#include "A320EngineModel.h"
#include "CockpitDisplayFont.h"

#include <QPainter>
#include <QtMath>
#include <algorithm>
#include <cmath>

namespace
{
constexpr double designSize = 512;
constexpr double startAngle = 210;
constexpr double sweep = 225;
constexpr double scaleMaximum = A320EngineModel::n2Limit;
constexpr double n1Redline = A320EngineModel::n1Limit;
const QColor white(235, 242, 243);
const QColor green(104, 233, 113);
const QColor cyan(69, 212, 234);
const QColor amber(255, 190, 77);
const QColor red(255, 75, 70);
const QColor dim(75, 94, 101);

double dialAngle(double percent)
{
    return startAngle - sweep * std::clamp(percent, 0.0, scaleMaximum) / scaleMaximum;
}

QPointF dialPoint(const QPointF& center, double radius, double percent)
{
    const double radians = qDegreesToRadians(dialAngle(percent));
    return center + QPointF(radius * std::cos(radians), -radius * std::sin(radians));
}

void label(QPainter& painter, const QRectF& field, const QString& text, int size, const QColor& colour)
{
    painter.setFont(cockpitDisplayFont(size));
    painter.setPen(colour);
    painter.drawText(field, Qt::AlignCenter, text);
}

void digitalValue(QPainter& painter, const QRectF& field, std::optional<int> tenths, double limit)
{
    painter.setPen(QPen(dim, 1.5));
    painter.setBrush(Qt::NoBrush);
    painter.drawRect(field);
    label(painter, field, tenths ? QString::number(*tenths / 10.0, 'f', 1) : QStringLiteral("XX"),
          35, tenths ? (*tenths > limit * 10 ? red : green) : amber);
}

void drawN1(QPainter& painter, const QPointF& center, const EngineDisplayReading* engine, double limit = n1Redline)
{
    constexpr double radius = 90;
    const QRectF arc(center.x() - radius, center.y() - radius, 2 * radius, 2 * radius);
    painter.setPen(QPen(white, 2));
    painter.drawArc(arc, qRound(startAngle * 16), qRound(-sweep * 16));
    for (int tick = 0; tick <= 100; tick += 10)
    {
        const bool major = tick % 20 == 0;
        painter.setPen(QPen(white, major ? 2 : 1));
        painter.drawLine(dialPoint(center, radius, tick), dialPoint(center, major ? 78 : 84, tick));
        if (major && tick != 0)
        {
            const auto position = dialPoint(center, 64, tick);
            label(painter, QRectF(position.x() - 18, position.y() - 10, 36, 20),
                  QString::number(tick), 15, white);
        }
    }
    painter.setPen(QPen(red, 3));
    painter.drawLine(dialPoint(center, radius - 9, limit), dialPoint(center, radius + 2, limit));

    if (engine)
    {
        painter.setPen(QPen(green, 3));
        painter.drawLine(center, dialPoint(center, 87, engine->n1Tenths / 10.0));
        if (engine->commandedN1Tenths)
        {
            const double command = *engine->commandedN1Tenths / 10.0;
            painter.setPen(QPen(cyan, 3));
            const auto tip = dialPoint(center, 94, command);
            const auto back = dialPoint(center, 104, command);
            const QPointF axis = (back - tip) / 10.0;
            const QPointF side(-axis.y() * 4, axis.x() * 4);
            painter.drawLine(tip, back + side);
            painter.drawLine(tip, back - side);
        }
    }

    digitalValue(painter, QRectF(center.x() - 56, center.y() + 23, 112, 49),
                 engine ? std::optional(engine->n1Tenths) : std::nullopt, limit);
}

void drawHighLift(QPainter& painter, const HighLiftDisplayReading& reading)
{
    const char* configurations[] = {"0", "1", "1+F", "2", "3", "FULL"};
    const auto angle = [](int tenths) { return QString::number(tenths / 10.0, 'f', 1); };
    label(painter, QRectF(100, 367, 310, 22),
          QStringLiteral("FLAPS %1").arg(QLatin1String(configurations[std::clamp(reading.configuration, 0, 5)])),
          19, reading.moving ? cyan : green);

    // Small side-on wing profile with separate live slat and flap positions.
    const QPointF nose(194, 411), tail(318, 413);
    painter.setPen(QPen(dim, 2));
    painter.drawLine(nose, QPointF(244, 401));
    painter.drawLine(QPointF(244, 401), tail);
    const auto slat = [&](int n) { return nose + QPointF(-23, n * 0.06); };
    const auto flap = [&](int n) { return tail + QPointF(22, n * 0.045); };
    if (reading.moving)
    {
        painter.setPen(QPen(cyan, 1.4, Qt::DashLine));
        painter.drawLine(nose, slat(reading.targetSlatTenths));
        painter.drawLine(tail, flap(reading.targetFlapTenths));
    }
    painter.setPen(QPen(green, 2.4));
    painter.drawLine(nose, slat(reading.slatTenths));
    painter.drawLine(tail, flap(reading.flapTenths));
    label(painter, QRectF(90, 432, 165, 20), QStringLiteral("S %1\u00b0").arg(angle(reading.slatTenths)), 16, green);
    label(painter, QRectF(257, 432, 165, 20), QStringLiteral("F %1\u00b0").arg(angle(reading.flapTenths)), 16, green);
}

void drawFourEngines(QPainter& painter, const EngineDisplaySet& engines)
{
    const auto& trent = TurbofanDynamics::trent970;
    label(painter, QRectF(0, 16, 512, 35), QStringLiteral("ENG"), 23, white);
    label(painter, QRectF(4, 152, 54, 26), QStringLiteral("N1 %"), 17, white);
    label(painter, QRectF(4, 191, 54, 30), QStringLiteral("N2 %"), 17, white);
    label(painter, QRectF(4, 239, 54, 30), QStringLiteral("N3 %"), 17, white);
    for (int i = 0; i < 4; ++i)
    {
        const int x = 104 + i * 108;
        const auto& reading = engines.values[i];
        const auto* engine = reading.available ? &reading : nullptr;
        label(painter, QRectF(x - 20, 49, 40, 25), QString::number(i + 1), 18, white);
        painter.save();
        painter.translate(x, 130);
        painter.scale(0.51, 0.60);
        drawN1(painter, QPointF(), engine, trent.fan.limit);
        painter.restore();
        const auto coreReading = [&](int y, int rpm, double limit) {
            painter.save();
            painter.translate(x, y);
            painter.scale(0.72, 0.72);
            digitalValue(painter, QRectF(-56, -24, 112, 49), engine ? std::optional(rpm) : std::nullopt, limit);
            painter.restore();
        };
        coreReading(205, reading.n2Tenths, trent.core.limit);
        coreReading(253, reading.n3Tenths, trent.third.limit);
    }
}

void drawPegasus(QPainter& painter, const EngineDisplaySet& engines,
                 const std::optional<HighLiftDisplayReading>& highLift)
{
    const auto& reading = engines.values[0];
    const auto& pegasus = TurbofanDynamics::pegasus408;
    label(painter, QRectF(0, 20, 512, 36), QStringLiteral("PEGASUS"), 23, white);
    label(painter, QRectF(60, 104, 164, 30), QStringLiteral("FAN RPM %"), 20, white);
    label(painter, QRectF(287, 104, 164, 30), QStringLiteral("COMP RPM %"), 20, white);
    digitalValue(painter, QRectF(86, 140, 112, 49),
                 reading.available ? std::optional(reading.n1Tenths) : std::nullopt, pegasus.fan.limit);
    digitalValue(painter, QRectF(313, 140, 112, 49),
                 reading.available ? std::optional(reading.n2Tenths) : std::nullopt, pegasus.core.limit);
    if (reading.commandedN1Tenths)
        label(painter, QRectF(49, 194, 186, 30),
              QStringLiteral("CMD %1%").arg(*reading.commandedN1Tenths / 10.0, 0, 'f', 1), 18, cyan);
    label(painter, QRectF(80, 255, 352, 30),
          reading.available ? QStringLiteral("NOZZLES %1°").arg(engines.nozzleTenths / 10.0, 0, 'f', 1)
                            : QStringLiteral("NOZZLES —"), 24, green);
    if (highLift)
    {
        const char* modes[] = {"CRUISE", "AUTO", "STOL"};
        const auto mode = highLift->configuration < 0 ? QStringLiteral("—")
            : QString::fromLatin1(modes[highLift->configuration]);
        label(painter, QRectF(66, 335, 380, 32),
              QStringLiteral("FLAPS %1   %2°").arg(mode).arg(highLift->flapTenths / 10.0, 0, 'f', 1), 23, green);
    }
    if (!engines.assistance.isEmpty())
        label(painter,QRectF(30,407,452,33),engines.assistance,19,
              engines.assistanceLimited?QColor(251,192,96):cyan);
}

}

void EngineDisplayRenderer::render(QPainter& painter, const QRectF& viewport,
                                   const EngineDisplayParameters& engines,
                                   const std::optional<HighLiftDisplayReading>& highLift)
{
    painter.save();
    painter.setClipRect(viewport, Qt::IntersectClip);
    painter.fillRect(viewport, QColor(5, 10, 13));
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setRenderHint(QPainter::TextAntialiasing);
    painter.translate(viewport.topLeft());
    painter.scale(viewport.width() / designSize, viewport.height() / designSize);
    if (engines && engines->layout!=EngineDisplaySet::Layout::Pegasus && !engines->assistance.isEmpty())
        label(painter,QRectF(5,6,502,34),engines->assistance,17,engines->assistanceLimited?QColor(251,192,96):cyan);
    painter.translate(0, 50);

    if (engines && engines->layout == EngineDisplaySet::Layout::AirbusFour)
    {
        drawFourEngines(painter, *engines);
        if (highLift)
            drawHighLift(painter, *highLift);
        painter.restore();
        return;
    }
    if (engines && engines->layout == EngineDisplaySet::Layout::Pegasus)
    {
        drawPegasus(painter, *engines, highLift);
        painter.restore();
        return;
    }

    label(painter, QRectF(0, 20, 512, 36), QStringLiteral("ENG"), 23, white);
    label(painter, QRectF(224, 130, 64, 30), QStringLiteral("N1"), 23, white);
    label(painter, QRectF(224, 160, 64, 24), QStringLiteral("%"), 18, cyan);
    label(painter, QRectF(224, 309, 64, 29), QStringLiteral("N2"), 23, white);
    label(painter, QRectF(224, 338, 64, 24), QStringLiteral("%"), 18, cyan);

    for (int index = 0; index < 2; ++index)
    {
        const int x = index == 0 ? 124 : 388;
        const auto* engine = engines ? &engines->values[index] : nullptr;
        label(painter, QRectF(x - 25, 50, 50, 29), QString::number(index + 1), 19, white);
        drawN1(painter, QPointF(x, 185), engine);
        digitalValue(painter, QRectF(x - 56, 309, 112, 49),
                     engine ? std::optional(engine->n2Tenths) : std::nullopt, A320EngineModel::n2Limit);
    }

    if (highLift)
        drawHighLift(painter, *highLift);

    painter.restore();
}
