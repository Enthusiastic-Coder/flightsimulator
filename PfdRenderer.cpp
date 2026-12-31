#include "PfdRenderer.h"
#include "CockpitDisplayFont.h"

#include <QPainter>
#include <QPainterPath>
#include <QtMath>

#include <algorithm>
#include <array>
#include <cmath>

namespace {
constexpr QColor darkGrayColor{118, 118, 118};
constexpr QColor ilsMagenta{255, 78, 221};
constexpr QColor flightDirectorGreen{100, 245, 100};
constexpr int ilsDotSpacing = 45;

double ilsPixelDeviation(double dots)
{
    return std::clamp(dots, -2.0, 2.0) * ilsDotSpacing;
}

double pitchLadderOffset(double degrees, double radius)
{
    // Preserve the original PFD's scale changes at -10° and +20°.
    // The original OpenGL horizon used a radius of 100 design units.
    const double pixelsPerDegree = 3.2 * radius / 100.0;
    if (degrees < -10.0)
        return pixelsPerDegree * (-10.0 + (degrees + 10.0) * 0.5);
    if (degrees > 20.0)
        return pixelsPerDegree * (20.0 + (degrees - 20.0) * 0.8);
    return pixelsPerDegree * degrees;
}

// The attitude window already clips these bands to a circle. When their
// corners are outside it, filling once and stroking only visible edges avoids
// rasterising a closed, antialiased outline that will mostly be discarded.
void drawAttitudeBand(QPainter& painter, const QRectF& band, double clipCentreY, double clipRadius)
{
    const double radius = clipRadius + 2.0 * painter.pen().widthF();
    const auto nearClip = [radius, clipCentreY](QPointF corner) {
        const double y = corner.y() - clipCentreY;
        return corner.x() * corner.x() + y * y <= radius * radius;
    };
    if (nearClip(band.topLeft()) || nearClip(band.topRight()) ||
        nearClip(band.bottomLeft()) || nearClip(band.bottomRight()))
    {
        painter.drawRect(band);
        return;
    }

    painter.fillRect(band, painter.brush());
    if (std::abs(band.top() - clipCentreY) <= radius)
        painter.drawLine(QLineF(band.topLeft(), band.topRight()));
    if (std::abs(band.bottom() - clipCentreY) <= radius)
        painter.drawLine(QLineF(band.bottomLeft(), band.bottomRight()));
    if (std::abs(band.left()) <= radius)
        painter.drawLine(QLineF(band.topLeft(), band.bottomLeft()));
    if (std::abs(band.right()) <= radius)
        painter.drawLine(QLineF(band.topRight(), band.bottomRight()));
}
}

void FlightDirectorIndication::update(const IlsGuidance& guidance, double bankDegrees, double elapsedSeconds)
{
    const double dt = std::clamp(elapsedSeconds, 0.0, 0.1);
    const auto follow = [dt](std::optional<double>& cue, std::optional<double> demand,
                             double limit, double timeConstant, double maxRate) {
        if (!demand || !std::isfinite(*demand))
        {
            cue.reset();
            return;
        }
        const double target = std::clamp(*demand, -limit, limit);
        const double previous = cue.value_or(0.0);
        const double change = (target - previous) * -std::expm1(-dt / timeConstant);
        cue = previous + std::clamp(change, -maxRate * dt, maxRate * dt);
    };
    const auto bankDemand = guidance.targetBankDegrees
        ? std::optional(*guidance.targetBankDegrees - bankDegrees) : std::nullopt;
    follow(bankCorrectionDegrees, bankDemand, 30.0, 0.30, 28.0);
    follow(pitchCorrectionDegrees, guidance.pitchCorrectionDegrees, 9.0, 0.40, 9.0);
}

bool PfdParameters::operator==(const PfdParameters &other) const noexcept
{
    return bankDegrees == other.bankDegrees
        && pitchDegrees == other.pitchDegrees
        && airspeedKnots == other.airspeedKnots
        && altitudeFeet == other.altitudeFeet
        && headingDegrees == other.headingDegrees
        && verticalSpeedFeetPerMinute == other.verticalSpeedFeetPerMinute
        && accelerationKnotsPerSecond == other.accelerationKnotsPerSecond
        && slipSkidG == other.slipSkidG
        && ils == other.ils
        && flightDirector == other.flightDirector
        && speedEnvelope == other.speedEnvelope
        && modes==other.modes && flightControlNotice == other.flightControlNotice && thrustTargetKnots==other.thrustTargetKnots;
}

void PfdRenderer::render(QPainter &painter, const QRectF &viewport,
                         const PfdParameters &parameters)
{
    if (viewport.isEmpty())
        return;

    painter.save();
    painter.setClipRect(viewport, Qt::IntersectClip);
    painter.fillRect(viewport, Qt::black);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(Qt::black);
    painter.setBrush(Qt::NoBrush);
    painter.setBackgroundMode(Qt::TransparentMode);
    painter.translate(viewport.topLeft());
    painter.scale(viewport.width() / DesignSize, viewport.height() / DesignSize);

    drawAttitudeIndicator(painter, parameters);
    drawFlightDirector(painter, parameters);
    drawFixedWings(painter);
    drawAirspeedTape(painter, parameters);
    drawAltimeterTape(painter, parameters);
    drawScrollingAltimeter(painter, parameters);
    drawVSI(painter, parameters);
    drawIls(painter, parameters.ils);
    drawHeading(painter, parameters);
    drawModesSeparatorLines(painter);
    if (!parameters.modes[0].isEmpty()) {
        static const QFont mode=cockpitDisplayFont(17), small=cockpitDisplayFont(15);
        constexpr int edge[]={0,105,215,330,430,512};
        for (int i=0;i<15;++i) {
            const auto& label=parameters.modes[i];
            if (label.isEmpty()) continue;
            const int c=i%5;
            const QRectF cell(edge[c]+2,2+21*(i/5),edge[c+1]-edge[c]-4,21);
            const bool caution=(i>=10 && !(i==13 && parameters.modes[8]=="ALT ARM")) ||
                label.endsWith("INH") || label.endsWith("DISC");
            painter.setPen(caution ? QColor(255,186,65) : i>=5 ? QColor(94,218,255) :
                label.endsWith("OFF") || label.endsWith("N/A") || label=="MAN" ? QColor(190,199,205) : QColor(97,255,148));
            painter.setFont(i<5 && label.size()<=7 ? mode : small);
            painter.save();
            painter.translate(cell.center());
            const double fit=std::min(1.,cell.width()/std::max(1,painter.fontMetrics().horizontalAdvance(label)));
            painter.scale(fit,1);
            painter.drawText(QRectF(-cell.width()/(2*fit),-10,cell.width()/fit,20),Qt::AlignCenter,label);
            painter.restore();
        }
        painter.restore();
        return;
    }
    using Notice=PfdParameters::FlightControlNotice;
    if (parameters.flightControlNotice!=Notice::None)
    {
        static const QFont modeFont=cockpitDisplayFont(12);
        painter.setFont(modeFont);
        const auto mode=parameters.flightControlNotice;
        const bool warning=mode==Notice::Margin || mode==Notice::Unload || mode==Notice::Alpha || mode==Notice::Overspeed || mode==Notice::Limited;
        painter.setPen(warning ? QColor(255,190,80) : QColor(98,217,233));
        const QString label=mode==Notice::Direct ? QStringLiteral("DIRECT") :
            mode==Notice::Limited ? QStringLiteral("NORMAL / SURFACE CONTROL") :
            mode==Notice::Margin ? QStringLiteral("NORMAL / SPD FLOOR") :
            mode==Notice::Unload ? QStringLiteral("NORMAL / ENERGY LIMIT") :
            mode==Notice::Alpha ? QStringLiteral("NORMAL / ALPHA LIMIT") :
            mode==Notice::Overspeed ? QStringLiteral("NORMAL / OVERSPEED") :
            mode==Notice::AlphaAvailable ? QStringLiteral("NORMAL / ALPHA AVAIL") : QStringLiteral("NORMAL");
        painter.drawText(QRectF(0,6,DesignSize,18),Qt::AlignHCenter|Qt::AlignVCenter,label);
    }
    painter.restore();
}

void PfdRenderer::drawInnerBankAngleMarkers(QPainter &painter, QRect boundingRect, double slipSkidG)
{
    QPen pen(Qt::yellow);
    pen.setWidth(2);

    painter.setPen(pen);

    // Calculate positions for markers and text
    const int centerX = boundingRect.center().x();
    const int centerY = boundingRect.center().y();
    const int radius = boundingRect.width() / 2;

    {
        QPolygon poly;
        poly << QPoint(centerX, centerY-radius+2);
        poly << QPoint(centerX+10, centerY-radius+2+14);
        poly << QPoint(centerX-10, centerY-radius+2+14);

        painter.drawPolygon(poly);
    }

    {
        const int offSet = qRound(std::clamp(slipSkidG, -0.3, 0.3) * (24.0 / 0.3));
        QPolygon poly;
        poly << QPoint(centerX-12+offSet, centerY-radius+2+18);
        poly << QPoint(centerX+12+offSet, centerY-radius+2+18);
        poly << QPoint(centerX+17+offSet, centerY-radius+2+26);
        poly << QPoint(centerX-17+offSet, centerY-radius+2+26);

        painter.drawPolygon(poly);
    }
}

void PfdRenderer::drawBankAngleMarkers(QPainter &painter)
{
    static const QRect bounds(-horiz_radius, -horiz_radius, horiz_radius * 2, horiz_radius * 2);
    static const auto markers = [] {
        constexpr std::array angles{-64, -62, -45, -30, -20, -10, 10, 20, 30, 45, 62, 64};
        const QPoint center = bounds.center();
        const auto point = [center](int radius, int angle) {
            const double radians = qDegreesToRadians(static_cast<double>(angle));
            return QPoint(center.x() - radius * qSin(radians),
                          center.y() - radius * qCos(radians));
        };

        std::array<QPolygon, angles.size() + 1> polygons;
        for (size_t i = 0; i < angles.size(); ++i)
        {
            const int angle = angles[i];
            const int magnitude = std::abs(angle);
            auto &polygon = polygons[i];

            if (magnitude > 30)
            {
                const int inner = magnitude > 60 ? -7 : 0;
                const int outer = magnitude > 60 ? 3 : 12;
                polygon << point(horiz_radius + inner, angle)
                        << point(horiz_radius + outer, angle);
            }
            else
            {
                const int outer = horiz_radius + (magnitude == 30 ? 12 : 6);
                polygon << point(horiz_radius, angle - 1)
                        << point(outer, angle - 1)
                        << point(outer, angle + 1)
                        << point(horiz_radius, angle + 1);
            }
        }

        polygons.back() << point(horiz_radius, 0)
                        << point(horiz_radius + 12, 3)
                        << point(horiz_radius + 12, -3);
        return polygons;
    }();

    painter.setPen(QPen(Qt::white, 2));
    painter.drawArc(bounds, 60 * 16, 60 * 16);
    for (size_t i = 0; i + 1 < markers.size(); ++i)
        painter.drawPolygon(markers[i]);

    painter.setPen(QPen(Qt::yellow, 2));
    painter.drawPolygon(markers.back());
}

void PfdRenderer::drawAttitudeIndicator(QPainter &painter, const PfdParameters &parameters)
{
    const double pitch = parameters.pitchDegrees;
    const double roll = parameters.bankDegrees;

    painter.save();
    painter.translate(horizCenterX, horizCenterY);

    static const QPainterPath path = [] {
        QPainterPath circle;
        circle.addEllipse(-horiz_radius, -horiz_radius, horiz_radius * 2, horiz_radius * 2);
        return circle;
    }();

    painter.setClipPath(path, Qt::IntersectClip);

    painter.rotate(-roll);

    const double pitchOffset = pitchLadderOffset(pitch, horiz_radius);
    painter.translate(0, pitchOffset);

    const double fieldHeight = horiz_radius + std::abs(pitchOffset);
    painter.setBrush(QBrush(QColor(66, 177, 242))); // Sky blue color
    drawAttitudeBand(painter, QRectF(-horiz_radius, -fieldHeight, horiz_radius * 2, fieldHeight),
                     -pitchOffset, horiz_radius);

    painter.setBrush(QBrush(QColor(110, 62, 56))); // Brown color
    drawAttitudeBand(painter, QRectF(-horiz_radius, 0, horiz_radius * 2, fieldHeight),
                     -pitchOffset, horiz_radius);

    painter.setPen(QPen(Qt::white, 3));
    painter.drawLine(-horiz_radius, 0, horiz_radius, 0);

    painter.setPen(QPen(Qt::white, 2));

    const QFontMetrics fm = painter.fontMetrics();
    const int labelMargin = std::max(fm.ascent(), fm.descent()) + 6;

    constexpr std::array marksInTenthsOfDegree{
        -900, -700, -500, -300, -200, -150, -100, -75, -50, -25,
        25, 50, 75, 100, 125, 150, 175, 200, 225, 250, 275, 300, 500, 700, 900
    };
    for (int tenths : marksInTenthsOfDegree)
    {
        const int magnitude = std::abs(tenths);
        const double y = -pitchLadderOffset(tenths / 10.0, horiz_radius);
        if (std::abs(y + pitchOffset) > horiz_radius + labelMargin)
            continue;

        if (tenths % 100 == 0)
        {
            const QString txt = QString::number(magnitude / 10);
            const int adv = fm.horizontalAdvance(txt);

            painter.drawLine(QPointF(-30, y), QPointF(30, y));
            painter.drawText(QPointF(-46 - adv, y + 5), txt);
            painter.drawText(QPointF(46, y + 5), txt);
        }
        else
        {
            const int halfWidth = tenths % 50 == 0 ? 15 : 8;
            painter.drawLine(QPointF(-halfWidth, y), QPointF(halfWidth, y));
        }
    }

    painter.translate(0, -pitchOffset);

    painter.setBrush(QBrush(QColor(110, 62, 56))); // Brown color

    double yPixel = parameters.altitudeFeet > 100 ? 100 : parameters.altitudeFeet;
    yPixel = std::max(pitchOffset,yPixel);
    int yHeight = parameters.altitudeFeet > 100 ? 50 : 150-parameters.altitudeFeet;

    drawAttitudeBand(painter, QRectF(-200, static_cast<int>(yPixel), 400, yHeight), 0, horiz_radius);

    painter.setPen(QPen(Qt::yellow, 2));

    painter.setBrush(QBrush(QColor(66, 177, 242))); // Sky blue color
    drawAttitudeBand(painter, QRectF(-200, -200, 400, 100), 0, horiz_radius);

    drawInnerBankAngleMarkers(painter, QRect(-horiz_radius, -horiz_radius, horiz_radius*2, horiz_radius*2),
                              parameters.slipSkidG);

    if(parameters.altitudeFeet < 2500)
    {

        int altRounded = static_cast<int>(parameters.altitudeFeet);
        altRounded -= altRounded%10;

        static const QFont font("Verdana", 18);
        painter.setFont(font);
        QString altStr = QString::number(altRounded);
        int widthOfText = painter.fontMetrics().horizontalAdvance(altStr);

        painter.drawText(-widthOfText/2, horiz_radius-10, altStr);
    }

    painter.restore();

    painter.fillRect(-horiz_radius+horizCenterX, -66 + horizCenterY, 18, 122+20, Qt::black);
    painter.fillRect(horiz_radius-18+horizCenterX, -66 + horizCenterY, 18, 122+20, Qt::black);

    painter.save();
    painter.translate(horizCenterX, horizCenterY);

    drawBankAngleMarkers(painter);

    painter.restore();


}

void PfdRenderer::drawFixedWings(QPainter &painter)
{
    painter.save();

    painter.translate(horizCenterX, horizCenterY);

    QPen yellowPen{Qt::yellow};

    yellowPen.setWidth(1);

    painter.setPen(yellowPen);  // White color and 3-pixel wide lines

    painter.setBrush(Qt::black);
    painter.drawRect(-5, -5, 10, 10);

    const int h = 4;

    static const QPolygon polygon{{-62, -h}, {-111, -h}, {-111, h}, {-71, h},
                                  {-71, 20}, {-62, 20}, {-62, -h}};

    painter.drawPolygon(polygon);

    painter.scale(-1,1);
    painter.drawPolygon(polygon);

    painter.restore();
}

void PfdRenderer::drawFlightDirector(QPainter &painter, const PfdParameters &parameters)
{
    const auto& director = parameters.flightDirector;
    if (!director.bankCorrectionDegrees && !director.pitchCorrectionDegrees)
        return;

    painter.save();
    painter.translate(horizCenterX, horizCenterY);
    static const QPainterPath attitudeField = [] {
        QPainterPath path;
        path.addEllipse(QPointF(0, 0), horiz_radius - 18, horiz_radius - 18);
        // Leave the fixed aircraft reference clear as the bars pass through centre.
        path.addRect(QRectF(-10, -10, 20, 20));
        return path;
    }();
    painter.setClipPath(attitudeField, Qt::IntersectClip);

    const auto drawBar = [&](const QLineF& line) {
        painter.setPen(QPen(Qt::black, 4, Qt::SolidLine, Qt::FlatCap));
        painter.drawLine(line);
        painter.setPen(QPen(flightDirectorGreen, 2.5, Qt::SolidLine, Qt::FlatCap));
        painter.drawLine(line);
    };
    constexpr double halfLength = 62;
    if (director.bankCorrectionDegrees)
    {
        const double x = *director.bankCorrectionDegrees * 3.0;
        drawBar(QLineF(x, -halfLength, x, halfLength));
    }
    if (director.pitchCorrectionDegrees)
    {
        const double y = -*director.pitchCorrectionDegrees * 10.0;
        drawBar(QLineF(-halfLength, y, halfLength, y));
    }
    painter.restore();
}

void PfdRenderer::drawIls(QPainter &painter, const IlsGuidance &guidance)
{
    const int runwayIndex = static_cast<int>(guidance.runway);
    if (runwayIndex <= 0 || runwayIndex >= static_cast<int>(IlsRunway::Count))
        return;

    static constexpr std::array<const char*, static_cast<int>(IlsRunway::Count)> runwayLabels{"", "27R", "27L", "09L", "09R", "27", "09"};
    const QPointF localizer(horizCenterX, horizCenterY + horiz_radius + 23);
    const QPointF glideSlope(horizCenterX + horiz_radius - 7, horizCenterY);
    painter.save();
    painter.setBrush(Qt::NoBrush);
    painter.setPen(QPen(Qt::white, 1.5));
    for (int dot : {-2, -1, 1, 2})
    {
        const int offset = dot * ilsDotSpacing;
        painter.drawEllipse(localizer + QPointF(offset, 0), 3, 3);
        painter.drawEllipse(glideSlope + QPointF(0, offset), 3, 3);
    }
    painter.setPen(QPen(Qt::yellow, 3));
    painter.drawLine(localizer - QPointF(0, 9), localizer + QPointF(0, 9));
    painter.drawLine(glideSlope - QPointF(9, 0), glideSlope + QPointF(9, 0));

    const auto drawDiamond = [&](const QPointF& point, bool horizontal) {
        const double x = horizontal ? 5 : 8;
        const double y = horizontal ? 8 : 5;
        QPolygonF diamond;
        diamond << point - QPointF(x, 0) << point - QPointF(0, y)
                << point + QPointF(x, 0) << point + QPointF(0, y);
        painter.setPen(QPen(ilsMagenta, 2.5));
        painter.setBrush(Qt::black);
        painter.drawPolygon(diamond);
    };
    if (guidance.localizerDots)
        drawDiamond(localizer + QPointF(ilsPixelDeviation(*guidance.localizerDots), 0), true);
    if (guidance.glideSlopeDots)
        drawDiamond(glideSlope - QPointF(0, ilsPixelDeviation(*guidance.glideSlopeDots)), false);

    static const QFont runwayFont = cockpitDisplayFont(17);
    painter.setFont(runwayFont);
    painter.setPen(ilsMagenta);
    painter.drawText(QRectF(10, 414, 100, 25), Qt::AlignLeft | Qt::AlignVCenter,
                     (isGibraltarIls(guidance.runway) ? QStringLiteral("S-ILS %1") : QStringLiteral("ILS %1")).arg(QLatin1String(runwayLabels[runwayIndex])));
    if (guidance.thresholdDistanceTenthsNm)
    {
        static const QFont distanceFont = cockpitDisplayFont(14);
        painter.setFont(distanceFont);
        painter.drawText(QRectF(10, 438, 100, 19), Qt::AlignLeft | Qt::AlignVCenter,
                         QStringLiteral("%1 NM").arg(*guidance.thresholdDistanceTenthsNm / 10.0, 0, 'f', 1));
    }
    if (!guidance.localizerDots && !guidance.glideSlopeDots)
    {
        static const QFont noSignalFont = cockpitDisplayFont(12);
        painter.setFont(noSignalFont);
        painter.setPen(Qt::white);
        painter.drawText(QRectF(10, 456, 100, 18), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("NO SIGNAL"));
    }
    painter.restore();
}

void PfdRenderer::drawModesSeparatorLines(QPainter &painter)
{
    painter.save();

    painter.setPen(darkGrayColor);
    painter.drawLine(105, 2, 105, 70);
    painter.drawLine(215, 2, 215, 70);
    painter.drawLine(330, 2, 330, 70);
    painter.drawLine(430, 2, 430, 70);

    painter.restore();
}

void PfdRenderer::drawAirspeedTape(QPainter &painter, const PfdParameters &parameters)
{
    const int width = 55;
    const int height = horiz_radius*2;

    const float pixelsPerKnot = height/80;

    painter.save();

    painter.translate(5,horizCenterY);

    painter.setPen(QColor(118, 118, 118));
    painter.setBrush(QBrush(QColor(118, 118, 118))); // Dark background color
    painter.drawRect(0, -horiz_radius, width, horiz_radius*2);

    painter.setPen(Qt::white);
    painter.drawLine(0,-horiz_radius, width+15, -horiz_radius);
    painter.drawLine(0,horiz_radius, width+15, horiz_radius);
    painter.drawLine(width,-horiz_radius, width, horiz_radius);

    const double tapeCentre = std::max(30.0, parameters.airspeedKnots);
    const auto speedY = [&](double speed) { return (tapeCentre - speed) * pixelsPerKnot; };
    if (parameters.thrustTargetKnots>0)
    {
        const auto y=speedY(parameters.thrustTargetKnots);
        if (std::abs(y)<horiz_radius-6)
        {
            painter.setPen(QPen(QColor(55,235,255),2));
            painter.drawLine(QPointF(width-17,y-6),QPointF(width-3,y));
            painter.drawLine(QPointF(width-17,y+6),QPointF(width-3,y));
        }
    }
    if (parameters.speedEnvelope)
    {
        const auto& envelope = *parameters.speedEnvelope;
        constexpr QColor green(100, 245, 100), amber(255, 187, 62), red(255, 48, 48);
        static const QFont markerFont = cockpitDisplayFont(17);
        static const QFont advisoryFont = cockpitDisplayFont(12);
        painter.save();
        if (envelope.alphaAdvisory)
        {
            painter.setFont(advisoryFont);
            painter.setPen(amber);
            painter.drawText(QPointF(0, -horiz_radius - 5), QStringLiteral("ALPHA ADV"));
        }
        painter.setClipRect(0, -horiz_radius, width + 15, height, Qt::IntersectClip);
        const auto stripe = [&](double first, double last, QColor colour, bool striped) {
            const double top = std::max(first, -double(horiz_radius));
            const double bottom = std::min(last, double(horiz_radius));
            if (top >= bottom)
                return;
            painter.fillRect(QRectF(width + 1, top, 8, bottom - top), colour);
            if (striped)
            {
                constexpr double period = 12.0;
                for (double y = first + std::floor((top - first) / period) * period; y < bottom; y += period)
                {
                    const double blackTop = std::max(y + period / 2, top);
                    const double blackBottom = std::min(y + period, bottom);
                    if (blackTop < blackBottom)
                        painter.fillRect(QRectF(width + 1, blackTop, 8, blackBottom - blackTop), Qt::black);
                }
            }
        };
        if (envelope.maximumKnots)
        {
            const double end = speedY(*envelope.maximumKnots);
            const double first = end + 6.0 - std::ceil(std::max(0.0, end + horiz_radius + 6.0) / 12.0) * 12.0;
            stripe(first, end, red, true);
        }
        if (envelope.lowestKnots)
        {
            const double y = speedY(*envelope.lowestKnots);
            const double top = std::max(y, -double(horiz_radius));
            const double bottom = envelope.alphaProtKnots
                ? std::min(double(horiz_radius), speedY(*envelope.alphaProtKnots)) : horiz_radius;
            if (top < bottom)
                painter.fillRect(QRectF(width + 3, top, 3, bottom - top), amber);
            else if (y >= -horiz_radius && y <= horiz_radius)
                painter.fillRect(QRectF(width - 3, y, 4, 2), amber);
        }
        if (envelope.alphaProtKnots && envelope.alphaMaxKnots)
        {
            const double prot = speedY(*envelope.alphaProtKnots);
            const double max = speedY(*envelope.alphaMaxKnots);
            stripe(prot, max, amber, true);
            stripe(max, horiz_radius, red, false);
        }
        if (envelope.nextFlapKnots)
        {
            const double y = speedY(*envelope.nextFlapKnots);
            painter.setPen(QPen(amber, 1.7));
            painter.drawLine(QPointF(width + 2, y - 2), QPointF(width + 13, y - 2));
            painter.drawLine(QPointF(width + 2, y + 2), QPointF(width + 13, y + 2));
        }
        if (envelope.manoeuvreKnots)
        {
            const double y = speedY(*envelope.manoeuvreKnots);
            painter.setPen(QPen(green, 1.7));
            if (envelope.manoeuvre == SpeedTapeEnvelope::Manoeuvre::GreenDot)
                painter.drawEllipse(QPointF(width + 7, y), 4, 4);
            else
            {
                painter.setFont(markerFont);
                painter.drawText(QPointF(width + 3, y + 5), envelope.manoeuvre == SpeedTapeEnvelope::Manoeuvre::Slat
                    ? QStringLiteral("S") : QStringLiteral("F"));
            }
        }
        painter.restore();
    }

    {
        QPen yellowPen(Qt::yellow);
        yellowPen.setWidth(3);
        painter.setPen(yellowPen);
        painter.drawLine(-5,0, 0, 0);

        painter.setPen(Qt::black);
        painter.setBrush(Qt::yellow);

        QPolygon polygon;
        polygon << QPoint( width-15,  -2)
                << QPoint( width+5, -2)
                << QPoint( width+15, -7)

                << QPoint( width+15, 7)
                << QPoint( width+5, 2)
                << QPoint( width-15,  2);

        painter.drawPolygon(polygon);
    }



    painter.setPen(Qt::white);

    painter.setClipRect(0, -horiz_radius, width + 15, horiz_radius * 2, Qt::IntersectClip);

    int spd = std::max(30.0,parameters.airspeedKnots) - height / pixelsPerKnot;

    const int diffY = ((int)(spd)%20);
    spd -= diffY;

    static const QFont f("Verdana", 14);
    painter.setFont(f);
    const auto metrics = painter.fontMetrics();
    const int labelMargin = std::max(metrics.ascent(), metrics.descent()) + 6;

    for(int y=height; y >=-height; y -= 10*pixelsPerKnot)
    {
        const double yLevel = parameters.speedEnvelope ? speedY(spd) : y + diffY * pixelsPerKnot;
        if (spd >= 35 && std::abs(yLevel) <= horiz_radius + labelMargin)
        {
            if(spd%20==0)
            {
                QString  spdStr = QString("%1").arg(spd,3,10, QChar('0'));
                painter.drawText(QPointF(0, yLevel + 5), spdStr);
                painter.drawLine(QPointF(width - 10, yLevel), QPointF(width, yLevel));
            }
            else
            {
                painter.drawLine(QPointF(width - 5, yLevel), QPointF(width, yLevel));
            }
        }

        spd+=10;
    }

    if(std::abs(parameters.accelerationKnotsPerSecond) >0.1 && parameters.airspeedKnots > 30)
    {
        QPen yellowPen(Qt::yellow);
        yellowPen.setWidth(2);
        painter.setPen(yellowPen);

        const int offset = parameters.accelerationKnotsPerSecond> 0? -2 : 2;
        const int accOffset = parameters.accelerationKnotsPerSecond*pixelsPerKnot*10;

        painter.drawLine(width-10, offset, width - 10, offset - accOffset);
        painter.drawLine(width-10, offset - accOffset, width-14, -offset- accOffset);
        painter.drawLine(width-10, offset - accOffset, width-6, -offset- accOffset);
    }

    painter.restore();

}

void PfdRenderer::drawAltimeterTape(QPainter &painter, const PfdParameters &parameters)
{
    painter.save();

    painter.translate(370,horizCenterY);

    painter.setPen(Qt::black);

    const int width = 60;
    const int height = horiz_radius*2;

    const float pixelsPerAlt = height/1000.0f;

    painter.setPen(Qt::black);
    painter.setBrush(QBrush(darkGrayColor)); // Dark background color
    painter.drawRect(5, -horiz_radius, width-10, horiz_radius*2);
    painter.setPen(Qt::white);
    painter.drawLine(5,-horiz_radius, width+15, -horiz_radius);
    painter.drawLine(5,horiz_radius, width+15, horiz_radius);
    painter.drawLine(width-5, -horiz_radius, width-5, horiz_radius);

    painter.setClipRect(0, -horiz_radius, width + 15, horiz_radius * 2, Qt::IntersectClip);


    int alt = parameters.altitudeFeet - height / pixelsPerAlt;

    const int diffY = ((int)(alt)%100);
    alt -= diffY;

    static const QFont f("Verdana", 14);
    painter.setFont(f);
    const auto metrics = painter.fontMetrics();
    const int labelMargin = std::max(metrics.ascent(), metrics.descent()) + 6;

    for(int y=height; y >=-height; y -= 100*pixelsPerAlt)
    {
        const int yLevel = y + diffY * pixelsPerAlt;
        if (alt >= 0 && std::abs(yLevel) <= horiz_radius + labelMargin)
        {
            if(alt%500==0)
            {
                QString  altStr = QString("%1").arg(alt/100,3,10, QChar('0'));
                painter.drawText(5, yLevel+5, altStr);
                painter.drawLine(width-15, yLevel, width-5, yLevel);

                painter.drawLine(0, yLevel-4, 4, yLevel);
                painter.drawLine(0, yLevel+4, 4, yLevel);
            }
            else
            {
                painter.drawLine(width - 10, yLevel, width - 5, yLevel);
            }
        }

        alt+=100;
    }

    painter.restore();
}

void PfdRenderer::drawScrollingAltimeter(QPainter &painter, const PfdParameters &parameters)
{
    painter.save();

    painter.translate(370,horizCenterY);

    static const QPolygon poly{{5, -15}, {55, -15}, {55, -20}, {85, -20},
                               {85, 20}, {55, 20}, {55, 15}, {5, 15}};

    painter.setBrush(Qt::black);
    painter.setPen(Qt::yellow);
    painter.drawPolygon(poly);

    painter.setPen(Qt::black);
    painter.drawLine(5, -15, 5, 15);

    static const QPainterPath path = [] {
        QPainterPath clip;
        clip.addPolygon(poly);
        return clip;
    }();
    painter.setClipPath(path, Qt::IntersectClip);

    painter.setPen(Qt::green);

    int hundredAlt = static_cast<int>(parameters.altitudeFeet);

    hundredAlt = hundredAlt - hundredAlt/100 * 100;

    {
        static const QFont f("Verdana", 18);
        painter.setFont(f);

        const auto metrics = painter.fontMetrics();
        const int height = metrics.height();
        const int width = metrics.horizontalAdvance(QChar('0'));

        QString strAlt = QString("%1").arg(int(parameters.altitudeFeet)/100, 3, 10, QChar(' '));

        bool doScroll{false};
        float perc = 0.0f;

        if( hundredAlt>=80)
        {
            perc = (hundredAlt-80)/20.0f;
            doScroll = true;
        }

        for(int i=2; i >= 0; --i)
        {
            int yPos = 8;

            const QChar currentDigit = strAlt[i];

            if( doScroll )
            {
                char digit = currentDigit == ' ' ? 0 : currentDigit.toLatin1() - '0';
                doScroll &= digit==9;

                yPos = height*perc+8;
                digit++;
                if( digit > 9)
                    digit = 0;

                painter.drawText(8+i*width, yPos-height, QChar(digit+'0'));
            }

            painter.drawText(8+i*width, yPos, currentDigit);
        }
    }

    {
        static const QFont f("Verdana", 8);
        painter.setFont(f);

        const int height = painter.fontMetrics().height();

        const int diffAlt = int(parameters.altitudeFeet) %20;

        const int heightOffset = diffAlt/20.0 * height;

        const int xOffset = 62;

        const int hundredAltNearest20 = hundredAlt - hundredAlt%20;

        for(int line=-2; line <= 2; line++)
        {
            const int finalyOffset = 4+height*line + heightOffset;

            int finalAlt = hundredAltNearest20 - 20*line;
            if( finalAlt < 0)
                finalAlt +=100;
            if( finalAlt >=100)
                finalAlt -=100;

            painter.drawText(xOffset, finalyOffset, QString("%1").arg(finalAlt, 2, 10, QChar('0')));
        }
    }

    painter.restore();
}

void PfdRenderer::drawVSI(QPainter &painter, const PfdParameters &parameters)
{
    painter.save();

    painter.translate(475,260);

    static const QPolygon poly{{0, 160}, {0, -160}, {15, -160},
                               {30, -110}, {30, 110}, {15, 160}};
    static const QPainterPath path = [] {
        QPainterPath clip;
        clip.addPolygon(poly);
        return clip;
    }();

    painter.save();
    painter.setClipPath(path, Qt::IntersectClip);

    painter.setBrush(darkGrayColor);
    painter.drawPolygon(poly);

    QPen yellowPen(Qt::yellow);
    yellowPen.setWidth(5);
    painter.setPen(yellowPen);
    painter.drawLine(0, 0, 15, 0);

    QPen whitePen(Qt::white);
    whitePen.setWidth(2);
    painter.setPen(whitePen);

    constexpr std::array pixPerVals{85 / 1000.0f, 35 / 1000.0f, 30 / 4000.0f};

    painter.drawLine(10, -1000*pixPerVals[0]-1000*pixPerVals[1] - 2000*pixPerVals[2], 15, -1000*pixPerVals[0]-1000*pixPerVals[1]- 2000*pixPerVals[2]);
    painter.drawLine(10, -1000*pixPerVals[0]-500*pixPerVals[1], 15, -1000*pixPerVals[0]-500*pixPerVals[1]);
    painter.drawLine(10, -500*pixPerVals[0], 15, -500*pixPerVals[0]);

    painter.drawLine(10, 500*pixPerVals[0], 15, 500*pixPerVals[0]);
    painter.drawLine(10, 1000*pixPerVals[0] + 500*pixPerVals[1], 15, 1000*pixPerVals[0] +500*pixPerVals[1]);
    painter.drawLine(10, 1000*pixPerVals[0]+ 1000*pixPerVals[1] + 2000*pixPerVals[2], 15, 1000*pixPerVals[0]+1000*pixPerVals[1]+ 2000*pixPerVals[2]);


    whitePen.setWidth(4);
    painter.setPen(whitePen);

    float hDiv = painter.fontMetrics().height()/4.0f;

    painter.drawLine(10, -1000*pixPerVals[0]-1000*pixPerVals[1]-4000*pixPerVals[2], 15, -1000*pixPerVals[0]-1000*pixPerVals[1] -4000*pixPerVals[2]);
    painter.drawText(0, -1000*pixPerVals[0]-1000*pixPerVals[1]-4000*pixPerVals[2] + hDiv, "6");

    painter.drawLine(10, -1000*pixPerVals[0]-1000*pixPerVals[1], 15, -1000*pixPerVals[0]-1000*pixPerVals[1] );
    painter.drawText(0, -1000*pixPerVals[0]-1000*pixPerVals[1] + hDiv , "2");

    painter.drawLine(10, -1000*pixPerVals[0], 15, -1000*pixPerVals[0] );
    painter.drawText(0, -1000*pixPerVals[0] + hDiv, "1");

    painter.drawLine(10, 1000*pixPerVals[0], 15, 1000*pixPerVals[0] );
    painter.drawText(0, 1000*pixPerVals[0]+ hDiv, "1");

    painter.drawLine(10, 1000*pixPerVals[0] + 1000*pixPerVals[1], 15, 1000*pixPerVals[0] + 1000*pixPerVals[1] );
    painter.drawText(0, 1000*pixPerVals[0] + 1000*pixPerVals[1]+ hDiv, "2");

    painter.drawLine(10, 1000*pixPerVals[0]+1000*pixPerVals[1]+4000*pixPerVals[2], 15, 1000*pixPerVals[0]+1000*pixPerVals[1] +4000*pixPerVals[2]);
    painter.drawText(0, 1000*pixPerVals[0]+1000*pixPerVals[1]+4000*pixPerVals[2]+ hDiv, "6");

    painter.restore();

    QPen penColor(QColor{92,246,0});
    penColor.setWidth(4);
    painter.setPen(penColor);

    float Vsi = std::abs(parameters.verticalSpeedFeetPerMinute);

    int yValue = std::min(Vsi, 1000.0f) * pixPerVals[0];

    if(Vsi> 1000)
    {
        Vsi-=1000;
        yValue += std::min(Vsi, 1000.f) * pixPerVals[1];


        if(Vsi > 1000)
        {
            Vsi -= 1000;
            yValue += Vsi * pixPerVals[2];
        }
    }

    yValue =parameters.verticalSpeedFeetPerMinute>0? -yValue:yValue;

    painter.drawLine(15, yValue, 50,0);

    painter.setBackground(Qt::black);
    painter.setBackgroundMode(Qt::OpaqueMode);

    if(std::abs( parameters.verticalSpeedFeetPerMinute) > 100)
    {
        static const QFont f("Verdana", 10);
        painter.setFont(f);
        painter.drawText(15, yValue+hDiv*4, QString("%1").arg(static_cast<int>(std::abs(parameters.verticalSpeedFeetPerMinute)/100), 2, 10, QChar{'0'}));
    }

    painter.restore();
}

void PfdRenderer::drawHeading(QPainter &painter, const PfdParameters &parameters)
{
    painter.save();

    painter.translate(horizCenterX,horizCenterY+210);

    const int width = 240;
    const int height = 35;

    painter.fillRect(QRect{-width/2,0, width,height-5}, darkGrayColor);

    {
        QPolygon poly;
        poly << QPoint(-width/2, height-5);
        poly << QPoint(-width/2,0);
        poly << QPoint(width/2, 0);
        poly << QPoint(width/2, height-5);


        painter.setPen(Qt::white);
        painter.drawPolyline(poly);
    }

    painter.save();
    painter.setClipRect(-width / 2, 0, width, height, Qt::IntersectClip);

    float pixelsPerHdg = width/50.0f;

    int diffHdg = static_cast<int>(parameters.headingDegrees) % 10;

    int centerHdg = static_cast<int>(parameters.headingDegrees) - diffHdg;

    static const QFont f("Verdana", 12);
    painter.setFont(f);

    for(int hdg = centerHdg-30; hdg <= centerHdg+30; hdg += 5)
    {
        const int xPos =  -(parameters.headingDegrees-hdg) * pixelsPerHdg;

        if( hdg % 10 == 0)
        {
            painter.drawLine(xPos, 0, xPos, 10);

            int hdgDisplay =static_cast<int>(hdg/10.0);
            if( hdgDisplay <0)
                hdgDisplay+=36;
            if( hdgDisplay>35)
                hdgDisplay-=36;

            QString strHeading = QString("%1").arg(hdgDisplay);

            painter.drawText(xPos-5, 25, strHeading);
        }
        else
        {
            painter.drawLine(xPos, 0, xPos, 5);
        }
    }

    painter.restore();
    QPen yellowPen(Qt::yellow);
    yellowPen.setWidth(5);
    painter.setPen(yellowPen);
    painter.drawLine(0,-15,0,5);


    painter.restore();
}
