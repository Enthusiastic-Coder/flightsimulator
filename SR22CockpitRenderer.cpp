#include "SR22CockpitRenderer.h"
#include "CockpitDisplayFont.h"
#include "SR22Reference.h"

#include <QPainter>
#include <QPolygonF>
#include <QString>
#include <algorithm>
#include <cmath>

namespace
{
const QColor background(12, 19, 24), screen(5, 13, 18), border(60, 78, 87);
const QColor white(236, 244, 249), muted(148, 173, 185), cyan(109, 221, 244);
const QColor green(111, 231, 145), amber(255, 193, 91), magenta(238, 133, 241);
constexpr double pi = SR22Reference::pi;

void label(QPainter& p, const QRectF& box, const QString& value, int size,
           const QColor& colour = white, Qt::Alignment alignment = Qt::AlignCenter)
{
    p.setFont(cockpitDisplayFont(size));
    p.setPen(colour);
    p.drawText(box, alignment, value);
}

void frame(QPainter& p, const QRectF& rect)
{
    p.setPen(QPen(border, 2));
    p.setBrush(screen);
    p.drawRoundedRect(rect, 9, 9);
}

QString number(double n)
{
    return std::isfinite(n) ? QString::number(n, 'f', 0) : QStringLiteral("---");
}

QString bearing(double degrees)
{
    if (!std::isfinite(degrees)) return QStringLiteral("---");
    const int rounded = qRound(std::fmod(degrees, 360.0));
    return QStringLiteral("%1").arg((rounded + 360) % 360, 3, 10, QLatin1Char('0'));
}

QPointF polar(double degrees, double radius)
{
    const double angle = degrees * pi / 180.0;
    return {radius * std::sin(angle), -radius * std::cos(angle)};
}

void attitude(QPainter& p, const QRectF& rect, const PfdParameters& f)
{
    const QPointF c = rect.center();
    p.save();
    p.setClipRect(rect, Qt::IntersectClip);
    p.translate(c);
    p.rotate(-f.bankDegrees);
    constexpr double pixelsPerDegree = 4.0;
    p.translate(0, std::clamp(f.pitchDegrees, -90.0, 90.0) * pixelsPerDegree);
    p.fillRect(QRectF(-2000, -2000, 4000, 2000), QColor(42, 121, 184));
    p.fillRect(QRectF(-2000, 0, 4000, 2000), QColor(126, 82, 47));
    p.setPen(QPen(white, 2.5));
    p.drawLine(QPointF(-1000, 0), QPointF(1000, 0));
    for (int pitch = -90; pitch <= 90; pitch += 5)
    {
        if (pitch == 0) continue;
        const double y = -pitch * pixelsPerDegree;
        const bool major = pitch % 10 == 0;
        const double w = major ? 34 : 18;
        p.setPen(QPen(white, 1.8));
        p.drawLine(QPointF(-w, y), QPointF(w, y));
        if (major)
        {
            label(p, QRectF(-83, y - 11, 40, 22), QString::number(std::abs(pitch)), 15);
            label(p, QRectF(43, y - 11, 40, 22), QString::number(std::abs(pitch)), 15);
        }
    }
    p.restore();

    // Fixed bank scale and moving bank pointer.
    p.save();
    p.setClipRect(rect, Qt::IntersectClip);
    p.translate(c);
    p.setPen(QPen(white, 1.8));
    constexpr double radius = 110;
    for (int angle : {-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60})
        p.drawLine(polar(angle, radius), polar(angle, radius - (angle % 30 == 0 ? 12 : 6)));
    const QPointF pointer = polar(-std::remainder(f.bankDegrees, 360.0), radius - 15);
    p.setPen(Qt::NoPen);
    p.setBrush(white);
    p.drawPolygon(QPolygonF{pointer, polar(-f.bankDegrees - 3, radius - 27),
                            polar(-f.bankDegrees + 3, radius - 27)});
    p.setPen(QPen(QColor(12, 19, 24), 7, Qt::SolidLine, Qt::RoundCap));
    for (int side : {-1, 1})
        p.drawPolyline(QPolygonF{{side * 92.0, 0}, {side * 28.0, 0}, {side * 28.0, 13}});
    p.setPen(QPen(amber, 3, Qt::SolidLine, Qt::RoundCap));
    for (int side : {-1, 1})
        p.drawPolyline(QPolygonF{{side * 92.0, 0}, {side * 28.0, 0}, {side * 28.0, 13}});
    p.drawEllipse(QPointF(), 3, 3);
    const double slip = std::isfinite(f.slipSkidG) ? std::clamp(f.slipSkidG, -0.3, 0.3) : 0;
    p.setPen(QPen(white, 1));
    p.setBrush(QColor(11, 20, 26, 155));
    p.drawRoundedRect(QRectF(-54, 85, 108, 15), 5, 5);
    for (int x : {-18, 18}) p.drawLine(QPointF(x, 86), QPointF(x, 99));
    p.setBrush(white);
    p.drawEllipse(QPointF(slip * 120, 92.5), 5, 5);
    p.restore();
}

void tape(QPainter& p, const QRectF& rect, double value, bool speed)
{
    p.save();
    p.setClipRect(rect, Qt::IntersectClip);
    p.fillRect(rect, QColor(23, 38, 46));
    const double step = speed ? 10 : 100;
    const double cy = rect.center().y();
    const double spacing = 30;
    const double base = std::floor(value / step) * step;
    for (int i = -6; i <= 6; ++i)
    {
        const double mark = base + i * step;
        if (speed && mark < 0) continue;
        const double y = cy - (mark - value) * spacing / step;
        const double x = speed ? rect.right() : rect.left();
        p.setPen(QPen(muted, 1.5));
        p.drawLine(QPointF(x, y), QPointF(x + (speed ? -10 : 10), y));
        label(p, QRectF(rect.x() + (speed ? 0 : 9), y - 12, rect.width() - 9, 24),
              number(mark), speed ? 19 : 18);
    }
    const QRectF readout(rect.x() + 2, cy - 23, rect.width() - 4, 46);
    p.setPen(QPen(cyan, 2));
    p.setBrush(background);
    p.drawRoundedRect(readout, 4, 4);
    label(p, readout, number(value), speed ? 29 : 25, white);
    p.restore();
}

void compass(QPainter& p, const QPointF& c, double radius, double heading, const NdParameters& nav)
{
    p.setPen(QPen(border, 1.5));
    p.setBrush(background);
    p.drawEllipse(c, radius, radius);
    for (int b = 0; b < 360; b += 10)
    {
        const double relative = b - heading;
        p.setPen(QPen(b % 30 == 0 ? white : muted, 1.5));
        p.drawLine(c + polar(relative, radius), c + polar(relative, radius - (b % 30 == 0 ? 10 : 5)));
        if (b % 30 == 0)
        {
            QString name = QString::number(b / 10);
            if (b % 90 == 0) name = QStringLiteral("NESW").mid(b / 90, 1);
            const auto a = c + polar(relative, radius - 22);
            label(p, QRectF(a.x()-16, a.y()-10, 32, 20), name, 14);
        }
    }
    if (nav.available && nav.groundSpeedKnots >= 3 && std::isfinite(nav.trackDegrees))
    {
        p.setPen(QPen(magenta, 2));
        p.drawLine(c, c + polar(nav.trackDegrees - heading, radius - 10));
    }
    p.setPen(QPen(white, 2.5));
    p.drawLine(c + QPointF(-14, 2), c + QPointF(14, 2));
    p.drawLine(c + QPointF(0, -15), c + QPointF(0, 13));
    p.drawLine(c + QPointF(-6, 10), c + QPointF(6, 10));
    p.setBrush(cyan);
    p.setPen(Qt::NoPen);
    p.drawPolygon(QPolygonF{c + QPointF(0, -radius + 8), c + QPointF(-5, -radius - 2), c + QPointF(5, -radius - 2)});
}

void primary(QPainter& p, const PfdParameters& f, const NdParameters& nav, bool valid)
{
    frame(p, QRectF(10, 10, 750, 492));
    label(p, QRectF(30, 17, 710, 26), QStringLiteral("PRIMARY FLIGHT"), 17, muted);
    label(p, QRectF(26, 43, 90, 24), QStringLiteral("IAS KT"), 17, cyan);
    label(p, QRectF(638, 43, 106, 24), QStringLiteral("ALT FT"), 17, cyan);
    if (!valid)
    {
        label(p, QRectF(90, 150, 580, 80), QStringLiteral("FLIGHT DATA UNAVAILABLE"), 26, amber);
        return;
    }
    attitude(p, QRectF(120, 70, 514, 280), f);
    tape(p, QRectF(26, 70, 90, 280), std::max(0.0, f.airspeedKnots), true);
    tape(p, QRectF(638, 70, 106, 280), f.altitudeFeet, false);

    // Available ILS information only; no invented course or approach mode.
    if (f.ils.localizerDots && std::isfinite(*f.ils.localizerDots))
    {
        const double x = 377 + std::clamp(*f.ils.localizerDots, -2.5, 2.5) * 32;
        p.setPen(QPen(white, 1)); p.setBrush(Qt::NoBrush);
        for (int i = -2; i <= 2; ++i) p.drawEllipse(QPointF(377 + i*32, 337), 3, 3);
        p.setPen(QPen(magenta, 2));
        p.drawPolygon(QPolygonF{{x,330},{x+7,337},{x,344},{x-7,337}});
    }
    if (f.ils.glideSlopeDots && std::isfinite(*f.ils.glideSlopeDots))
    {
        const double y = 210 - std::clamp(*f.ils.glideSlopeDots, -2.5, 2.5) * 32;
        p.setPen(QPen(white, 1)); p.setBrush(Qt::NoBrush);
        for (int i = -2; i <= 2; ++i) p.drawEllipse(QPointF(621, 210 + i*32), 3, 3);
        p.setPen(QPen(magenta, 2));
        p.drawPolygon(QPolygonF{{621,y-7},{628,y},{621,y+7},{614,y}});
    }
    compass(p, QPointF(377, 424), 69, f.headingDegrees, nav);
    label(p, QRectF(28, 369, 205, 24), QStringLiteral("HDG TRUE"), 16, muted);
    label(p, QRectF(28, 393, 205, 46), bearing(f.headingDegrees) + QChar(0x00b0), 33, cyan);
    label(p, QRectF(28, 445, 205, 24), nav.available && std::isfinite(nav.groundSpeedKnots) ?
          QStringLiteral("GS %1 KT").arg(number(nav.groundSpeedKnots)) : QStringLiteral("GS ---"), 18);
    label(p, QRectF(524, 369, 215, 24), QStringLiteral("VERT SPEED"), 16, muted);
    label(p, QRectF(524, 393, 215, 46), (f.verticalSpeedFeetPerMinute > 0 ? QStringLiteral("+") : QString()) +
          number(f.verticalSpeedFeetPerMinute), 30, cyan);
    label(p, QRectF(524, 445, 215, 24), QStringLiteral("FT/MIN"), 17, muted);
}

void navigation(QPainter& p, const NdParameters& n, Airport airport)
{
    const QRectF box(782, 48, 472, 434);
    const QPointF c = box.center();
    constexpr double radius = 176;
    const QColor dim(61, 89, 100);
    p.fillRect(box, QColor(9, 23, 29));
    p.save();
    p.setClipRect(box, Qt::IntersectClip);
    p.setPen(QPen(dim, 1, Qt::DashLine));
    p.setBrush(Qt::NoBrush);
    for (double r : {radius/2, radius}) p.drawEllipse(c, r, r);
    p.drawLine(c + QPointF(-radius, 0), c + QPointF(radius, 0));
    p.drawLine(c + QPointF(0, -radius), c + QPointF(0, radius));
    const bool valid = n.available && std::isfinite(n.headingDegrees);
    if (valid)
    {
        p.save();
        p.translate(c);
        p.rotate(-n.headingDegrees);
        for (const auto& runway : n.heathrowRunways)
        {
            const double scale = radius / (10.0 * 1852.0);
            p.setPen(QPen(cyan, 3));
            p.drawLine(runway.p1() * scale, runway.p2() * scale);
        }
        p.restore();
        if (n.groundSpeedKnots >= 3 && std::isfinite(n.trackDegrees))
        {
            p.setPen(QPen(magenta, 2, Qt::DashLine));
            p.drawLine(c, c + polar(n.trackDegrees - n.headingDegrees, radius));
        }
        p.setPen(QPen(white, 1.5));
        for (int b = 0; b < 360; b += 30)
        {
            const auto a = c + polar(b - n.headingDegrees, radius + 14);
            const auto name = b % 90 == 0 ? QStringLiteral("NESW").mid(b/90,1) : QString::number(b/10);
            label(p, QRectF(a.x()-15,a.y()-10,30,20), name, 14);
        }
        p.setPen(QPen(white, 2.5));
        p.drawLine(c + QPointF(0,-16), c + QPointF(0,12));
        p.drawLine(c + QPointF(-14,1), c + QPointF(14,1));
        p.drawLine(c + QPointF(-6,10), c + QPointF(6,10));
    }
    else label(p, box, QStringLiteral("NAV DATA UNAVAILABLE"), 20, amber);
    p.restore();
    label(p, QRectF(box.left()+10, box.top()+6, 170, 24),
          airport == Airport::EGLL ? QStringLiteral("EGLL") : QStringLiteral("LXGB"), 19, cyan, Qt::AlignLeft | Qt::AlignVCenter);
    label(p, QRectF(box.right()-140, box.top()+6, 130, 24), QStringLiteral("10 NM"), 17, muted, Qt::AlignRight | Qt::AlignVCenter);
    label(p, QRectF(box.left()+10, box.bottom()-28, 200, 22),
          valid ? QStringLiteral("TAS %1 KT").arg(number(n.trueAirspeedKnots)) : QStringLiteral("TAS ---"), 16, white, Qt::AlignLeft | Qt::AlignVCenter);
    label(p, QRectF(box.right()-190, box.bottom()-28, 180, 22),
          valid && n.groundSpeedKnots >= 3 ? QStringLiteral("TRK %1").arg(bearing(n.trackDegrees)) : QStringLiteral("TRK ---"), 16, white, Qt::AlignRight | Qt::AlignVCenter);
}

void engine(QPainter& p, const SR22CockpitParameters& s)
{
    const QRectF box(1266, 48, 248, 434);
    p.fillRect(box, background);
    label(p, QRectF(1274, 57, 232, 28), QStringLiteral("ENGINE / PROP"), 19, muted);
    const QPointF c(1390, 191);
    constexpr double radius = 88;
    constexpr double maxRpm = SR22Reference::rpmRated;
    for (int i = 0; i <= 9; ++i)
    {
        const double a = -135 + 30*i;
        p.setPen(QPen(muted, 2));
        p.drawLine(c + polar(a, radius), c + polar(a, radius-9));
        if (i == 0 || i == 3 || i == 6 || i == 9)
        {
            const auto t = c + polar(a, radius-21);
            label(p, QRectF(t.x()-25,t.y()-9,50,18), QString::number(i*300), 13);
        }
    }
    p.setPen(QPen(border, 4));
    p.drawArc(QRectF(c.x()-radius,c.y()-radius,2*radius,2*radius), 225*16, -270*16);
    if (s.rpm >= 0)
    {
        const double a = -135 + 270*std::clamp(s.rpm/maxRpm, 0.0, 1.0);
        p.setPen(QPen(green, 3, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(c, c+polar(a, radius-12));
        p.setBrush(green); p.setPen(Qt::NoPen); p.drawEllipse(c,4,4);
    }
    label(p, QRectF(1274, 250, 232, 38),
          s.rpm >= 0 ? QString::number(s.rpm) : QStringLiteral("---"), 30, green);
    label(p, QRectF(1274, 289, 232, 22), QStringLiteral("RPM"), 17, muted);
    const char* selected[] = {"UP", "50%", "100%"};
    label(p, QRectF(1274, 324, 232, 26), QStringLiteral("FLAPS %1")
          .arg(QLatin1String(selected[std::clamp(s.flapDetent, 0, 2)])), 18, muted);
    const double actual = std::clamp(static_cast<double>(s.flapDegrees), 0.0, 32.0);
    p.setPen(QPen(border, 4, Qt::SolidLine, Qt::RoundCap));
    p.drawLine(QPointF(1299, 376), QPointF(1481, 376));
    for (int i = 0; i < 3; ++i)
    {
        const double x = 1299+91*i;
        p.setPen(QPen(muted, 2));
        p.drawLine(QPointF(x,368),QPointF(x,384));
        label(p,QRectF(x-25,389,50,22),QString::number(16*i)+QChar(0x00b0),16);
    }
    if (s.flapDegrees >= 0)
    {
        p.setBrush(cyan); p.setPen(Qt::NoPen);
        p.drawEllipse(QPointF(1299 + 182*actual/32,376),7,7);
    }
    label(p, QRectF(1274, 427, 232, 32),
          s.flapDegrees >= 0 ? QString::number(s.flapDegrees)+QChar(0x00b0) : QStringLiteral("---"), 25, cyan);
    if (s.manualTrim)
        label(p,QRectF(1274,457,232,22),QStringLiteral("PITCH TRIM %1°").arg(*s.manualTrim,0,'f',1),15,muted);
}

void power(QPainter& p, const ThrottleQuadrantParameters& throttle)
{
    p.save();
    p.translate(SR22CockpitRenderer::Width - ThrottleQuadrantRenderer::Width, 0);
    frame(p, QRectF(7,10,196,492));
    label(p,QRectF(0,35,210,30),QStringLiteral("POWER"),23);
    label(p,QRectF(0,69,210,27),throttle.available ?
          QStringLiteral("CMD %1%").arg(throttle.command) : QStringLiteral("CMD ---"),20,cyan);
    // Exact shared input mapping: top=133, bottom=374. The window keeps its
    // current hit rectangle and commandAt() implementation for all aircraft.
    constexpr double top=133, bottom=374;
    p.setPen(QPen(border, 16, Qt::SolidLine, Qt::RoundCap));
    p.drawLine(QPointF(76,top),QPointF(76,bottom));
    for (int percent : {0,25,50,75,100})
    {
        const double y = bottom-percent*(bottom-top)/100.0;
        p.setPen(QPen(muted,1.5)); p.drawLine(QPointF(110,y),QPointF(123,y));
        label(p,QRectF(130,y-10,67,20),percent==0?QStringLiteral("IDLE"):
              percent==100?QStringLiteral("MAX"):QString::number(percent),15,muted);
    }
    if (throttle.available)
    {
        const double y = bottom-std::clamp(throttle.command,0,100)*(bottom-top)/100.0;
        p.setBrush(QColor(113,129,137)); p.setPen(QPen(white,1.5));
        p.drawRoundedRect(QRectF(47,y-14,58,28),7,7);
        p.setPen(QPen(background,3)); p.drawLine(QPointF(61,y),QPointF(91,y));
    }
    label(p,QRectF(0,423,210,27),throttle.available?
          QStringLiteral("OUT %1%").arg(throttle.output):QStringLiteral("OUT ---"),19,green);
    p.restore();
}
}

void SR22CockpitRenderer::render(QPainter& painter, const QRectF& viewport,
                                 const PfdParameters& flight, const NdParameters& nav,
                                 const SR22CockpitParameters& piston,
                                 const ThrottleQuadrantParameters& throttle)
{
    if (viewport.isEmpty()) return;
    painter.save();
    painter.setClipRect(viewport, Qt::IntersectClip);
    painter.translate(viewport.topLeft());
    painter.scale(viewport.width()/Width, viewport.height()/Height);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.fillRect(QRectF(0,0,Width,Height), background);
    const bool valid = piston.flightDataAvailable && std::isfinite(flight.bankDegrees) &&
        std::isfinite(flight.pitchDegrees) && std::isfinite(flight.airspeedKnots) &&
        std::isfinite(flight.altitudeFeet) && std::isfinite(flight.headingDegrees) &&
        std::isfinite(flight.verticalSpeedFeetPerMinute);
    primary(painter, flight, nav, valid);
    frame(painter,QRectF(770,10,756,492));
    label(painter,QRectF(782,17,732,26),QStringLiteral("NAVIGATION & ENGINE"),17,muted);
    navigation(painter,nav,piston.airport);
    engine(painter,piston);
    power(painter,throttle);
    painter.restore();
}
