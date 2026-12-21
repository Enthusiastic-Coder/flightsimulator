#include "AerodynamicDiagnosticsWindow.h"

#include <QDateTime>
#include <QFileDialog>
#include <QHideEvent>
#include <QKeySequence>
#include <QMessageBox>
#include <QPainter>
#include <QPushButton>
#include <QShortcut>
#include <QShowEvent>
#include <QStringList>
#include <QTextStream>
#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <utility>

namespace
{
const QColor accent(105, 219, 234);
const QColor ink(224, 233, 244);
const QColor muted(161, 180, 198);
const QColor rule(50, 72, 92);
const QStringList configurations{"0", "1", "1+F", "2", "3", "FULL"};
constexpr double knotsPerMps = 1.0 / 0.514444444444;
constexpr double degreesPerRad = 180.0 / 3.141592653589793;

QString number(double value, int precision = 2)
{
    return QString::number(value, 'f', precision);
}

QString signedNumber(double value, int precision = 2)
{
    return (value >= 0 && !std::signbit(value) ? QStringLiteral("+") : QString()) + number(value, precision);
}

QString vectorText(const Vector3D& v, int precision = 2)
{
    return QStringLiteral("%1  %2  %3").arg(signedNumber(v.x, precision),
                                           signedNumber(v.y, precision), signedNumber(v.z, precision));
}

const DiagnosticComponent& component(const AerodynamicSnapshot& sample, ForceGroup group)
{
    return sample.components[static_cast<std::size_t>(group)];
}

Vector3D representativePoint(const DiagnosticComponent& c)
{
    return c.positionWeight > 0 ? c.positionSum * (1.0 / c.positionWeight) : Vector3D();
}

DiagnosticWrench subtotal(const AerodynamicSnapshot& sample, std::initializer_list<ForceGroup> groups)
{
    DiagnosticWrench result;
    for (const auto group : groups)
    {
        result.force += component(sample, group).wrench.force;
        result.moment += component(sample, group).wrench.moment;
    }
    return result;
}
}

AerodynamicDiagnosticsWindow::AerodynamicDiagnosticsWindow(Source source)
    : _source(std::move(source)), _csvButton(new QPushButton(tr("Start CSV…"), this))
{
    setWindowTitle(tr("A320 aerodynamic diagnostics"));
    setAttribute(Qt::WA_ShowWithoutActivating);
    resize(1110, 770);
    setMinimumSize(790, 560);
    _csvButton->setGeometry(16, 12, 118, 27);
    _csvButton->setStyleSheet("QPushButton { background: #21344a; color: #e0e9f4; border: 1px solid #46637e;"
                              " border-radius: 5px; } QPushButton:hover { background: #304b66; }");
    auto* shortcut = new QShortcut(QKeySequence(Qt::Key_F11), this);
    connect(shortcut, &QShortcut::activated, this, &QWidget::hide);
    connect(_csvButton, &QPushButton::clicked, this, [this] { toggleCsv(); });
    _timer.setInterval(100);
    connect(&_timer, &QTimer::timeout, this, [this] { poll(); });
}

void AerodynamicDiagnosticsWindow::showEvent(QShowEvent* event)
{
    QWidget::showEvent(event);
    _timer.start();
}

void AerodynamicDiagnosticsWindow::hideEvent(QHideEvent* event)
{
    _timer.stop();
    clearSnapshot();
    stopCsv();
    QWidget::hideEvent(event);
}

void AerodynamicDiagnosticsWindow::clearSnapshot()
{
    _sample.reset();
    update();
}

void AerodynamicDiagnosticsWindow::poll()
{
    _sample = _source();
    if (_sample && _csv.isOpen())
        writeCsv(*_sample);
    update();
}

void AerodynamicDiagnosticsWindow::paintEvent(QPaintEvent*)
{
    QPainter p(this);
    p.fillRect(rect(), QColor(14, 23, 36));
    p.translate(0, 46);
    p.scale(width() / 1110.0, (height() - 46) / 724.0);
    p.setRenderHint(QPainter::Antialiasing);
    QFont font(QStringLiteral("Consolas"));
    font.setPixelSize(14);
    p.setFont(font);
    p.setPen(ink);
    if (!_sample)
    {
        p.drawText(16, 32, tr("Waiting for a completed physics step from a focused, live A320."));
        return;
    }
    const auto& s = *_sample;
    const auto text = [&](int x, int y, const QString& line, const QColor& color = ink) {
        p.setPen(color);
        p.drawText(x, y, line);
    };
    const auto separator = [&](int y) {
        p.setPen(rule);
        p.drawLine(16, y, 1093, y);
    };
    text(16, 18, tr("FLIGHT STATE"), accent);
    text(160, 18, tr("Simulation %1 s").arg(number(s.simulationSeconds)), muted);
    text(16, 41, tr("IAS %1 kt   TAS %2 kt   GS %3 kt   Mach %4   Alt %5 m   Mass %6 kg")
         .arg(number(s.ias * knotsPerMps, 1), number(s.tas * knotsPerMps, 1), number(s.groundSpeed * knotsPerMps, 1),
              number(s.mach, 3), number(s.altitude, 1), number(s.mass, 1)));
    text(16, 61, tr("Density %1 kg/m³   q %2 Pa   AoA %3°   β %4°   CG XYZ %5 m")
         .arg(number(s.density, 4), number(s.dynamicPressure, 1), signedNumber(s.aoa), signedNumber(s.sideslip),
              vectorText(s.cg)));
    const auto angle = [](std::optional<double> value) {
        return value ? number(*value, 1) + QStringLiteral("°") : QStringLiteral("—");
    };
    text(16, 81, tr("Rates XYZ %1 °/s   FLAPS %2   S %3   F %4")
         .arg(vectorText(s.rates * degreesPerRad), configurations.value(s.flapConfiguration),
              angle(s.slat), angle(s.flap)));
    text(16, 101, tr("Elevator L/R %1° / %2°    Stabiliser trim L/R %3° / %4°")
         .arg(signedNumber(s.elevatorLeft), signedNumber(s.elevatorRight), signedNumber(s.trimLeft), signedNumber(s.trimRight)));
    for (const auto group : {ForceGroup::LeftTail, ForceGroup::RightTail})
    {
        const auto& tail = component(s, group);
        const bool left = group == ForceGroup::LeftTail;
        QString detail = tr("No aerodynamic sample");
        if (tail.area > 0)
            detail = tr("induced airflow XYZ %1 m/s  |  effective AoA %2°")
                .arg(vectorText(tail.wakeSum * (1.0 / tail.area)), signedNumber(tail.aoaSum / tail.area));
        text(16, left ? 121 : 141, (left ? tr("Left tail   ") : tr("Right tail  ")) + detail);
    }
    text(681, 101, tr("ENG  LEVER   CMD N1      N1      N2    THRUST"), accent);
    for (int i = 0; i < 2; ++i)
    {
        const auto& engine = s.engines[i];
        text(681, 121 + 20 * i, tr("%1    %2%   %3%   %4%   %5%   %6 kN")
             .arg(i + 1).arg(number(engine.throttlePercent, 0).rightJustified(3),
                             number(engine.commandedN1, 1).rightJustified(5),
                             number(engine.n1, 1).rightJustified(5),
                             number(engine.n2, 1).rightJustified(5),
                             number(engine.thrustNewtons * .001, 1).rightJustified(5)));
    }

    separator(153);
    text(16, 174, tr("COMPONENT"), accent);
    text(194, 174, tr("FORCE XYZ · kN"), accent);
    text(377, 174, tr("MOMENT XYZ · kN·m"), accent);
    text(569, 174, tr("Cm XYZ · kN·m"), accent);
    text(745, 174, tr("L / D · kN"), accent);
    text(894, 174, tr("POINT XYZ · m"), accent);
    const QString unavailable = QStringLiteral("—");
    for (std::size_t i = 0; i < s.components.size(); ++i)
    {
        const auto& c = s.components[i];
        const int y = 195 + static_cast<int>(i) * 19;
        if (i % 2 == 0)
            p.fillRect(QRect(14, y - 14, 1082, 19), QColor(20, 33, 49));
        text(16, y, QString::fromLatin1(forceGroupNames[i]));
        text(194, y, vectorText(c.wrench.force * .001, 1));
        text(377, y, vectorText(c.wrench.moment * .001, 1));
        text(569, y, c.area > 0 ? vectorText(c.intrinsicMoment * .001, 1) : unavailable, muted);
        const QString drag = number(c.drag * .001, 1);
        text(745, y, c.area > 0 ? number(c.lift * .001, 1) + QStringLiteral(" / ") + drag
                               : i == static_cast<std::size_t>(ForceGroup::GearDrag) ? unavailable + QStringLiteral(" / ") + drag
                                                                                    : unavailable);
        text(894, y, c.positionWeight > 0 ? vectorText(representativePoint(c), 1) : unavailable, muted);
    }
    text(16, 408, tr("Points from body origin. Moments about CG. Force-arm moment = total moment − Cm."), muted);
    separator(420);

    text(16, 441, tr("PITCH MOMENT · kN·m"), accent);
    text(16, 459, tr("← Nose down          Nose up →"), muted);
    double pitchScale = 1;
    for (const auto& c : s.components)
        pitchScale = std::max(pitchScale, std::abs(c.wrench.moment.x));
    p.setPen(rule);
    p.drawLine(228, 467, 228, 681);
    for (std::size_t i = 0; i < s.components.size(); ++i)
    {
        const int y = 480 + static_cast<int>(i) * 19;
        const double pitch = s.components[i].wrench.moment.x;
        const double bar = pitch * 81 / pitchScale;
        text(16, y, QString::fromLatin1(forceGroupNames[i]));
        p.fillRect(QRectF(228 + std::min(bar, 0.0), y - 10, std::abs(bar), 8),
                   bar >= 0 ? accent : QColor(246, 168, 104));
        text(319, y, signedNumber(pitch * .001, 1), muted);
    }

    text(396, 441, tr("FORCE DISTRIBUTION"), accent);
    text(396, 459, tr("Side view · nose right"), muted);
    const QRect diagram(397, 470, 240, 205);
    p.fillRect(diagram, QColor(20, 33, 49));
    double positionScale = 1, forceScale = 1;
    for (std::size_t i = 0; i < s.components.size(); ++i)
    {
        const auto& c = s.components[i];
        if (c.positionWeight <= 0)
            continue;
        const auto point = representativePoint(c) - s.cg;
        positionScale = std::max({positionScale, std::abs(point.z), std::abs(point.y)});
        forceScale = std::max(forceScale, std::hypot(c.wrench.force.z, c.wrench.force.y));
    }
    const QPointF cg = diagram.center();
    p.save();
    p.setClipRect(diagram);
    p.setPen(rule);
    p.drawLine(QPointF(diagram.left(), cg.y()), QPointF(diagram.right(), cg.y()));
    p.drawLine(QPointF(cg.x(), diagram.top()), QPointF(cg.x(), diagram.bottom()));
    p.setPen(muted);
    p.drawEllipse(cg, 4, 4);
    p.drawText(cg + QPointF(7, 15), tr("CG"));
    for (const auto& c : s.components)
    {
        if (c.positionWeight <= 0)
            continue;
        const auto point = (representativePoint(c) - s.cg) * (58.0 / positionScale);
        const QPointF start = cg - QPointF(point.z, point.y);
        const auto& force = c.wrench.force;
        const QPointF arrow = QPointF(-force.z, -force.y) * (41.0 / forceScale);
        const double length = std::hypot(arrow.x(), arrow.y());
        if (length < 1)
            continue;
        const QPointF tip = start + arrow;
        const QPointF unit = arrow / length;
        const QPointF normal(-unit.y(), unit.x());
        p.setPen(force.y >= 0 ? accent : QColor(246, 168, 104));
        p.drawLine(start, tip);
        if (length >= 5)
        {
            p.drawLine(tip, tip - unit * 5 + normal * 2.5);
            p.drawLine(tip, tip - unit * 5 - normal * 2.5);
        }
    }
    p.restore();

    text(661, 441, tr("BALANCE"), accent);
    text(775, 459, tr("XYZ kN"), muted);
    text(941, 459, tr("XYZ kN·m"), muted);
    const auto balance = [&](int y, const QString& label, const DiagnosticWrench& value, int precision = 1) {
        text(661, y, label);
        text(775, y, vectorText(value.force * .001, precision));
        text(941, y, vectorText(value.moment * .001, precision));
    };
    balance(480, tr("Aerodynamic"), subtotal(s, {ForceGroup::LeftWing, ForceGroup::RightWing, ForceGroup::LeftTail,
                                                   ForceGroup::RightTail, ForceGroup::Fin, ForceGroup::GearDrag}));
    balance(504, tr("Thrust"), subtotal(s, {ForceGroup::LeftEngine, ForceGroup::RightEngine}));
    balance(528, tr("Gravity"), component(s, ForceGroup::Gravity).wrench);
    balance(552, tr("Ground"), component(s, ForceGroup::Ground).wrench);
    balance(576, tr("Other"), component(s, ForceGroup::Other).wrench);
    balance(600, tr("Solver net"), s.total);
    balance(624, tr("Residual"), s.residual, 3);
    balance(644, tr("Torque limit"), s.integrationAdjustment, 3);
    balance(664, tr("Unexplained"), s.residual - s.integrationAdjustment, 3);
    text(661, 685, tr("Flap lever %1   Gear %2%   Thrust Mx %3 kN·m")
         .arg(s.flapLever).arg(number(s.gearExtension * 100, 0),
             signedNumber(subtotal(s, {ForceGroup::LeftEngine, ForceGroup::RightEngine}).moment.x * .001)), muted);
    text(16, 706, tr("Positive moments: X nose up, Y nose left, Z right wing up. Body axes: X right, Y up, −Z forward."), muted);
}

void AerodynamicDiagnosticsWindow::toggleCsv()
{
    if (_csv.isOpen())
    {
        stopCsv();
        return;
    }
    QFileDialog dialog(this, tr("Save aerodynamic diagnostics"), {}, tr("CSV files (*.csv)"));
    dialog.setAcceptMode(QFileDialog::AcceptSave);
    dialog.setDefaultSuffix(QStringLiteral("csv"));
    if (dialog.exec() != QDialog::Accepted || !isVisible())
        return;
    _csv.setFileName(dialog.selectedFiles().value(0));
    if (!_csv.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text))
    {
        QMessageBox::warning(this, tr("CSV recording"), _csv.errorString());
        return;
    }
    QTextStream csv(&_csv);
    csv << "utc,simulation_s,ias_mps,tas_mps,ground_speed_mps,mach,altitude_m,density_kg_m3,q_pa,aoa_deg,"
           "sideslip_deg,mass_kg,cg_x_m,cg_y_m,cg_z_m,rate_x_rad_s,rate_y_rad_s,rate_z_rad_s,flap_lever,flap_configuration,"
           "flap_deg,slat_deg,elevator_left_deg,elevator_right_deg,trim_left_deg,trim_right_deg,"
           "throttle_left_fraction,throttle_right_fraction,gear_extension_fraction,gear_commanded_down,group,"
           "fx_n,fy_n,fz_n,mx_nm,my_nm,mz_nm,cm_x_nm,cm_y_nm,cm_z_nm,lift_n,drag_n,point_x_m,point_y_m,point_z_m,"
           "tail_aoa_deg,wake_x_mps,wake_y_mps,wake_z_mps,net_fx_n,net_fy_n,net_fz_n,net_mx_nm,net_my_nm,net_mz_nm,"
           "residual_fx_n,residual_fy_n,residual_fz_n,residual_mx_nm,residual_my_nm,residual_mz_nm,"
           "integration_fx_n,integration_fy_n,integration_fz_n,integration_mx_nm,integration_my_nm,integration_mz_nm,"
           "left_commanded_n1_pct,left_n1_pct,left_n2_pct,left_thrust_n,left_engine_mx_nm,"
           "right_commanded_n1_pct,right_n1_pct,right_n2_pct,right_thrust_n,right_engine_mx_nm\n";
    _csvButton->setText(tr("Stop CSV"));
}

void AerodynamicDiagnosticsWindow::stopCsv()
{
    if (_csv.isOpen())
        _csv.close();
    _csvButton->setText(tr("Start CSV…"));
}

void AerodynamicDiagnosticsWindow::writeCsv(const AerodynamicSnapshot& s)
{
    QTextStream csv(&_csv);
    csv.setRealNumberPrecision(17);
    const auto vector = [&csv](const Vector3D& v) { csv << v.x << ',' << v.y << ',' << v.z; };
    const auto timestamp = QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs);
    for (std::size_t i = 0; i < s.components.size(); ++i)
    {
        const auto& c = s.components[i];
        csv << timestamp << ',' << s.simulationSeconds << ',' << s.ias << ',' << s.tas << ',' << s.groundSpeed << ','
            << s.mach << ',' << s.altitude << ',' << s.density << ',' << s.dynamicPressure << ',' << s.aoa << ','
            << s.sideslip << ',' << s.mass << ',';
        vector(s.cg);
        csv << ',';
        vector(s.rates);
        csv << ',' << s.flapLever << ',' << configurations.value(s.flapConfiguration) << ',';
        if (s.flap)
            csv << *s.flap;
        csv << ',';
        if (s.slat)
            csv << *s.slat;
        csv << ',' << s.elevatorLeft << ',' << s.elevatorRight << ',' << s.trimLeft << ',' << s.trimRight << ','
            << s.engines[0].throttlePercent * 0.01 << ',' << s.engines[1].throttlePercent * 0.01 << ','
            << s.gearExtension << ',' << s.gearCommandedDown << ','
            << forceGroupNames[i] << ',';
        vector(c.wrench.force);
        csv << ',';
        vector(c.wrench.moment);
        csv << ',';
        if (c.area > 0)
        {
            vector(c.intrinsicMoment);
            csv << ',' << c.lift << ',' << c.drag;
        }
        else
        {
            csv << ",,,,";
            if (i == static_cast<std::size_t>(ForceGroup::GearDrag))
                csv << c.drag;
        }
        csv << ',';
        if (c.positionWeight > 0)
            vector(representativePoint(c));
        else
            csv << ",,";
        csv << ',';
        if (c.area > 0 && (i == static_cast<std::size_t>(ForceGroup::LeftTail) ||
                           i == static_cast<std::size_t>(ForceGroup::RightTail)))
        {
            csv << c.aoaSum / c.area << ',';
            vector(c.wakeSum * (1.0 / c.area));
        }
        else
            csv << ",,,";
        csv << ',';
        vector(s.total.force);
        csv << ',';
        vector(s.total.moment);
        csv << ',';
        vector(s.residual.force);
        csv << ',';
        vector(s.residual.moment);
        csv << ',';
        vector(s.integrationAdjustment.force);
        csv << ',';
        vector(s.integrationAdjustment.moment);
        for (int engineIndex = 0; engineIndex < 2; ++engineIndex)
        {
            const auto& engine = s.engines[engineIndex];
            const auto group = engineIndex == 0 ? ForceGroup::LeftEngine : ForceGroup::RightEngine;
            csv << ',' << engine.commandedN1 << ',' << engine.n1 << ',' << engine.n2 << ',' << engine.thrustNewtons
                << ',' << component(s, group).wrench.moment.x;
        }
        csv << '\n';
    }
    csv.flush();
    if (csv.status() != QTextStream::Ok || !_csv.flush())
    {
        const auto error = _csv.errorString();
        stopCsv();
        QMessageBox::warning(this, tr("CSV recording stopped"), error);
    }
}
