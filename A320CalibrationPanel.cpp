#include "A320CalibrationPanel.h"
#include "A320HighLiftReference.h"
#include "A320CleanAerodynamics.h"

#include <QColor>
#include <QCheckBox>
#include <QPlainTextEdit>
#include <QComboBox>
#include <QDateTime>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileInfo>
#include <QGridLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPushButton>
#include <QStringList>
#include <QTextStream>
#include <QTimer>
#include <QTreeWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <exception>
#include <utility>
#include <vector>

namespace
{
struct CalibrationRow
{
    QString section, quantity, display, raw, unit, input, low, high;
    QString sweepAoA;
};

QString configurationName(int index)
{
    if (index == 0)
        return QObject::tr("Clean");
    const auto name = QString::fromLatin1(A320HighLiftReference::configurations[index].name);
    return name == QStringLiteral("FULL") ? QObject::tr("FULL") : QObject::tr("CONF %1").arg(name);
}

QString attemptStatus(const A320TrimAttempt& attempt)
{
    if (attempt.converged)
        return attempt.saturated ? QObject::tr("Converged at a search limit") : QObject::tr("Converged");
    if (attempt.starts == 0)
        return QObject::tr("Not run");
    if (!attempt.point)
        return QObject::tr("No valid load evaluation");
    return attempt.saturated ? QObject::tr("Not converged · best candidate at a limit")
                             : QObject::tr("Not converged · best candidate shown");
}

std::vector<CalibrationRow> resultRows(const A320TrimResult& result)
{
    std::vector<CalibrationRow> rows;
    QString section;
    QString sweepAoA;
    const auto value = [&](const QString& name, double number, const QString& unit = {}, int places = 2) {
        rows.push_back({section, name, QString::number(number, 'f', places), QString::number(number, 'g', 17),
                        unit, {}, {}, {}, sweepAoA});
    };
    const auto text = [&](const QString& name, const QString& reading) {
        rows.push_back({section, name, reading, reading, {}, {}, {}, {}, sweepAoA});
    };
    const auto vector = [&](const QString& name, const Vector3D& v, const QString& unit) {
        for (const auto& [axis, component] : {std::pair{'X', v.x}, std::pair{'Y', v.y}, std::pair{'Z', v.z}})
            value(QStringLiteral("%1 %2").arg(name).arg(QChar::fromLatin1(axis)), component, unit, 4);
    };
    constexpr double radians = 0.017453292519943295;
    constexpr auto referenceArea = A320HighLiftReference::referenceAreaM2;

    section = QObject::tr("Test condition");
    text(QObject::tr("Case"), result.test == A320TrimCase::Cruise ? QObject::tr("Clean cruise") : QObject::tr("Landing approach"));
    if (!result.error.empty())
        text(QObject::tr("Solver message"), QString::fromStdString(result.error));
    const auto& c = result.condition;
    value(QObject::tr("Test mass"), c.massKg, QStringLiteral("kg"));
    value(QObject::tr("Altitude MSL"), c.altitudeM, QStringLiteral("m"));
    value(QObject::tr("IAS"), c.iasKnots, QStringLiteral("kt"));
    value(QObject::tr("True airspeed"), c.tasMps, QStringLiteral("m/s"));
    value(QObject::tr("Mach"), c.mach, {}, 3);
    value(QObject::tr("Flight-path angle"), c.flightPathDeg, QStringLiteral("deg"));
    text(QObject::tr("Configuration"), configurationName(c.configuration));
    value(QObject::tr("Flaps"), c.flapDeg, QStringLiteral("deg"));
    value(QObject::tr("Slats"), c.slatDeg, QStringLiteral("deg"));
    text(QObject::tr("Landing gear"), c.gearDown ? QObject::tr("Extended") : QObject::tr("Retracted"));
    value(QObject::tr("A320 coefficient reference area"), referenceArea, QStringLiteral("m²"));
    value(QObject::tr("Approach test and low-speed sweep IAS"), result.approachIasKnots, QStringLiteral("kt"), 1);
    if (!result.approaches.empty())
        text(QObject::tr("Approach grid basis"), QObject::tr("Gear down, 3° descent, test mass. Simulator estimates only."));
    text(QObject::tr("Clean aerodynamic model"), A320CleanAerodynamics::enabled
        ? QObject::tr("Bounded swept-wing calibration") : QObject::tr("Legacy coefficient correction"));
    value(QObject::tr("Evaluations rejected for limiter adjustment"), result.rejectedLimiterEvaluations, {}, 0);
    value(QObject::tr("Largest rejected moment adjustment"), result.maxLimiterAdjustmentNm, QStringLiteral("N m"));

    const auto attemptRows = [&](const QString& title, const A320TrimAttempt& attempt) {
        section = title;
        text(QObject::tr("Status"), attemptStatus(attempt));
        value(QObject::tr("Initial guesses"), attempt.starts, {}, 0);
        value(QObject::tr("Iterations across guesses"), attempt.iterations, {}, 0);
        if (!attempt.point)
            return;
        const auto& p = *attempt.point;
        value(QObject::tr("Angle of attack"), p.aoaDeg, QStringLiteral("deg"), 3);
        value(QObject::tr("Pitch attitude"), p.pitchDeg, QStringLiteral("deg"), 3);
        value(QObject::tr("Stabiliser trim"), p.trimDeg, QStringLiteral("deg"), 3);
        value(QObject::tr("Sustained elevator"), p.elevatorDeg, QStringLiteral("deg"), 3);
        value(QObject::tr("Linked throttle command"), p.throttlePercent, QStringLiteral("%"), 3);
        value(QObject::tr("Lift"), p.liftN, QStringLiteral("N"));
        value(QObject::tr("Drag"), p.dragN, QStringLiteral("N"));
        value(QObject::tr("Thrust"), p.thrustN, QStringLiteral("N"));
        text(QObject::tr("Sign convention"), QObject::tr("Forward force, upward normal force and nose-up moment are positive."));
        value(QObject::tr("Parallel force residual"), p.alongN, QStringLiteral("N"));
        value(QObject::tr("Normal force residual"), p.normalN, QStringLiteral("N"));
        value(QObject::tr("Pitch moment residual"), p.pitchNm, QStringLiteral("N m"));
        for (int i = 0; i < 2; ++i)
        {
            const QString side = i == 0 ? QObject::tr("Left") : QObject::tr("Right");
            value(QObject::tr("%1 engine commanded N1").arg(side), p.engineCommandedN1[i], QStringLiteral("%"));
            value(QObject::tr("%1 engine N1").arg(side), p.engineN1[i], QStringLiteral("%"));
            value(QObject::tr("%1 engine N2").arg(side), p.engineN2[i], QStringLiteral("%"));
            value(QObject::tr("%1 engine thrust").arg(side), p.engineThrustN[i], QStringLiteral("N"));
            value(QObject::tr("%1 engine available thrust").arg(side), p.engineAvailableThrustN[i], QStringLiteral("N"));
            value(QObject::tr("%1 wing pitch moment").arg(side), p.wingPitchNm[i], QStringLiteral("N m"));
            value(QObject::tr("%1 tail pitch moment").arg(side), p.tailPitchNm[i], QStringLiteral("N m"));
            value(QObject::tr("%1 engine pitch moment").arg(side), p.enginePitchNm[i], QStringLiteral("N m"));
        }
        if (attempt.audit)
        {
            const auto& audit = *attempt.audit;
            const auto& loads = audit.loads;
            const auto along = Vector3D(0, -std::sin(p.aoaDeg * radians), -std::cos(p.aoaDeg * radians));
            const auto normal = Vector3D(0, std::cos(p.aoaDeg * radians), -std::sin(p.aoaDeg * radians));
            section = QObject::tr("%1 · Reconciliation").arg(title);
            value(QObject::tr("Freestream density"), loads.density, QStringLiteral("kg/m³"), 5);
            value(QObject::tr("Freestream dynamic pressure"), loads.dynamicPressure, QStringLiteral("Pa"));
            const double qS = loads.dynamicPressure * referenceArea;
            if (qS > 0)
            {
                value(QObject::tr("Effective aircraft CL"), p.liftN / qS, {}, 4);
                value(QObject::tr("Effective aircraft CD"), p.dragN / qS, {}, 4);
            }
            value(QObject::tr("Left wing source planform"), audit.wingGeometryPlanformM2[0], QStringLiteral("m²"));
            value(QObject::tr("Right wing source planform"), audit.wingGeometryPlanformM2[1], QStringLiteral("m²"));
            vector(QObject::tr("Solver net body force"), loads.total.force, QStringLiteral("N"));
            vector(QObject::tr("Solver net body moment"), loads.total.moment, QStringLiteral("N m"));
            vector(QObject::tr("Integration force adjustment"), loads.integrationAdjustment.force, QStringLiteral("N"));
            vector(QObject::tr("Integration moment adjustment"), loads.integrationAdjustment.moment, QStringLiteral("N m"));
            vector(QObject::tr("Group-sum force residual"), loads.residual.force, QStringLiteral("N"));
            vector(QObject::tr("Group-sum moment residual"), loads.residual.moment, QStringLiteral("N m"));
            const auto unexplained = loads.residual - loads.integrationAdjustment;
            vector(QObject::tr("Unexplained force residual"), unexplained.force, QStringLiteral("N"));
            vector(QObject::tr("Unexplained moment residual"), unexplained.moment, QStringLiteral("N m"));
            double intrinsicMx = 0, forceArmMx = 0, otherMx = 0;
            for (std::size_t i = 0; i < loads.components.size(); ++i)
            {
                const auto& component = loads.components[i];
                intrinsicMx += component.intrinsicMoment.x;
                forceArmMx += component.wrench.moment.x - component.intrinsicMoment.x;
                if (i == static_cast<std::size_t>(ForceGroup::Fin) || i >= static_cast<std::size_t>(ForceGroup::GearDrag))
                    otherMx += component.wrench.moment.x;
            }
            value(QObject::tr("Pitch Mx outside wing, tail and engine groups"), otherMx, QStringLiteral("N m"));
            value(QObject::tr("Total intrinsic pitch Mx"), intrinsicMx, QStringLiteral("N m"));
            value(QObject::tr("Total force-arm pitch Mx"), forceArmMx, QStringLiteral("N m"));

            for (std::size_t i = 0; i < loads.components.size(); ++i)
            {
                const auto& group = loads.components[i];
                section = QStringLiteral("%1 · %2").arg(title, QString::fromLatin1(forceGroupNames[i]));
                vector(QObject::tr("Body force"), group.wrench.force, QStringLiteral("N"));
                vector(QObject::tr("Body moment about CG"), group.wrench.moment, QStringLiteral("N m"));
                value(QObject::tr("Normal force projection (lift axis)"), group.wrench.force * normal, QStringLiteral("N"));
                const double aft = -(group.wrench.force * along);
                value(QObject::tr("Aft force projection (drag axis)"), aft, QStringLiteral("N"));
                value(QObject::tr("Intrinsic Cm pitch Mx"), group.intrinsicMoment.x, QStringLiteral("N m"));
                value(QObject::tr("Force-arm pitch Mx"), group.wrench.moment.x - group.intrinsicMoment.x, QStringLiteral("N m"));
                if (i == static_cast<std::size_t>(ForceGroup::Fin))
                {
                    value(QObject::tr("Intrinsic fin yaw My"), group.intrinsicMoment.y, QStringLiteral("N m"));
                    value(QObject::tr("Force-arm fin yaw My"), group.wrench.moment.y - group.intrinsicMoment.y, QStringLiteral("N m"));
                }
                if (group.positionWeight > 0)
                    vector(QObject::tr("Representative force point from body origin"),
                           group.positionSum / group.positionWeight, QStringLiteral("m"));
                if (group.panels > 0)
                {
                    const double profile = -(group.profileDragForce * along);
                    const double induced = -(group.inducedDragForce * along);
                    const double control = -(group.controlDragForce * along);
                    value(QObject::tr("Profile drag projection"), profile, QStringLiteral("N"));
                    value(QObject::tr("Induced drag projection"), induced, QStringLiteral("N"));
                    value(QObject::tr("Incremental control-deflection drag projection"), control, QStringLiteral("N"));
                    value(QObject::tr("Lift projection onto drag axis"), aft - profile - induced - control, QStringLiteral("N"));
                    value(QObject::tr("Evaluated aerodynamic panels"), group.panels, {}, 0);
                    value(QObject::tr("Sum of panel areas"), group.area, QStringLiteral("m²"));
                    value(QObject::tr("Projected panel area (body XZ)"), group.projectedArea, QStringLiteral("m²"));
                    if (loads.dynamicPressure > 0)
                        value(QObject::tr("Effective q-weighted area"), group.dynamicPressureArea / loads.dynamicPressure, QStringLiteral("m²"));
                    if (group.area > 0)
                    {
                        value(QObject::tr("Area-weighted effective AoA"), group.aoaSum / group.area, QStringLiteral("deg"), 3);
                        vector(QObject::tr("Applied area-weighted downwash (body)"), group.wakeSum / group.area, QStringLiteral("m/s"));
                    }
                }
                else if (i == static_cast<std::size_t>(ForceGroup::GearDrag))
                    value(QObject::tr("Gear drag projection"), aft, QStringLiteral("N"));
            }
        }
        if (attempt.derivatives)
        {
            section = attempt.converged ? QObject::tr("%1 · Derivatives at equilibrium").arg(title)
                                        : QObject::tr("%1 · Derivatives at unsuccessful candidate").arg(title);
            const auto& derivatives = *attempt.derivatives;
            if (attempt.converged && result.nearOrBeyondStall)
                text(QObject::tr("Flight condition"), QObject::tr("Near/beyond the sampled lift peak or non-positive lift slope."));
            if (derivatives[0].value)
                text(QObject::tr("Local pitch slope"), *derivatives[0].value < 0 ? QObject::tr("Restoring") : QObject::tr("Non-restoring"));
            if (derivatives[1].value)
                text(QObject::tr("Local pitch-rate slope"), *derivatives[1].value < 0
                    ? QObject::tr("Opposes pitch rate") : QObject::tr("Does not oppose pitch rate"));
            text(QObject::tr("Interpretation"), QObject::tr("Local derivatives do not establish coupled dynamic stability."));
            for (const auto& d : derivatives)
                rows.push_back({section, QString::fromLatin1(d.label),
                    d.value ? QString::number(*d.value, 'g', 7) : QStringLiteral("—"),
                    d.value ? QString::number(*d.value, 'g', 17) : QString(), QString::fromLatin1(d.units),
                    QString::fromLatin1(d.input), QString::number(d.minusOffset, 'g', 12), QString::number(d.plusOffset, 'g', 12), {}});
        }
    };
    attemptRows(QObject::tr("Neutral elevator"), result.neutral);
    if (!result.neutral.converged && result.sustained.starts > 0)
        attemptRows(QObject::tr("Sustained elevator search"), result.sustained);

    for (const auto& sweep : result.sweeps)
    {
        const auto& condition = sweep.condition;
        section = QObject::tr("Sweep · %1 speed · %2").arg(
            sweep.speedCase == A320TrimCase::Cruise ? QObject::tr("cruise") : QObject::tr("approach"),
            configurationName(condition.configuration));
        text(QObject::tr("Fixed controls"), QObject::tr("Gear up, elevator and stabiliser neutral, flight idle, level path"));
        value(QObject::tr("Altitude"), condition.altitudeM, QStringLiteral("m"));
        value(QObject::tr("True airspeed"), condition.tasMps, QStringLiteral("m/s"));
        value(QObject::tr("Flaps"), condition.flapDeg, QStringLiteral("deg"));
        value(QObject::tr("Slats"), condition.slatDeg, QStringLiteral("deg"));
        if (sweep.peak)
        {
            value(QObject::tr("Sampled peak aircraft CL"), sweep.peak->cl, {}, 4);
            value(QObject::tr("Peak body AoA"), sweep.peak->aoaDeg, QStringLiteral("deg"));
            value(QObject::tr("Aerodynamic pitch moment at peak"), sweep.peak->aerodynamicPitchNm, QStringLiteral("N m"));
            if (sweep.speedCase == A320TrimCase::Approach)
            {
                text(QObject::tr("Stall estimate basis"), QObject::tr("Simulator only · gear-up, neutral controls, 1 g. Not VAPP."));
                for (const auto mass : {42800.0, 62500.0})
                    value(QObject::tr("Estimated stall IAS at %1 kg").arg(mass), a320EstimatedStallIas(sweep, mass),
                          QStringLiteral("kt"), 1);
                if (condition.massKg != 42800 && condition.massKg != 62500)
                    value(QObject::tr("Estimated stall IAS at test mass"),
                          a320EstimatedStallIas(sweep, condition.massKg), QStringLiteral("kt"), 1);
            }
        }
        else
            text(QObject::tr("Sampled peak"), QObject::tr("No resolved interior lift peak."));
        for (const auto& s : sweep.samples)
        {
            sweepAoA = QString::number(s.aoaDeg, 'g', 12);
            if (!s.point)
            {
                text(QObject::tr("Sample"), QObject::tr("Invalid force evaluation"));
                continue;
            }
            const double qS = s.qPa * referenceArea;
            value(QObject::tr("Wing lift"), s.wingLiftN, QStringLiteral("N"));
            value(QObject::tr("Wing drag"), s.wingDragN, QStringLiteral("N"));
            value(QObject::tr("Aircraft aerodynamic lift"), s.point->liftN, QStringLiteral("N"));
            value(QObject::tr("Aircraft aerodynamic drag"), s.point->dragN, QStringLiteral("N"));
            if (qS > 0)
            {
                value(QObject::tr("Wing CL"), s.wingLiftN / qS, {}, 4);
                value(QObject::tr("Wing CD"), s.wingDragN / qS, {}, 4);
                value(QObject::tr("Aircraft CL"), s.point->liftN / qS, {}, 4);
                value(QObject::tr("Aircraft CD"), s.point->dragN / qS, {}, 4);
            }
            value(QObject::tr("Profile drag projection"), s.profileDragN, QStringLiteral("N"));
            value(QObject::tr("Induced drag projection"), s.inducedDragN, QStringLiteral("N"));
            value(QObject::tr("Incremental control-deflection drag projection"), s.controlDragN, QStringLiteral("N"));
            value(QObject::tr("Aerodynamic pitch moment"), s.aerodynamicPitchNm, QStringLiteral("N m"));
        }
        sweepAoA.clear();
    }
    for (const auto& approach : result.approaches)
    {
        section = QObject::tr("Approach grid · %1 · %2 kt").arg(configurationName(approach.configuration))
            .arg(approach.iasKnots, 0, 'f', 1);
        text(QObject::tr("Status"), approach.converged ? QObject::tr("Converged")
            : approach.point ? QObject::tr("Not converged · candidate values") : QObject::tr("No valid candidate"));
        if (!approach.point)
            continue;
        const auto& p = *approach.point;
        value(QObject::tr("Body AoA"), p.aoaDeg, QStringLiteral("deg"));
        value(QObject::tr("Pitch attitude"), p.pitchDeg, QStringLiteral("deg"));
        value(QObject::tr("Stabiliser trim"), p.trimDeg, QStringLiteral("deg"));
        value(QObject::tr("Sustained elevator"), p.elevatorDeg, QStringLiteral("deg"));
        value(QObject::tr("Net pitch residual"), p.pitchNm, QStringLiteral("N m"));
        value(QObject::tr("Flight-path force residual"), p.alongN, QStringLiteral("N"));
        value(QObject::tr("Normal force residual"), p.normalN, QStringLiteral("N"));
        value(QObject::tr("Combined thrust"), p.thrustN, QStringLiteral("N"));
        value(QObject::tr("Left engine N1"), p.engineN1[0], QStringLiteral("%"));
        value(QObject::tr("Right engine N1"), p.engineN1[1], QStringLiteral("%"));
        value(QObject::tr("Combined wing pitch moment"), p.wingPitchNm[0] + p.wingPitchNm[1], QStringLiteral("N m"));
        value(QObject::tr("Combined tail pitch moment"), p.tailPitchNm[0] + p.tailPitchNm[1], QStringLiteral("N m"));
        const auto& sweep = result.sweeps[1 + approach.configuration];
        if (sweep.peak)
        {
            value(QObject::tr("AoA margin to fixed-control peak"), sweep.peak->aoaDeg - p.aoaDeg, QStringLiteral("deg"));
            value(QObject::tr("IAS margin to 1 g stall estimate"),
                  approach.iasKnots - a320EstimatedStallIas(sweep, sweep.condition.massKg), QStringLiteral("kt"));
        }
    }
    return rows;
}

QString field(QString text)
{
    return QLatin1Char('"') + text.replace(QLatin1Char('"'), QStringLiteral("\"\"")) + QLatin1Char('"');
}
}

A320CalibrationPanel::A320CalibrationPanel(std::function<QString()> directory, ApplyTrim applyTrim)
    : _directory(std::move(directory)),
      _applyTrim(std::move(applyTrim)),
      _mass(new QDoubleSpinBox(this)),
      _approachIas(new QDoubleSpinBox(this)),
      _approachConfiguration(new QComboBox(this)),
      _cruise(new QPushButton(tr("Run Cruise Trim Test"), this)),
      _approach(new QPushButton(tr("Run Approach Trim Test"), this)),
      _export(new QPushButton(tr("Export CSV"), this)),
      _apply(new QPushButton(tr("Apply Trim Solution"), this)),
      _runDynamics(new QPushButton(tr("Run Dynamic Test"), this)),
      _placeOnIls(new QCheckBox(tr("Place on selected ILS"), this)),
      _recordDynamics(new QCheckBox(tr("Save native BIN"), this)),
      _dynamicCase(new QComboBox(this)),
      _disturbance(new QComboBox(this)),
      _status(new QLabel(this)),
      _dynamicStatus(new QPlainTextEdit(this)),
      _poll(new QTimer(this)),
      _results(new QTreeWidget(this))
{
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(16, 14, 16, 14);
    auto* controls = new QGridLayout;
    auto* label = new QLabel(tr("A320 test mass"), this);
    label->setBuddy(_mass);
    _mass->setRange(1000, 200000);
    _mass->setDecimals(1);
    _mass->setSingleStep(100);
    _mass->setValue(42800);
    _mass->setSuffix(tr(" kg"));
    controls->addWidget(label, 0, 0);
    controls->addWidget(_mass, 0, 1);
    auto* approachLabel = new QLabel(tr("Approach test IAS"), this);
    approachLabel->setBuddy(_approachIas);
    _approachIas->setRange(a320MinApproachIasKnots, a320MaxApproachIasKnots);
    _approachIas->setDecimals(1);
    _approachIas->setValue(a320DefaultApproachIasKnots);
    _approachIas->setSuffix(tr(" kt"));
    _approachIas->setToolTip(tr("Also sets the low-speed sweep IAS. Cruise remains FL380 / Mach 0.78."));
    controls->addWidget(approachLabel, 1, 0);
    controls->addWidget(_approachIas, 1, 1);
    auto* configLabel = new QLabel(tr("Approach configuration"), this);
    configLabel->setBuddy(_approachConfiguration);
    for (int index = 0; index < static_cast<int>(A320HighLiftReference::configurations.size()); ++index)
        _approachConfiguration->addItem(configurationName(index));
    _approachConfiguration->setCurrentIndex(a320DefaultApproachConfiguration);
    _approachConfiguration->setToolTip(tr("Selects the detailed approach test. The grid also runs all configurations at the selected IAS ±5 kt."));
    controls->addWidget(configLabel, 2, 0);
    controls->addWidget(_approachConfiguration, 2, 1);
    controls->setColumnStretch(2, 1);
    controls->addWidget(_cruise, 3, 0);
    controls->addWidget(_approach, 3, 1);
    controls->addWidget(_export, 3, 2, Qt::AlignRight);
    controls->addWidget(_apply, 4, 0);
    controls->addWidget(_placeOnIls, 4, 1, 1, 2);
    for (const auto test : {A320DynamicCase::Cruise62500, A320DynamicCase::Approach62500, A320DynamicCase::Approach42800})
        _dynamicCase->addItem(tr(a320DynamicCaseName(test)), static_cast<int>(test));
    for (const auto disturbance : {A320Disturbance::None, A320Disturbance::PositiveAoA, A320Disturbance::NegativeAoA,
                                  A320Disturbance::ElevatorPulse, A320Disturbance::PitchRate, A320Disturbance::Airspeed})
        _disturbance->addItem(tr(a320DisturbanceName(disturbance)), static_cast<int>(disturbance));
    auto* dynamicLabel = new QLabel(tr("Dynamic test preset"), this);
    dynamicLabel->setBuddy(_dynamicCase);
    controls->addWidget(dynamicLabel, 5, 0);
    controls->addWidget(_dynamicCase, 5, 1, 1, 2);
    auto* disturbanceLabel = new QLabel(tr("Disturbance"), this);
    disturbanceLabel->setBuddy(_disturbance);
    controls->addWidget(disturbanceLabel, 6, 0);
    controls->addWidget(_disturbance, 6, 1);
    controls->addWidget(_runDynamics, 6, 2);
    controls->addWidget(_recordDynamics, 7, 1);
    _runDynamics->setToolTip(tr("Runs 180 seconds of cruise or up to 60 seconds of approach and saves a timestamped CSV."));
    _apply->setToolTip(tr("Initialise the focused live A320 from the converged result and pause."));
    layout->addLayout(controls);
    _status->setWordWrap(true);
    _status->setTextFormat(Qt::PlainText);
    layout->addWidget(_status);
    _dynamicStatus->setReadOnly(true);
    _dynamicStatus->setMaximumHeight(120);
    _dynamicStatus->hide();
    layout->addWidget(_dynamicStatus);
    _results->setHeaderLabels({tr("Quantity"), tr("Result"), tr("Units"), tr("Perturbation / sweep AoA")});
    _results->header()->setSectionResizeMode(QHeaderView::Stretch);
    _results->header()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    _results->setAlternatingRowColors(true);
    _results->setStyleSheet("QTreeWidget { alternate-background-color: #1a2a3a; }");
    layout->addWidget(_results, 1);
    setBusy(false);
    setStatus(tr("Isolated still-air tests. Convergence requires residuals within 25 N along and normal to the flight path, and 100 N·m in pitch."), "#a1b4c6");
    _poll->setInterval(50);
    connect(_cruise, &QPushButton::clicked, this, [this] { start(A320TrimCase::Cruise); });
    connect(_approach, &QPushButton::clicked, this, [this] { start(A320TrimCase::Approach); });
    connect(_export, &QPushButton::clicked, this, [this] { exportCsv(); });
    connect(_apply, &QPushButton::clicked, this, [this] { this->applyTrim(); });
    connect(_runDynamics, &QPushButton::clicked, this, [this] { startDynamics(); });
    connect(_poll, &QTimer::timeout, this, [this] {
        if (_dynamicRun.valid())
            finishDynamics();
        else
            finish();
    });
}

void A320CalibrationPanel::start(A320TrimCase test)
{
    if (_run.valid() || _dynamicRun.valid())
        return;
    const double mass = _mass->value();
    const double approachIas = _approachIas->value();
    const int approachConfiguration = _approachConfiguration->currentIndex();
    try
    {
        auto solver = std::make_unique<A320TrimSolver>();
        _run = std::async(std::launch::async, [solver = std::move(solver), test, mass, approachIas, approachConfiguration] {
            return solver->solve(test, mass, approachIas, approachConfiguration);
        });
    }
    catch (const std::exception& error)
    {
        setStatus(tr("Could not start the trim test. %1").arg(QString::fromUtf8(error.what())), "#ff8790");
        return;
    }
    _result.reset();
    _results->clear();
    setBusy(true);
    setStatus(tr("Evaluating the isolated A320…"), "#f7b972");
    _poll->start();
}

void A320CalibrationPanel::finish()
{
    if (!_run.valid() || _run.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        return;
    _poll->stop();
    try
    {
        _result = _run.get();
    }
    catch (const std::exception& error)
    {
        setBusy(false);
        setStatus(tr("Trim test failed. %1").arg(QString::fromUtf8(error.what())), "#ff8790");
        return;
    }
    showResult();
    setBusy(false);
}

void A320CalibrationPanel::setBusy(bool busy)
{
    for (auto* widget : std::array<QWidget*, 9>{_mass, _approachIas, _approachConfiguration,
            _cruise, _approach, _runDynamics, _dynamicCase, _disturbance, _recordDynamics})
        widget->setEnabled(!busy);
    _export->setEnabled(!busy && _result.has_value());
    const bool applicable = !busy && _result && (_result->neutral.converged || _result->sustained.converged);
    _apply->setEnabled(applicable);
    _placeOnIls->setEnabled(applicable && _result->test == A320TrimCase::Approach);
}

void A320CalibrationPanel::applyTrim()
{
    if (!_result || _run.valid() || _dynamicRun.valid())
        return;
    const auto& attempt = _result->neutral.converged ? _result->neutral : _result->sustained;
    if (!attempt.converged || !attempt.point)
        return;
    const bool ils = _result->test == A320TrimCase::Approach && _placeOnIls->isChecked();
    const auto error = _applyTrim(_result->condition, *attempt.point, ils);
    setStatus(error.isEmpty() ? tr("Trim applied. Simulator paused. Press R in the simulator to resume.") : error,
              error.isEmpty() ? "#7cdfb1" : "#ff8790");
}

void A320CalibrationPanel::startDynamics()
{
    if (_run.valid() || _dynamicRun.valid())
        return;
    _dynamicStatus->show();
    try
    {
        const auto test = static_cast<A320DynamicCase>(_dynamicCase->currentData().toInt());
        const auto disturbance = static_cast<A320Disturbance>(_disturbance->currentData().toInt());
        const auto directory = _directory();
        const bool replay = _recordDynamics->isChecked();
        auto solver = std::make_unique<A320TrimSolver>();
        _dynamicRun = std::async(std::launch::async,
            [solver = std::move(solver), test, disturbance, directory, replay] {
                return solver->runDynamics(test, disturbance, directory, replay);
            });
    }
    catch (const std::exception& error)
    {
        _dynamicStatus->setPlainText(tr("Could not start dynamic test. %1").arg(QString::fromUtf8(error.what())));
        return;
    }
    _dynamicStatus->setPlainText(tr("Solving trim and integrating the isolated A320…"));
    setBusy(true);
    _poll->start();
}

void A320CalibrationPanel::finishDynamics()
{
    if (_dynamicRun.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        return;
    _poll->stop();
    try
    {
        const auto result = _dynamicRun.get();
        QStringList details;
        if (!result.summary.isEmpty())
            details << result.summary;
        if (!result.csvPath.isEmpty())
            details << tr("CSV — %1").arg(QDir::toNativeSeparators(result.csvPath));
        if (!result.replayPath.isEmpty())
            details << tr("BIN — %1").arg(QDir::toNativeSeparators(result.replayPath));
        if (!result.error.isEmpty())
            details << result.error;
        _dynamicStatus->setPlainText(details.join(QLatin1Char('\n')));
    }
    catch (const std::exception& error)
    {
        _dynamicStatus->setPlainText(tr("Dynamic test failed. %1").arg(QString::fromUtf8(error.what())));
    }
    setBusy(false);
}

void A320CalibrationPanel::showResult()
{
    const auto& r = *_result;
    const auto& solution = r.neutral.converged ? r.neutral : r.sustained;
    if (!r.error.empty())
        setStatus(QString::fromStdString(r.error), "#ff8790");
    else if (!solution.converged)
        setStatus(tr("No equilibrium found within the search limits. Best residuals are shown below."), "#f7b972");
    else if (r.nearOrBeyondStall || solution.saturated)
        setStatus(tr("Equilibrium found. Review the flagged stall margin or search limit before using this result."), "#f7b972");
    else if (!r.neutral.converged)
        setStatus(tr("A sustained elevator solution converged. The neutral-elevator search did not converge."), "#f7b972");
    else
        setStatus(tr("Neutral-elevator trim converged."), "#7cdfb1");

    QString section;
    QTreeWidgetItem* parent = nullptr;
    for (const auto& entry : resultRows(r))
    {
        if (!parent || entry.section != section)
        {
            section = entry.section;
            parent = new QTreeWidgetItem(_results, QStringList{section});
            parent->setFirstColumnSpanned(true);
            parent->setExpanded(!section.startsWith(tr("Sweep ·")) && !section.startsWith(tr("Approach grid ·")));
        }
        const auto perturbation = !entry.sweepAoA.isEmpty() ? tr("AoA %1°").arg(entry.sweepAoA)
            : entry.input.isEmpty() ? QString() : tr("%1 / %2 %3").arg(entry.low, entry.high, entry.input);
        auto* item = new QTreeWidgetItem(parent, {entry.quantity, entry.display, entry.unit, perturbation});
        item->setToolTip(0, entry.quantity);
        item->setToolTip(1, entry.display);
        item->setToolTip(3, perturbation);
        if (!entry.unit.isEmpty())
        {
            item->setTextAlignment(1, Qt::AlignRight | Qt::AlignVCenter);
            item->setForeground(1, QColor(105, 219, 234));
        }
    }
}

void A320CalibrationPanel::exportCsv()
{
    if (!_result)
        return;
    const QDir dir(_directory());
    if (!dir.mkpath(QStringLiteral(".")))
    {
        setStatus(tr("Could not create the FlightDiagnostics folder."), "#ff8790");
        return;
    }
    const auto stamp = QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss"));
    const auto stem = QStringLiteral("A320_Trim_%1_%2").arg(
        _result->test == A320TrimCase::Cruise ? QStringLiteral("Cruise") : QStringLiteral("Approach"), stamp);
    QFile csv;
    for (int attempt = 0; attempt < 100; ++attempt)
    {
        const auto name = attempt == 0 ? stem : stem + QLatin1Char('_') + QString::number(attempt);
        csv.setFileName(dir.filePath(name + QStringLiteral(".csv")));
        if (csv.open(QIODevice::WriteOnly | QIODevice::NewOnly | QIODevice::Text))
            break;
        if (!QFileInfo::exists(csv.fileName()))
            break;
    }
    if (!csv.isOpen())
    {
        setStatus(tr("Could not create the trim CSV. %1").arg(csv.errorString()), "#ff8790");
        return;
    }
    bool saved;
    {
        QTextStream output(&csv);
        output << "section,quantity,value,unit,perturbation_input,minus_offset,plus_offset,sweep_aoa_deg\n";
        for (const auto& row : resultRows(*_result))
            output << field(row.section) << ',' << field(row.quantity) << ',' << field(row.raw) << ','
                   << field(row.unit) << ',' << field(row.input) << ',' << row.low << ',' << row.high << ',' << row.sweepAoA << '\n';
        output.flush();
        saved = output.status() == QTextStream::Ok && csv.flush();
    }
    csv.close();
    if (!saved)
    {
        csv.remove();
        setStatus(tr("Could not write the trim CSV."), "#ff8790");
        return;
    }
    _export->setToolTip(QDir::toNativeSeparators(csv.fileName()));
    setStatus(tr("Saved %1").arg(QFileInfo(csv.fileName()).fileName()), "#7cdfb1");
}

void A320CalibrationPanel::setStatus(const QString& message, const char* color)
{
    _status->setStyleSheet(QStringLiteral("color: %1").arg(QString::fromLatin1(color)));
    _status->setText(message);
}
