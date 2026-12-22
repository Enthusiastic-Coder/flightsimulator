#include "A320CalibrationPanel.h"

#include <QColor>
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
#include <chrono>
#include <exception>
#include <utility>
#include <vector>

namespace
{
struct CalibrationRow
{
    QString section, quantity, display, raw, unit, input, low, high;
};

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
    const auto value = [&](const QString& name, double number, const QString& unit = {}, int places = 2) {
        rows.push_back({section, name, QString::number(number, 'f', places), QString::number(number, 'g', 17), unit, {}, {}, {}});
    };
    const auto text = [&](const QString& name, const QString& reading) {
        rows.push_back({section, name, reading, reading, {}, {}, {}, {}});
    };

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
    text(QObject::tr("Configuration"), c.configuration == 0 ? QObject::tr("Clean") : QObject::tr("CONF 3"));
    value(QObject::tr("Flaps"), c.flapDeg, QStringLiteral("deg"));
    value(QObject::tr("Slats"), c.slatDeg, QStringLiteral("deg"));
    text(QObject::tr("Landing gear"), c.gearDown ? QObject::tr("Extended") : QObject::tr("Retracted"));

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
            value(QObject::tr("%1 engine N1").arg(side), p.engineN1[i], QStringLiteral("%"));
            value(QObject::tr("%1 engine N2").arg(side), p.engineN2[i], QStringLiteral("%"));
            value(QObject::tr("%1 engine thrust").arg(side), p.engineThrustN[i], QStringLiteral("N"));
            value(QObject::tr("%1 wing pitch moment").arg(side), p.wingPitchNm[i], QStringLiteral("N m"));
            value(QObject::tr("%1 tail pitch moment").arg(side), p.tailPitchNm[i], QStringLiteral("N m"));
            value(QObject::tr("%1 engine pitch moment").arg(side), p.enginePitchNm[i], QStringLiteral("N m"));
        }
    };
    attemptRows(QObject::tr("Neutral elevator"), result.neutral);
    if (!result.neutral.converged && result.sustained.starts > 0)
        attemptRows(QObject::tr("Sustained elevator search"), result.sustained);

    if (result.neutral.converged || result.sustained.converged)
    {
        section = QObject::tr("Local stability derivatives");
        if (result.nearOrBeyondStall)
            text(QObject::tr("Flight condition"), QObject::tr("Near/beyond reference stall or non-positive lift slope. Interpret the equilibrium with caution."));
        if (result.derivatives[0].value)
            text(QObject::tr("Static pitch response"), *result.derivatives[0].value < 0
                ? QObject::tr("Restoring") : QObject::tr("Non-restoring"));
        if (result.derivatives[1].value)
            text(QObject::tr("Local pitch-rate response"), *result.derivatives[1].value < 0
                ? QObject::tr("Opposes pitch rate") : QObject::tr("Does not oppose pitch rate"));
        text(QObject::tr("Dynamic stability"), QObject::tr("Phugoid and short-period modes require a coupled dynamic analysis."));
        for (const auto& d : result.derivatives)
            rows.push_back({section, QString::fromLatin1(d.label),
                d.value ? QString::number(*d.value, 'g', 7) : QStringLiteral("—"),
                d.value ? QString::number(*d.value, 'g', 17) : QString(), QString::fromLatin1(d.units),
                QString::fromLatin1(d.input), QString::number(d.minusOffset, 'g', 12), QString::number(d.plusOffset, 'g', 12)});
    }
    return rows;
}

QString field(QString text)
{
    return QLatin1Char('"') + text.replace(QLatin1Char('"'), QStringLiteral("\"\"")) + QLatin1Char('"');
}
}

A320CalibrationPanel::A320CalibrationPanel(std::function<QString()> directory)
    : _directory(std::move(directory)),
      _mass(new QDoubleSpinBox(this)),
      _cruise(new QPushButton(tr("Run Cruise Trim Test"), this)),
      _approach(new QPushButton(tr("Run Approach Trim Test"), this)),
      _export(new QPushButton(tr("Export CSV"), this)),
      _status(new QLabel(this)),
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
    controls->setColumnStretch(2, 1);
    controls->addWidget(_cruise, 1, 0);
    controls->addWidget(_approach, 1, 1);
    controls->addWidget(_export, 1, 2, Qt::AlignRight);
    layout->addLayout(controls);
    _status->setWordWrap(true);
    _status->setTextFormat(Qt::PlainText);
    layout->addWidget(_status);
    _results->setHeaderLabels({tr("Quantity"), tr("Result"), tr("Units"), tr("Perturbation offsets")});
    _results->header()->setSectionResizeMode(QHeaderView::Stretch);
    _results->header()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    _results->setAlternatingRowColors(true);
    _results->setStyleSheet("QTreeWidget { alternate-background-color: #1a2a3a; }");
    layout->addWidget(_results, 1);
    _export->setEnabled(false);
    setStatus(tr("Isolated still-air tests. Convergence requires residuals within 25 N along and normal to the flight path, and 100 N·m in pitch."), "#a1b4c6");
    _poll->setInterval(50);
    connect(_cruise, &QPushButton::clicked, this, [this] { start(A320TrimCase::Cruise); });
    connect(_approach, &QPushButton::clicked, this, [this] { start(A320TrimCase::Approach); });
    connect(_export, &QPushButton::clicked, this, [this] { exportCsv(); });
    connect(_poll, &QTimer::timeout, this, [this] { finish(); });
}

void A320CalibrationPanel::start(A320TrimCase test)
{
    if (_run.valid())
        return;
    const double mass = _mass->value();
    try
    {
        auto solver = std::make_unique<A320TrimSolver>();
        _run = std::async(std::launch::async, [solver = std::move(solver), test, mass] {
            return solver->solve(test, mass);
        });
    }
    catch (const std::exception& error)
    {
        setStatus(tr("Could not start the trim test. %1").arg(QString::fromUtf8(error.what())), "#ff8790");
        return;
    }
    _result.reset();
    _results->clear();
    _mass->setEnabled(false);
    _cruise->setEnabled(false);
    _approach->setEnabled(false);
    _export->setEnabled(false);
    setStatus(tr("Evaluating the isolated A320…"), "#f7b972");
    _poll->start();
}

void A320CalibrationPanel::finish()
{
    if (!_run.valid() || _run.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        return;
    _poll->stop();
    _mass->setEnabled(true);
    _cruise->setEnabled(true);
    _approach->setEnabled(true);
    try
    {
        _result = _run.get();
    }
    catch (const std::exception& error)
    {
        setStatus(tr("Trim test failed. %1").arg(QString::fromUtf8(error.what())), "#ff8790");
        return;
    }
    showResult();
    _export->setEnabled(true);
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
            parent->setExpanded(true);
        }
        const auto perturbation = entry.input.isEmpty() ? QString()
            : tr("%1 / %2 %3").arg(entry.low, entry.high, entry.input);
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
        output << "section,quantity,value,unit,perturbation_input,minus_offset,plus_offset\n";
        for (const auto& row : resultRows(*_result))
            output << field(row.section) << ',' << field(row.quantity) << ',' << field(row.raw) << ','
                   << field(row.unit) << ',' << field(row.input) << ',' << row.low << ',' << row.high << '\n';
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
