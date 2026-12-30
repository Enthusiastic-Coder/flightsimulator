#include "stdafx.h"
#include "FlightCalibrationPanel.h"
#include "QtSimulatorWindow.h"
#include <QCheckBox>
#include <QDateTime>
#include <QComboBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QRegularExpression>
#include <QSignalBlocker>
#include <QStringList>
#include <QTextStream>
#include <QTimer>
#include <QVBoxLayout>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

using namespace FlightCalibration;

namespace
{
QString tag(const Input& p)
{
    return QStringLiteral("%1 kg · %2 ft · %3 %4 · %5")
        .arg(p.massKg,0,'f',0).arg(p.altitudeFt,0,'f',0).arg(p.speed,0,'f',p.speed < 1 ? 3 : 0)
        .arg(p.test==A320TrimCase::Approach ? QStringLiteral("IAS kt") :
             profile(p.aircraft).machCruise ? QStringLiteral("Mach") : QStringLiteral("TAS kt"),
             QString::fromLatin1(profile(p.aircraft).configurations[p.configuration].label));
}
QString formatCalibrationValue(std::optional<double> value, int precision = 2)
{
    return value ? QString::number(*value,'f',precision) : QStringLiteral("—");
}
std::vector<double> numbers(const QString& text)
{
    std::vector<double> result;
    for (const auto& part : text.split(QRegularExpression(QStringLiteral("[,\\s]+")),Qt::SkipEmptyParts))
    {
        bool ok = false;
        const double value = part.toDouble(&ok);
        if (!ok || !std::isfinite(value))
            return {};
        result.push_back(value);
    }
    return result;
}
}

FlightCalibrationPanel::FlightCalibrationPanel(Aircraft aircraft, std::function<QString()> directory,
    QtSimulatorWindow& simulator, QWidget* parent)
    : QWidget(parent), _aircraft(aircraft), _directory(std::move(directory)), _simulator(simulator),
      _controls(new QWidget(this)), _test(new QComboBox), _preset(new QComboBox),
      _configuration(new QComboBox), _disturbance(new QComboBox), _mass(new QDoubleSpinBox),
      _altitude(new QDoubleSpinBox), _speed(new QDoubleSpinBox), _ils(new QCheckBox(tr("Place approach trim on selected ILS"))),
      _record(new QCheckBox(tr("Save native BIN with dynamic CSV"))), _batchMass(new QLineEdit),
      _batchAltitude(new QLineEdit), _batchSpeed(new QLineEdit), _report(new QPlainTextEdit(this)),
      _apply(new QPushButton(tr("Apply Trim Solution"))), _export(new QPushButton(tr("Export CSV"))),
      _poll(new QTimer(this))
{
    const auto& settings = profile(_aircraft);
    auto* layout = new QVBoxLayout(this);
    auto* controls = new QVBoxLayout(_controls);
    controls->setContentsMargins(0,0,0,0);
    auto* description = new QLabel(settings.independentTrim
        ? tr("Four Trent 970 engines. Stabiliser trim with neutral elevator. Test masses use the existing inertia tensor.")
        : tr("IO-550-N with governed propeller and fixed gear. Manual trim sets the elevator neutral position."));
    description->setWordWrap(true);
    controls->addWidget(description);

    auto* definitions = new QGridLayout;
    controls->addLayout(definitions);
    auto add = [&](int row,int column,const QString& name,QWidget* widget) {
        auto* label = new QLabel(name);
        label->setBuddy(widget);
        definitions->addWidget(label,row,2*column);
        definitions->addWidget(widget,row,2*column+1);
    };
    _test->addItems({tr("Cruise"),tr("Approach")});
    _mass->setRange(settings.minimumMass,settings.maximumMass);
    _mass->setDecimals(1);
    _mass->setSingleStep(settings.independentTrim ? 1000 : 25);
    _mass->setSuffix(tr(" kg"));
    _altitude->setDecimals(0);
    _altitude->setRange(300,settings.machCruise ? 45000 : 17500);
    _altitude->setSingleStep(100);
    _altitude->setSuffix(tr(" ft MSL"));
    for (const auto& c : settings.configurations)
        _configuration->addItem(QString::fromLatin1(c.label));
    for (const auto d : {A320Disturbance::None,A320Disturbance::PositiveAoA,A320Disturbance::NegativeAoA,
                         A320Disturbance::ElevatorPulse,A320Disturbance::PitchRate,A320Disturbance::Airspeed,
                         A320Disturbance::Roll,A320Disturbance::RudderPulse})
        _disturbance->addItem(QString::fromLatin1(a320DisturbanceName(d)),static_cast<int>(d));
    add(0,0,tr("Condition"),_test);
    add(0,1,tr("Preset"),_preset);
    add(1,0,tr("Test mass"),_mass);
    add(1,1,tr("Altitude"),_altitude);
    add(2,0,tr("Speed"),_speed);
    add(2,1,tr("Configuration"),_configuration);
    add(3,0,tr("Disturbance"),_disturbance);
    definitions->addWidget(_record,3,2,1,2);
    auto* batch = new QGridLayout;
    controls->addLayout(batch);
    _batchMass->setPlaceholderText(tr("Masses in kg"));
    _batchAltitude->setPlaceholderText(tr("Altitudes in ft"));
    _batchSpeed->setPlaceholderText(tr("Speeds in the selected units"));
    batch->addWidget(_batchMass,0,0);
    batch->addWidget(_batchAltitude,0,1);
    batch->addWidget(_batchSpeed,0,2);
    auto* batchHelp = new QLabel(tr("Batch fields accept comma-separated lists. Leave all three blank to run the selected condition’s preset matrix."));
    batchHelp->setWordWrap(true);
    batch->addWidget(batchHelp,1,0,1,3);
    auto* actions = new QGridLayout;
    controls->addLayout(actions);
    const auto action = [&](const QString& label,int row,int column,auto run) {
        auto* button = new QPushButton(label);
        actions->addWidget(button,row,column);
        connect(button,&QPushButton::clicked,this,run);
    };
    const auto runTrim = [this](A320TrimCase test) {
        _test->setCurrentIndex(test==A320TrimCase::Cruise ? 0 : 1);
        start(Job::Trim);
    };
    action(tr("Run Cruise Trim Test"),0,0,[runTrim]{ runTrim(A320TrimCase::Cruise); });
    action(tr("Run Approach Trim Test"),0,1,[runTrim]{ runTrim(A320TrimCase::Approach); });
    action(tr("Run Aerodynamic Sweep"),0,2,[this]{start(Job::Sweep);});
    action(tr("Run Dynamic Test"),1,0,[this]{start(Job::Dynamics);});
    action(tr("Run Trim Batch"),1,1,[this]{start(Job::Batch);});
    actions->addWidget(_export,1,2);
    actions->addWidget(_apply,2,0);
    actions->addWidget(_ils,2,1,1,2);
    if (_aircraft==Aircraft::SR22)
        action(tr("Run All SR22 Tests"),3,0,[this]{start(Job::SR22Suite);});
    else
        action(tr("Run Airbus autothrust tests"),3,0,[this] {
            const auto path=QDir(_directory()).absoluteFilePath(
                "AirbusAutothrustStage3_"+QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz"));
            const bool started=QProcess::startDetached(QCoreApplication::applicationFilePath(),
                                                      {"--autothrust-matrix",path});
            _report->appendPlainText(started ?
                tr("Independent A320 and A380 batch started. Inspect Cases.csv after exit in %1").arg(path) :
                tr("Could not launch the autothrust batch."));
        });
    layout->addWidget(_controls);
    _report->setReadOnly(true);
    _report->setPlaceholderText(tr("Simulator calibration only. Speeds and stall estimates are not approved operating guidance."));
    layout->addWidget(_report,1);

    connect(_test,&QComboBox::currentIndexChanged,this,[this]{refreshPresets();});
    connect(_preset,&QComboBox::currentIndexChanged,this,[this](int index){
        if (index >= 0) setPreset(_presets[index]);
    });
    connect(_apply,&QPushButton::clicked,this,[this] {
        if (!_result || !_result->applicable()) return;
        const auto error = _simulator.applyFlightCalibration(*_result,
            _result->input.test==A320TrimCase::Approach && _ils->isChecked());
        if (!error.isEmpty())
            _report->appendPlainText(error);
        else
        {
            _report->appendPlainText(tr("Trim applied. Simulator paused. Press R in the main window to resume."));
        }
    });
    connect(_export,&QPushButton::clicked,this,[this] {
        if (!_result) return;
        QString error;
        const auto path = FlightCalibration::exportCsv(*_result,_directory(),error);
        _report->appendPlainText(path.isEmpty() ? error : tr("CSV written to %1").arg(QDir::toNativeSeparators(path)));
    });
    _poll->setInterval(100);
    connect(_poll,&QTimer::timeout,this,[this] {
        if (_task.valid() && _task.wait_for(std::chrono::seconds(0))==std::future_status::ready)
            finish();
        if (!_task.valid())
            _poll->stop();
    });
    refreshPresets();
    updateButtons();
}

void FlightCalibrationPanel::refreshPresets()
{
    const auto test = _test->currentIndex()==0 ? A320TrimCase::Cruise : A320TrimCase::Approach;
    const bool mach = test==A320TrimCase::Cruise && profile(_aircraft).machCruise;
    _speed->setDecimals(mach ? 3 : 1);
    _speed->setRange(mach ? .4 : 45,mach ? .94 : 240);
    _speed->setSingleStep(mach ? .01 : 5);
    _speed->setSuffix(mach ? tr(" Mach") : test==A320TrimCase::Cruise ? tr(" kt TAS") : tr(" kt IAS"));
    _configuration->setEnabled(test==A320TrimCase::Approach);
    _presets = presets(_aircraft,test);
    const QSignalBlocker block(_preset);
    _preset->clear();
    for (const auto& definition : _presets)
        _preset->addItem(tag(definition));
    setPreset(_presets.front());
}

void FlightCalibrationPanel::setPreset(const Input& preset)
{
    _mass->setValue(preset.massKg);
    _altitude->setValue(preset.altitudeFt);
    _speed->setValue(preset.speed);
    _configuration->setCurrentIndex(preset.configuration);
}

Input FlightCalibrationPanel::input() const
{
    return {_aircraft,_test->currentIndex()==0 ? A320TrimCase::Cruise : A320TrimCase::Approach,
            _mass->value(),_altitude->value(),_speed->value(),_configuration->currentIndex()};
}

void FlightCalibrationPanel::start(Job job)
{
    if (_task.valid())
        return;
    const auto condition = input();
    const auto directory = _directory();
    const auto disturbance = static_cast<A320Disturbance>(_disturbance->currentData().toInt());
    const bool record = _record->isChecked();
    std::vector<Input> batch;
    if (job==Job::Batch)
    {
        if (_batchMass->text().trimmed().isEmpty() && _batchAltitude->text().trimmed().isEmpty() &&
            _batchSpeed->text().trimmed().isEmpty())
            batch = _presets;
        else
        {
            const auto masses = _batchMass->text().trimmed().isEmpty() ? std::vector<double>{condition.massKg} : numbers(_batchMass->text());
            const auto altitudes = _batchAltitude->text().trimmed().isEmpty() ? std::vector<double>{condition.altitudeFt} : numbers(_batchAltitude->text());
            const auto speeds = _batchSpeed->text().trimmed().isEmpty() ? std::vector<double>{condition.speed} : numbers(_batchSpeed->text());
            if (masses.empty() || altitudes.empty() || speeds.empty() ||
                masses.size()*altitudes.size()*speeds.size()>120)
            {
                _report->setPlainText(tr("Enter valid numeric batch values, up to 120 combinations."));
                return;
            }
            for (double mass : masses)
                for (double altitude : altitudes)
                    for (double speed : speeds)
                        batch.push_back({condition.aircraft,condition.test,mass,altitude,speed,condition.configuration});
        }
    }
    try
    {
        _task = std::async(std::launch::async,[=] {
            Outcome out;
            if (job==Job::Dynamics)
            {
                const auto r = FlightCalibration::dynamics(condition,disturbance,directory,record);
                QStringList detail{r.summary,r.error};
                if (!r.csvPath.isEmpty()) detail << QStringLiteral("CSV: ") + QDir::toNativeSeparators(r.csvPath);
                if (!r.replayPath.isEmpty()) detail << QStringLiteral("BIN: ") + QDir::toNativeSeparators(r.replayPath);
                detail.removeAll(QString());
                out.message = detail.join(QLatin1Char('\n'));
            }
            else if (job==Job::SR22Suite)
            {
                const auto folder=QDir(directory).filePath(QStringLiteral("SR22Stage2Calibration_")+
                    QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss_zzz")));
                const int status=FlightCalibration::runSR22Calibration(folder);
                out.message=(status==0 ? tr("SR22 tests completed. Review TestManifest.csv for individual outcomes.") :
                    tr("SR22 tests encountered an execution error. Any completed results are retained."))+
                    QLatin1Char('\n')+QDir::toNativeSeparators(folder);
            }
            else if (job==Job::Batch)
            {
                QStringList lines;
                for (const auto& item : batch)
                {
                    const auto r = FlightCalibration::run(item,true,false);
                    QString error;
                    const auto path = r.error.isEmpty() ? FlightCalibration::exportCsv(r,directory,error) : QString();
                    lines << tag(item) + (r.trim.converged ? QStringLiteral(" · converged") : QStringLiteral(" · unconverged"))
                             + QLatin1Char('\n') + (path.isEmpty() ? r.error + error : QDir::toNativeSeparators(path));
                }
                out.message = lines.join(QStringLiteral("\n\n"));
            }
            else
                out.result = FlightCalibration::run(condition,job==Job::Trim,true);
            return out;
        });
    }
    catch (const std::exception& e)
    {
        _report->setPlainText(QString::fromUtf8(e.what()));
        return;
    }
    _result.reset();
    _controls->setEnabled(false);
    _report->setPlainText(tr("Running the isolated simulator test…"));
    _poll->start();
}

void FlightCalibrationPanel::finish()
{
    try
    {
        auto out = _task.get();
        _result = std::move(out.result);
        _report->setPlainText(_result ? describe(*_result) : out.message);
    }
    catch (const std::exception& e)
    {
        _report->setPlainText(tr("Calibration failed. %1").arg(QString::fromUtf8(e.what())));
    }
    _controls->setEnabled(true);
    updateButtons();
}

void FlightCalibrationPanel::updateButtons()
{
    _apply->setEnabled(_result && _result->applicable());
    _ils->setEnabled(_result && _result->applicable() && _result->input.test==A320TrimCase::Approach);
    _export->setEnabled(_result && _result->error.isEmpty());
}

QString FlightCalibrationPanel::describe(const Result& r) const
{
    if (!r.error.isEmpty()) return r.error;
    QString s;
    QTextStream out(&s);
    out << tag(r.input) << '\n';
    out << tr("Fixed CG and inertia across the test mass range. Simulator-only conditions and speeds.") << '\n';
    out << tr("Body axes are +X right, +Y up and −Z forward. Moments and rates use +X pitch, +Y yaw and +Z roll.") << '\n';
    if (r.sample)
    {
        const auto& sample = *r.sample;
        const auto& p = sample.point;
        out << (r.trim.converged ? tr("Longitudinal equilibrium converged.") : tr("Best valid sample. Equilibrium not converged.")) << '\n';
        if (r.nearStall) out << tr("Near or beyond sampled stall. Applying this point is disabled.") << '\n';
        else if (!r.validLiftSlope) out << tr("Lift slope could not be verified. Applying this point is disabled.") << '\n';
        out << tr("AoA %1°   pitch %2°   elevator %3°   throttle %4%")
            .arg(formatCalibrationValue(p.aoaDeg),formatCalibrationValue(p.pitchDeg),formatCalibrationValue(p.elevatorDeg),formatCalibrationValue(p.throttlePercent)) << '\n';
        if (!r.sr22Details.isEmpty()) out << r.sr22Details << '\n';
        if (profile(_aircraft).independentTrim)
            out << tr("Stabiliser %1°").arg(formatCalibrationValue(p.trimDeg)) << '\n';
        else if (_aircraft==Aircraft::SR22)
            out << tr("Manual trim %1° · actual elevator %2° · fixed gear drag %3 N")
                .arg(formatCalibrationValue(sample.loads.trimLeft),formatCalibrationValue(sample.loads.elevatorLeft),
                     formatCalibrationValue(sample.gearDrag)) << '\n';
        out << tr("CL %1   CD %2   along %3 N   normal %4 N   pitch residual %5 N m")
            .arg(formatCalibrationValue(sample.cl,4),formatCalibrationValue(sample.cd,4),formatCalibrationValue(p.alongN),formatCalibrationValue(p.normalN),formatCalibrationValue(p.pitchNm)) << '\n';
        out << tr("Wing pitch L/R %1 / %2 N m  ·  tail pitch L/R %3 / %4 N m")
            .arg(formatCalibrationValue(p.wingPitchNm[0]),formatCalibrationValue(p.wingPitchNm[1]),formatCalibrationValue(p.tailPitchNm[0]),formatCalibrationValue(p.tailPitchNm[1])) << '\n';
        out << tr("Side force %1 N   roll %2 N m   yaw %3 N m   reconciliation %4 N / %5 N m")
            .arg(formatCalibrationValue(sample.loads.total.force.x),formatCalibrationValue(sample.loads.total.moment.z),formatCalibrationValue(sample.loads.total.moment.y),
                 formatCalibrationValue(sample.loads.residual.force.Magnitude()),formatCalibrationValue(sample.loads.residual.moment.Magnitude())) << '\n';
        out << tr("CG X/Y/Z %1 / %2 / %3 m").arg(formatCalibrationValue(sample.loads.cg.x,4),formatCalibrationValue(sample.loads.cg.y,4),formatCalibrationValue(sample.loads.cg.z,4)) << '\n';
        for (std::size_t i=0;i<sample.engines.size();++i)
        {
            const auto& e=sample.engines[i];
            out << tr("Engine %1 · %2 N thrust · %3 N m pitch").arg(i+1).arg(formatCalibrationValue(e.thrust),formatCalibrationValue(e.pitch));
            if (e.rpm)
                out << tr(" · %1 rpm · %2 kW (%3 hp) of %4 kW available\nBlade pitch %5° · propeller torque %6 N m · J %7 · efficiency %8 · windmilling drag %9 N · disk inflow %10 m/s")
                    .arg(formatCalibrationValue(e.rpm,0),formatCalibrationValue(e.shaftKw,1),formatCalibrationValue(e.horsepower,1),
                         formatCalibrationValue(e.availableKw,1),formatCalibrationValue(e.bladePitch),formatCalibrationValue(e.propTorque),
                         formatCalibrationValue(e.advanceRatio,3),formatCalibrationValue(e.efficiency,3),formatCalibrationValue(e.windmillDrag),
                         formatCalibrationValue(e.diskInflow));
            else
                out << tr(" · N1 %1% (command %2%) · N2 %3% · N3 %4%").arg(formatCalibrationValue(e.n1),formatCalibrationValue(e.commandedN1),formatCalibrationValue(e.n2),formatCalibrationValue(e.n3));
            out << '\n';
        }
    }
    else if (r.trim.starts) out << tr("No valid force sample at the tested equilibrium starts.") << '\n';
    out << '\n' << tr("Planform and strip counts") << '\n'
        << tr("Wing L/R %1 / %2 m², %3 / %4 strips. Tail L/R %5 / %6 m², %7 / %8 strips.")
            .arg(formatCalibrationValue(r.wingPlanform[0]),formatCalibrationValue(r.wingPlanform[1])).arg(r.wingStrips[0]).arg(r.wingStrips[1])
            .arg(formatCalibrationValue(r.tailPlanform[0]),formatCalibrationValue(r.tailPlanform[1])).arg(r.tailStrips[0]).arg(r.tailStrips[1]) << '\n';
    out << tr("Inertia diagonal %1 / %2 / %3 kg m². Limiter rejections %4, maximum %5 N m.")
            .arg(formatCalibrationValue(r.inertiaDiagonal.x),formatCalibrationValue(r.inertiaDiagonal.y),formatCalibrationValue(r.inertiaDiagonal.z))
            .arg(r.limiterEvents).arg(formatCalibrationValue(r.maxLimiterMoment)) << '\n';
    for (const auto& d : r.derivatives)
        out << d.label << "  " << formatCalibrationValue(d.value,4) << ' ' << d.units << tr("  [%1, %2] %3")
            .arg(formatCalibrationValue(d.minusOffset,4),formatCalibrationValue(d.plusOffset,4),QString::fromLatin1(d.input)) << '\n';
    if (!r.sweeps.empty()) out << '\n' << tr("Fixed control sweeps at the selected speed and gear state") << '\n';
    for (const auto& sweep : r.sweeps)
    {
        out << profile(_aircraft).configurations[sweep.configuration].label << "  ";
        if (sweep.peak)
        {
            const auto& p=sweep.samples[*sweep.peak];
            out << tr("peak CL %1 at %2° · %3 kt estimated 1g stall IAS")
                .arg(formatCalibrationValue(p.cl,3),formatCalibrationValue(p.point.aoaDeg,1),formatCalibrationValue(sweep.stallIas,1));
        }
        else out << tr("No valid positive lift samples");
        out << '\n';
    }
    return s;
}
