#include "A320DynamicValidation.h"
#include "FlightRecorder.h"
#include "JSONRigidBody.h"
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QStringList>
#include <QTemporaryFile>
#include <QTextStream>
#include <algorithm>
#include <array>
#include <cmath>

namespace
{
constexpr double knot = 0.514444;
constexpr double degreesPerRadian = 57.29577951308232;
constexpr double pi = 3.14159265358979323846;

QString disturbanceDescription(A320Disturbance test)
{
    switch (test)
    {
    case A320Disturbance::PositiveAoA: return QStringLiteral("+1° AoA at fixed initial flight path");
    case A320Disturbance::NegativeAoA: return QStringLiteral("−1° AoA at fixed initial flight path");
    case A320Disturbance::ElevatorPulse: return QStringLiteral("+2° elevator command for 0.5 s, then neutral");
    case A320Disturbance::PitchRate: return QStringLiteral("+1°/s initial pitch rate");
    case A320Disturbance::Airspeed: return QStringLiteral("+5 kt initial TAS at fixed attitude");
    default: return QStringLiteral("No disturbance");
    }
}

template<class Read>
QString oscillation(const std::vector<A320DynamicSample>& samples, Read read,
                    double start, double end, double threshold, double minimumPeriod)
{
    struct Peak { double time, amplitude; };
    std::array<std::vector<Peak>, 2> peaks;
    int side = 0;
    Peak peak{};
    for (const auto& sample : samples)
    {
        if (sample.seconds < start || sample.seconds > end)
            continue;
        const double value = read(sample.state);
        const int sign = value > threshold ? 1 : value < -threshold ? -1 : 0;
        if (side && sign != side)
            peaks[side > 0].push_back(peak);
        if (sign != side)
            peak = {};
        if (sign && std::abs(value) > peak.amplitude)
            peak = {sample.seconds, std::abs(value)};
        side = sign;
    }
    const int polarity = peaks[0].size() > peaks[1].size() ? 0 : 1;
    const auto& selected = peaks[polarity];
    const auto& opposite = peaks[1 - polarity];
    double duration = 0, decrement = 0;
    int cycles = 0;
    for (std::size_t i = 1; i < selected.size(); ++i)
    {
        const double period = selected[i].time - selected[i - 1].time;
        if (period < minimumPeriod || !std::any_of(opposite.begin(), opposite.end(), [&](const Peak& other) {
                return selected[i - 1].time < other.time && other.time < selected[i].time;
            }))
            continue;
        duration += period;
        decrement += std::log(selected[i - 1].amplitude / selected[i].amplitude);
        ++cycles;
    }
    if (cycles < 2)
        return QStringLiteral("fewer than two resolved cycles");
    const double delta = decrement / cycles;
    const double damping = delta / std::hypot(2 * pi, delta);
    return QStringLiteral("%1 s period, damping ratio %2 (%3 cycles)")
        .arg(duration / cycles, 0, 'f', 2).arg(damping, 0, 'f', 3).arg(cycles);
}

QString summarise(const A320TrimCondition& c, const A320TrimPoint& trim,
                  const std::vector<A320DynamicSample>& samples, double duration)
{
    double pitch = 0, aoa = 0, ias = 0, altitude = 0, roll = 0, yaw = 0, beta = 0;
    double shortPeak = 0, lateSum = 0;
    int lateCount = 0;
    for (const auto& row : samples)
    {
        const auto& s = row.state;
        pitch = std::max(pitch, std::abs(s.attitudeDeg.x - trim.pitchDeg));
        aoa = std::max(aoa, std::abs(s.aoa - trim.aoaDeg));
        ias = std::max(ias, std::abs(s.ias / knot - c.iasKnots));
        const double referenceHeight = c.altitudeM + row.seconds * c.tasMps * std::sin(c.flightPathDeg / degreesPerRadian);
        altitude = std::max(altitude, std::abs(s.altitude - referenceHeight));
        roll = std::max(roll, std::abs(s.attitudeDeg.y));
        yaw = std::max(yaw, std::abs(std::remainder(s.attitudeDeg.z, 360.0)));
        beta = std::max(beta, std::abs(s.sideslip));
        const double aoaError = s.aoa - trim.aoaDeg;
        const double speedError = (s.ias / knot - c.iasKnots) / 5.0;
        const double pitchRate = s.rates.x * degreesPerRadian;
        const double gammaError = s.flightPathDeg - c.flightPathDeg;
        const double error2 = aoaError * aoaError + speedError * speedError +
            pitchRate * pitchRate + gammaError * gammaError;
        if (row.seconds < 20)
            shortPeak = std::max(shortPeak, error2);
        if (row.seconds >= duration - 10)
        {
            lateSum += error2;
            ++lateCount;
        }
    }
    QString trend = QStringLiteral("insufficient time or disturbance to classify");
    if (lateCount && duration >= 30 && shortPeak >= 0.0025)
    {
        const double ratio = std::sqrt(lateSum / lateCount / shortPeak);
        trend = QStringLiteral("final 10 s RMS / early peak = %1. %2")
            .arg(ratio, 0, 'f', 2)
            .arg(ratio < 0.5 ? QStringLiteral("Moved towards equilibrium.")
                 : ratio > 1.0 ? QStringLiteral("Deviations grew.")
                               : QStringLiteral("Return to equilibrium unresolved."));
    }
    const auto shortPeriod = oscillation(samples, [&](const auto& s) { return s.aoa - trim.aoaDeg; },
                                         0.5, 20.0, 0.03, 0.4);
    const auto phugoid = oscillation(samples, [&](const auto& s) { return s.ias / knot - c.iasKnots; },
                                     20.0, duration, 0.2, 10.0);
    return QStringLiteral("Longitudinal maxima · pitch %1°, AoA %2°, IAS %3 kt, altitude from reference path %4 m\n"
                          "Lateral-directional maxima · roll %5°, heading %6°, sideslip %7°\n"
                          "Short-period estimate (AoA) · %8\nPhugoid estimate (IAS) · %9\nReturn trend · %10")
        .arg(pitch, 0, 'f', 2).arg(aoa, 0, 'f', 2).arg(ias, 0, 'f', 2).arg(altitude, 0, 'f', 1)
        .arg(roll, 0, 'f', 2).arg(yaw, 0, 'f', 2).arg(beta, 0, 'f', 2)
        .arg(shortPeriod, phugoid, trend);
}

void writeWrench(QTextStream& csv, const DiagnosticWrench& wrench)
{
    csv << ',' << wrench.force.x << ',' << wrench.force.y << ',' << wrench.force.z
        << ',' << wrench.moment.x << ',' << wrench.moment.y << ',' << wrench.moment.z;
}

void writeHeader(QTextStream& csv)
{
    csv << "time_s,mass_kg,reference_alt_m,reference_ias_kt,reference_aoa_deg,reference_pitch_deg,reference_gamma_deg,"
           "reference_stabiliser_deg,reference_elevator_deg,reference_left_n1_pct,reference_right_n1_pct,"
           "pitch_deg,roll_deg,heading_deg,aoa_deg,sideslip_deg,flight_path_deg,vertical_speed_mps,ias_kt,tas_kt,alt_m,"
           "pitch_rate_rad_s,yaw_rate_rad_s,roll_rate_rad_s,elevator_command_deg,elevator_left_deg,elevator_right_deg,"
           "stabiliser_left_deg,stabiliser_right_deg,flap_conf,flap_deg,slat_deg,gear_extension,"
           "left_throttle_pct,left_command_n1_pct,left_n1_pct,left_n2_pct,left_thrust_n,"
           "right_throttle_pct,right_command_n1_pct,right_n1_pct,right_n2_pct,right_thrust_n";
    const char* suffix = "_fx_n,_fy_n,_fz_n,_mx_nm,_my_nm,_mz_nm";
    const auto columns = [&](const QString& group) {
        for (const auto& name : QString::fromLatin1(suffix).split(QLatin1Char(',')))
            csv << ',' << group << name;
    };
    columns(QStringLiteral("total_body"));
    for (const auto* name : forceGroupNames)
        columns(QString::fromLatin1(name).toLower().replace(QLatin1String(" / "), QLatin1String("_"))
            .replace(QLatin1Char(' '), QLatin1Char('_')));
    columns(QStringLiteral("integration_adjustment"));
    csv << '\n';
}

void writeSample(QTextStream& csv, const A320TrimCondition& c, const A320TrimPoint& trim, const A320DynamicSample& row)
{
    const auto& s = row.state;
    csv << row.seconds << ',' << s.mass << ',' << c.altitudeM << ',' << c.iasKnots << ',' << trim.aoaDeg
        << ',' << trim.pitchDeg << ',' << c.flightPathDeg << ',' << trim.trimDeg << ',' << trim.elevatorDeg
        << ',' << trim.engineN1[0] << ',' << trim.engineN1[1] << ',' << s.attitudeDeg.x << ',' << s.attitudeDeg.y
        << ',' << s.attitudeDeg.z << ',' << s.aoa << ',' << s.sideslip << ',' << s.flightPathDeg
        << ',' << s.verticalSpeedMps << ',' << s.ias / knot << ',' << s.tas / knot << ',' << s.altitude
        << ',' << s.rates.x << ',' << s.rates.y << ',' << s.rates.z << ',' << s.elevatorCommand
        << ',' << s.elevatorLeft << ',' << s.elevatorRight << ',' << s.trimLeft << ',' << s.trimRight
        << ',' << s.flapConfiguration << ',' << s.flap.value_or(0) << ',' << s.slat.value_or(0) << ',' << s.gearExtension;
    for (const auto& engine : s.engines)
        csv << ',' << engine.throttlePercent << ',' << engine.commandedN1 << ',' << engine.n1 << ','
            << engine.n2 << ',' << engine.thrustNewtons;
    writeWrench(csv, s.total);
    for (const auto& group : s.components)
        writeWrench(csv, group.wrench);
    writeWrench(csv, s.integrationAdjustment);
    csv << '\n';
}
}

void advanceIsolatedFlightStep(JSONRigidBody& aircraft, double dt)
{
    aircraft.onForceGeneratorCheckActive();
    aircraft.onBeforeUpdate(dt);
    aircraft.onUpdate(dt);
    aircraft.onAfterUpdate(dt);
}

const char* a320DynamicCaseName(A320DynamicCase test)
{
    switch (test)
    {
    case A320DynamicCase::Cruise62500: return "Cruise · 62,500 kg · FL380 / M0.78";
    case A320DynamicCase::Approach62500: return "Approach · 62,500 kg · 135 kt · CONF 3";
    case A320DynamicCase::Approach42800: return "Approach · 42,800 kg · 120 kt · CONF 3";
    }
    return "";
}

const char* a320DisturbanceName(A320Disturbance disturbance)
{
    switch (disturbance)
    {
    case A320Disturbance::None: return "Undisturbed";
    case A320Disturbance::PositiveAoA: return "Positive AoA";
    case A320Disturbance::NegativeAoA: return "Negative AoA";
    case A320Disturbance::ElevatorPulse: return "Elevator pulse";
    case A320Disturbance::PitchRate: return "Pitch rate";
    case A320Disturbance::Airspeed: return "Airspeed";
    case A320Disturbance::Roll: return "Roll disturbance";
    case A320Disturbance::RudderPulse: return "Rudder pulse";
    }
    return "";
}

QString summariseCalibrationDynamics(const A320TrimCondition& condition, const A320TrimPoint& trim,
    const std::vector<A320DynamicSample>& samples, double duration)
{
    auto summary = summarise(condition, trim, samples, duration);
    if (!samples.empty())
    {
        const auto& last = samples.back().state;
        const double referenceHeight = condition.altitudeM + samples.back().seconds * condition.tasMps *
            std::sin(condition.flightPathDeg / degreesPerRadian);
        summary += QStringLiteral("\nFinal drift · IAS %1 kt, altitude from path %2 m, pitch %3°, roll %4°, heading %5°"
                                  "\nLateral oscillation estimate (sideslip) · %6")
            .arg(last.ias / knot - condition.iasKnots, 0, 'f', 2)
            .arg(last.altitude - referenceHeight, 0, 'f', 1)
            .arg(last.attitudeDeg.x - trim.pitchDeg, 0, 'f', 2)
            .arg(last.attitudeDeg.y, 0, 'f', 2)
            .arg(std::remainder(last.attitudeDeg.z, 360.0), 0, 'f', 2)
            .arg(oscillation(samples, [](const auto& s) { return s.sideslip; }, 0.5, duration, 0.05, 0.4));
    }
    return summary;
}

A320DynamicResult exportA320Dynamics(const A320TrimCondition& c, const A320TrimPoint& trim,
    A320DynamicCase test, A320Disturbance disturbance, const QString& directory, const QString& timestamp,
    const std::vector<A320DynamicSample>& samples, double duration, const QString& stopReason, FlightRecorder* replay)
{
    A320DynamicResult result;
    if (samples.empty())
    {
        result.error = stopReason.isEmpty() ? QStringLiteral("No valid dynamic samples.") : stopReason;
        return result;
    }
    result.summary = QStringLiteral("%1 · %2 s\n%3\n%4")
        .arg(QString::fromUtf8(a320DynamicCaseName(test))).arg(duration, 0, 'f', 1)
        .arg(disturbanceDescription(disturbance), summarise(c, trim, samples, duration));
    if (!stopReason.isEmpty())
        result.summary += QLatin1Char('\n') + stopReason;

    QDir dir(directory);
    if (!dir.mkpath(QStringLiteral(".")))
    {
        result.error = QStringLiteral("Could not create the FlightDiagnostics folder.");
        return result;
    }
    QString disturbanceFile = QString::fromLatin1(a320DisturbanceName(disturbance));
    disturbanceFile.replace(QLatin1Char(' '), QLatin1Char('_'));
    const auto stem = QStringLiteral("A320_Dynamics_%1_%2_%3")
        .arg(static_cast<int>(c.massKg)).arg(disturbanceFile, timestamp);
    QFile csv;
    for (int suffix = 0; suffix < 100; ++suffix)
    {
        const auto name = suffix ? stem + QLatin1Char('_') + QString::number(suffix) : stem;
        csv.setFileName(dir.absoluteFilePath(name + QStringLiteral(".csv")));
        if (csv.open(QIODevice::WriteOnly | QIODevice::NewOnly | QIODevice::Text))
            break;
        if (!QFileInfo::exists(csv.fileName()))
            break;
    }
    if (!csv.isOpen())
    {
        result.error = QStringLiteral("Could not create the dynamic CSV. %1").arg(csv.errorString());
        return result;
    }
    bool saved;
    {
        QTextStream stream(&csv);
        stream.setRealNumberPrecision(17);
        writeHeader(stream);
        for (const auto& sample : samples)
            writeSample(stream, c, trim, sample);
        stream.flush();
        saved = stream.status() == QTextStream::Ok && csv.flush();
    }
    csv.close();
    if (!saved)
    {
        csv.remove();
        result.error = QStringLiteral("Could not write the dynamic CSV.");
        return result;
    }
    result.csvPath = csv.fileName();
    if (replay && !replay->hasRecording())
        result.error = QStringLiteral("CSV saved. The test ended before any native replay frames were recorded.");
    else if (replay)
    {
        const auto replayPath = dir.absoluteFilePath(QFileInfo(result.csvPath).completeBaseName() + QStringLiteral(".bin"));
        QTemporaryFile staging(dir.absoluteFilePath(QStringLiteral(".a320-dynamics-XXXXXX")));
        if (staging.open())
        {
            const auto temporary = staging.fileName();
            staging.close();
            if (replay->save(temporary.toStdString()) && QFile::rename(temporary, replayPath))
                result.replayPath = replayPath;
        }
        if (result.replayPath.isEmpty())
            result.error = QStringLiteral("CSV saved. Could not publish the native BIN.");
    }
    return result;
}
