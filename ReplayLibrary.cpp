#include "ReplayLibrary.h"
#include "JSONRigidBody.h"
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>
#include <QSaveFile>
#include <QTemporaryFile>
#include <QTimeZone>

namespace
{
QString metadataPath(const QString& path)
{
    return path + QStringLiteral(".json");
}

bool occupied(const QString& path)
{
    const QFileInfo file(path);
    return file.exists() || file.isSymLink();
}
}

QString ReplayLibrary::aircraftCode(QString id)
{
    const auto upper = id.toUpper();
    for (const auto* code : {"A320", "A380", "SR22", "Harrier", "Audi", "Carrier"})
        if (upper.contains(QString::fromLatin1(code).toUpper()))
            return QString::fromLatin1(code);
    id = id.section(QLatin1Char(':'), 0, 0);
    id.replace(QRegularExpression(QStringLiteral("[^A-Za-z0-9-]")), QStringLiteral("-"));
    return id;
}

QString ReplayLibrary::unusedStem(const QString& directory, const QString& prefix)
{
    const QDir folder(directory);
    for (int suffix = 0; suffix < 10000; ++suffix)
    {
        const auto stem = folder.absoluteFilePath(suffix == 0 ? prefix
            : prefix + QLatin1Char('_') + QString::number(suffix));
        if (!occupied(stem + QStringLiteral(".csv")) && !occupied(stem + QStringLiteral(".bin")) &&
            !occupied(metadataPath(stem + QStringLiteral(".bin"))))
            return stem;
    }
    return {};
}

QString ReplayLibrary::checkDirectory(const QString& path)
{
    if (path.isEmpty() || !QDir().mkpath(path))
        return QStringLiteral("Could not create the recordings folder.");

    // Probe with Qt's native path handling. Directory permission bits alone
    // do not show whether redirected Documents or a sync provider allows writes.
    QTemporaryFile probe(QDir(path).filePath(QStringLiteral(".flight-write-test-XXXXXX")));
    if (!probe.open() || probe.write("1", 1) != 1 || !probe.flush())
        return QStringLiteral("The recordings folder is not writable. %1").arg(probe.errorString());
    return {};
}

ReplayLibrary::Entry ReplayLibrary::inspect(const QString& path)
{
    const QFileInfo file(path);
    const auto stem = file.completeBaseName();
    Entry entry;
    entry.path = file.absoluteFilePath();
    entry.native = DataRecorder::inspect(entry.path);
    entry.bytes = file.size();
    entry.csv = file.dir().exists(stem + QStringLiteral(".csv"));
    for (const auto* aircraft : {"A320", "A380", "SR22"})
        entry.dynamicTest |= stem.startsWith(QString::fromLatin1(aircraft) + QStringLiteral("_Dynamics_"), Qt::CaseInsensitive);
    entry.date = file.lastModified();
    const auto code = aircraftCode(stem);
    if (code == QStringLiteral("A320") || code == QStringLiteral("A380") || code == QStringLiteral("SR22") ||
        code == QStringLiteral("Harrier") || code == QStringLiteral("Audi") || code == QStringLiteral("Carrier"))
        entry.aircraft = code;
    if (stem.contains(QStringLiteral("_LXGB"), Qt::CaseInsensitive))
        entry.airport = QStringLiteral("LXGB");
    else if (stem.contains(QStringLiteral("_EGLL"), Qt::CaseInsensitive) || entry.dynamicTest ||
             entry.aircraft == QStringLiteral("Audi") ||
             ((entry.aircraft == QStringLiteral("A320") || entry.aircraft == QStringLiteral("A380")) &&
              stem.startsWith(QStringLiteral("flightrecorded_"), Qt::CaseInsensitive) &&
              stem.endsWith(QStringLiteral("_A_GIB"), Qt::CaseInsensitive)))
        entry.airport = QStringLiteral("EGLL");
    else if (entry.aircraft == QStringLiteral("Harrier") || entry.aircraft == QStringLiteral("Carrier"))
        entry.airport = QStringLiteral("LXGB");
    const auto stamp = QRegularExpression(QStringLiteral("(?:^|_)([0-9]{8}_[0-9]{6})(?:_([0-9]{3})Z)?(?:_|$)")).match(stem);
    if (stamp.hasMatch())
    {
        auto date = QDateTime::fromString(stamp.captured(1), QStringLiteral("yyyyMMdd_HHmmss"));
        if (date.isValid() && !stamp.captured(2).isEmpty())
            date = QDateTime(date.date(), date.time(), QTimeZone::utc()).addMSecs(stamp.captured(2).toInt());
        if (date.isValid())
            entry.date = date;
    }
    QFile metadata(metadataPath(entry.path));
    if (metadata.open(QIODevice::ReadOnly) && metadata.size() <= 4096)
    {
        const auto data = QJsonDocument::fromJson(metadata.readAll()).object();
        entry.bodyId = data.value(QStringLiteral("body")).toString();
        if (!entry.bodyId.isEmpty())
            entry.aircraft = aircraftCode(entry.bodyId);
        const auto airport = data.value(QStringLiteral("airport")).toString();
        if (airport == QStringLiteral("EGLL") || airport == QStringLiteral("LXGB"))
            entry.airport = airport;
        const auto date = QDateTime::fromString(data.value(QStringLiteral("recordedAt")).toString(), Qt::ISODateWithMs);
        if (date.isValid())
            entry.date = date;
        entry.dynamicTest |= data.value(QStringLiteral("dynamicTest")).toBool();
    }
    return entry;
}

bool ReplayLibrary::save(JSONRigidBody& body, const QString& path, const QString& airport, const QDateTime& date,
                         QString* error)
{
    const auto fail = [error](const QString& message) {
        if (error)
            *error = message;
        return false;
    };
    if (!body.getFlightRecorder().hasRecording())
        return fail(QStringLiteral("The replay has no samples."));
    if (occupied(path))
        return fail(QStringLiteral("A file already exists at the recording destination."));
    const auto folder = QFileInfo(path).absoluteDir();
    QTemporaryFile staging(folder.filePath(QStringLiteral(".flight-XXXXXX")));
    if (!staging.open())
        return fail(QStringLiteral("Could not create a temporary recording file. %1").arg(staging.errorString()));
    const auto temporary = staging.fileName();
    staging.close();
    if (!body.saveRecorder(temporary.toStdString()))
        return fail(QStringLiteral("Could not write or finalise the temporary BIN file."));
    QFile pending(temporary);
    if (!pending.rename(path))
        return fail(QStringLiteral("Could not publish the BIN file. %1").arg(pending.errorString()));

    const auto original = body.recordingSource().empty() ? Entry{} : inspect(QString::fromStdString(body.recordingSource()));
    const auto stamp = date.isValid() ? date : original.date.isValid() ? original.date : QDateTime::currentDateTime();
    if (!occupied(metadataPath(path)))
    {
        const QJsonObject data{
            {QStringLiteral("body"), QString::fromStdString(body.getID())},
            {QStringLiteral("airport"), original.airport.isEmpty() ? airport : original.airport},
            {QStringLiteral("recordedAt"), stamp.toString(Qt::ISODateWithMs)},
            {QStringLiteral("dynamicTest"), original.dynamicTest}
        };
        QSaveFile metadata(metadataPath(path));
        if (metadata.open(QIODevice::WriteOnly))
        {
            const auto bytes = QJsonDocument(data).toJson(QJsonDocument::Compact);
            if (metadata.write(bytes) == bytes.size())
                metadata.commit();
        }
    }
    body.markRecorderSaved(path.toStdString());
    return true;
}
