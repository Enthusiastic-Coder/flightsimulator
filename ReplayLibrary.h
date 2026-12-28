#pragma once

#include "DataRecorder.h"
#include <QDateTime>
#include <QJsonObject>
#include <QString>

class JSONRigidBody;

namespace ReplayLibrary
{
struct Entry
{
    QString path, aircraft, airport, bodyId;
    QDateTime date;
    qint64 bytes = 0;
    bool csv = false, dynamicTest = false;
    QJsonObject atmosphere;
    std::optional<DataRecorder::FileInfo> native;
};

QString aircraftCode(QString id);
QString unusedStem(const QString& directory, const QString& prefix);
Entry inspect(const QString& path);
// Publish a native recording without replacing an existing destination.
bool save(JSONRigidBody& body, const QString& path, const QString& airport, const QDateTime& date = {},
          QString* error = nullptr);
QString checkDirectory(const QString& path);
}
