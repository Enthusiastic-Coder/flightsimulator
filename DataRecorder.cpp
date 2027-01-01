/// This file belongs solely to Mohamed Jebara [jebaramo@gmail.com] and any use of this file
/// is strictly forbidden. At no such time has permission been granted for this file to be copied
/// used or released publicly to be used on any work or derivate work.
/// Any copy's on your machine must be deleted.
/// (C) Copyright 2014 Mohamed Jebara
#include "stdafx.h"
#include "DataRecorder.h"
#include "SimulationTiming.h"

#include <QCryptographicHash>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QTemporaryFile>
#include <QtEndian>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <io.h>
#include <iterator>
#include <limits>
#include <new>
#include <system_error>
#include <utility>

namespace
{
const QByteArray magic("FSIMREC\0", 8);
// Versions 2, 4 and 5 add joystick and A320 channels. Version 6 adds
// aircraft-specific engine and high-lift channels for the A380, Harrier and SR22.
// Version 7 appends the A380's additional independent aileron channels.
// Versioned files authenticate the header and disk records before filling missing channels.
// Version 8 appends sampled CG wind and its atmospheric timestamp.
constexpr quint32 latestFormatVersion = 8;
constexpr int digestSize = 32;
constexpr int headerSize = 8 + 4 + 4 + 8 + digestSize;

// The packed payload keeps the existing little-endian, IEEE-754 representations.
static_assert(Q_BYTE_ORDER == Q_LITTLE_ENDIAN);
static_assert(sizeof(int) == 4 && sizeof(float) == 4 && sizeof(double) == 8);
static_assert(std::numeric_limits<float>::is_iec559 && std::numeric_limits<double>::is_iec559);

template<typename T>
T readValue(const unsigned char* bytes)
{
    T value;
    std::memcpy(&value, bytes, sizeof(value));
    return value;
}

template<typename T>
void appendLittleEndian(QByteArray& bytes, T value)
{
    char encoded[sizeof(T)];
    qToLittleEndian(value, encoded);
    bytes.append(encoded, sizeof(T));
}

double lerp(double start, double end, double fraction)
{
    return (1.0 - fraction) * start + fraction * end;
}

bool matchesFileSize(qint64 remaining, quint64 records, quint64 recordSize)
{
    return remaining >= 0 && records > 0 && recordSize > 0
        && quint64(remaining) % recordSize == 0 && quint64(remaining) / recordSize == records;
}
}

int DataRecorder::addDataRef(DataValue data)
{
    const auto offset = _blockSize;
    _schema.push_back({data});
    _blockSize += data.size();
    return static_cast<int>(offset);
}

void DataRecorder::addOptionalDataRef(DataValue data, bool discrete, unsigned int sinceVersion, int discreteMax)
{
    addDataRef(data);
    _schema.back().discrete = discrete;
    _schema.back().sinceVersion = sinceVersion;
    _schema.back().discreteMax = discreteMax;
    _legacyDefaults.insert(_legacyDefaults.end(), data.data(), data.data() + data.size());
}

void DataRecorder::record(double dt)
{
    const double nextTime = _time + dt;
    if (_blockSize == 0 || dt <= 0.0 || !std::isfinite(nextTime) || nextTime <= _time)
        return;

    _time = nextTime;
    const auto old=_records.size();
    appendSample(_time);
    // Keep the most recent completed sample of each 1/60 s bin, including
    // the exact endpoint. The initial sample at t=0 has its own slot.
    if(SimulationTiming::recordingTick && old && _records.size()==old+1){
        const auto slot=[](double t){return std::ceil(t*60.-1e-7);};
        if(slot(_records[old-1].time)==slot(_time)){
            _records[old-1]=std::move(_records.back());
            _records.pop_back();
        }
    }
}

void DataRecorder::recordInitialSample()
{
    if (_blockSize != 0 && _time == 0.0 && _records.empty())
        appendSample(0.0);
}

void DataRecorder::appendSample(double time)
{
    Record record{time, std::vector<unsigned char>(_blockSize)};
    auto* dest = record.payload.data();
    for (const auto& field : _schema)
    {
        std::memcpy(dest, field.value.data(), field.value.size());
        dest += field.value.size();
    }
    if (validPayload(record.payload))
        _records.push_back(std::move(record));
}

double DataRecorder::totalTime() const
{
    return hasRecording() ? _records.back().time : 0.0;
}

std::optional<Vector3D> DataRecorder::sampleDoubleVector(int offset, double seconds) const
{
    if (!hasRecording() || !std::isfinite(seconds) || offset < 0 ||
        static_cast<size_t>(offset) + 3 * sizeof(double) > _blockSize)
        return std::nullopt;

    const auto read = [offset](const Record& record) {
        const auto* bytes = record.payload.data() + offset;
        return Vector3D(readValue<double>(bytes), readValue<double>(bytes + sizeof(double)),
                        readValue<double>(bytes + 2 * sizeof(double)));
    };
    const auto end = std::upper_bound(_records.begin(), _records.end(), seconds,
                                      [](double time, const Record& record) { return time < record.time; });
    if (end == _records.begin())
        return read(*end);
    const auto start = std::prev(end);
    const auto first = read(*start);
    if (end == _records.end())
        return first;
    const double fraction = (seconds - start->time) / (end->time - start->time);
    return first * (1.0 - fraction) + read(*end) * fraction;
}

void DataRecorder::reset()
{
    _records.clear();
    moveFirst();
}

bool DataRecorder::moveFirst()
{
    _time = 0.0;
    _atEnd = false;
    return hasRecording();
}

bool DataRecorder::moveNext(double dt)
{
    if (!hasRecording() || !std::isfinite(dt) || dt < 0.0)
        return false;

    if (_atEnd && dt > 0.0)
        moveFirst();

    return seek(_time + std::min(dt, totalTime() - _time));
}

bool DataRecorder::seek(double seconds)
{
    if (!hasRecording() || !std::isfinite(seconds))
        return false;

    _time = std::clamp(seconds, 0.0, totalTime());
    _atEnd = _time >= totalTime();
    const auto end = std::upper_bound(_records.begin(), _records.end(), _time,
                                      [](double time, const Record& record) { return time < record.time; });
    if (end == _records.end())
        apply(_records.back());
    else if (end == _records.begin())
        apply(*end);
    else if (std::prev(end)->time == _time)
        apply(*std::prev(end));
    else
        interpolate(*std::prev(end), *end);
    return true;
}

void DataRecorder::apply(const Record& record)
{
    const auto* bytes = record.payload.data();
    for (const auto& field : _schema)
    {
        std::memcpy(field.value.data(), bytes, field.value.size());
        bytes += field.value.size();
    }
}

void DataRecorder::interpolate(const Record& start, const Record& end)
{
    const double fraction = (_time - start.time) / (end.time - start.time);
    size_t offset = 0;
    for (const auto& field : _schema)
    {
        const auto* low = start.payload.data() + offset;
        const auto* high = end.payload.data() + offset;
        auto* dest = field.value.data();
        switch (field.value.Type)
        {
        case DataValue::__INT:
        {
            const int value = field.discrete ? readValue<int>(low)
                : static_cast<int>(lerp(readValue<int>(low), readValue<int>(high), fraction));
            std::memcpy(dest, &value, sizeof(value));
            break;
        }
        case DataValue::__FLOAT:
        {
            const float value = static_cast<float>(lerp(readValue<float>(low), readValue<float>(high), fraction));
            std::memcpy(dest, &value, sizeof(value));
            break;
        }
        case DataValue::__DOUBLE:
        {
            const double value = interpolateDouble(static_cast<int>(offset), readValue<double>(low),
                                                   readValue<double>(high), fraction);
            std::memcpy(dest, &value, sizeof(value));
            break;
        }
        default:
            break;
        }
        offset += field.value.size();
    }
    interpolateChannels(start.payload.data(), end.payload.data(), fraction);
}

double DataRecorder::interpolateDouble(int, double start, double end, double fraction) const
{
    return lerp(start, end, fraction);
}

bool DataRecorder::validPayload(const std::vector<unsigned char>& payload) const
{
    const auto* bytes = payload.data();
    for (const auto& field : _schema)
    {
        if (field.value.Type == DataValue::__FLOAT && !std::isfinite(readValue<float>(bytes)))
            return false;
        if (field.value.Type == DataValue::__DOUBLE && !std::isfinite(readValue<double>(bytes)))
            return false;
        if (field.discrete && (readValue<int>(bytes) < 0 || readValue<int>(bytes) > field.discreteMax))
            return false;
        bytes += field.value.size();
    }
    return true;
}

QByteArray DataRecorder::schemaDigest(unsigned int version) const
{
    QByteArray schema;
    for (const auto& field : _schema)
    {
        if (field.sinceVersion > version)
            continue;
        schema.append(static_cast<char>(field.value.Type));
        schema.append(static_cast<char>(field.value.size()));
        schema.append(static_cast<char>(field.discrete));
        if (version >= 5 && field.discrete)
            schema.append(static_cast<char>(field.discreteMax));
    }
    return QCryptographicHash::hash(schema, QCryptographicHash::Sha256);
}

size_t DataRecorder::payloadSizeForVersion(unsigned int version) const
{
    size_t size = 0;
    for (const auto& field : _schema)
    {
        if (field.sinceVersion <= version)
            size += field.value.size();
    }
    return size;
}

bool DataRecorder::save(const QString& filename, QString* error) const
{
    const auto fail = [error](const QString& message) {
        if (error)
            *error = message;
        return false;
    };
    if (error)
        error->clear();
    if (!hasRecording())
        return fail(QStringLiteral("The replay has no samples."));
    if (_blockSize == 0 || _blockSize > std::numeric_limits<quint32>::max() - sizeof(double))
        return fail(QStringLiteral("The BIN record size cannot be represented by this format."));
    if (filename.isEmpty())
        return fail(QStringLiteral("No BIN destination was specified."));

    const QFileInfo destination(filename);
    if (destination.exists() || destination.isSymLink())
        return fail(QStringLiteral("A file already exists at the BIN destination."));

    QTemporaryFile file(destination.absoluteDir().filePath(QStringLiteral(".flight-XXXXXX")));
    const auto fileFailure = [&file, &fail](const QString& operation) {
        return fail(QStringLiteral("%1. %2 (Qt file error %3)")
                        .arg(operation, file.errorString()).arg(int(file.error())));
    };
    if (!file.open())
        return fileFailure(QStringLiteral("Could not create the BIN staging file in %1")
                               .arg(QDir::toNativeSeparators(destination.absolutePath())));

    const auto write = [&file, &fail, &fileFailure](QByteArrayView bytes, const QString& section) {
        const auto written = file.write(bytes.data(), bytes.size());
        if (written == bytes.size() && file.error() == QFileDevice::NoError)
            return true;
        const auto message = QStringLiteral("Could not write BIN %1 (write returned %2 of %3 bytes)")
                                 .arg(section).arg(written).arg(bytes.size());
        return file.error() == QFileDevice::NoError ? fail(message) : fileFailure(message);
    };
    QCryptographicHash hash(QCryptographicHash::Sha256);
    const auto writeHashed = [&write, &hash](QByteArrayView bytes, const QString& section) {
        if (!write(bytes, section))
            return false;
        hash.addData(bytes);
        return true;
    };

    const auto formatVersion = std::max(2u, _schema.back().sinceVersion);
    QByteArray header = magic;
    appendLittleEndian(header, formatVersion);
    appendLittleEndian(header, quint32(_blockSize + sizeof(double)));
    appendLittleEndian(header, quint64(_records.size()));
    header.append(schemaDigest(formatVersion));
    if (!writeHashed(header, QStringLiteral("header")))
        return false;

    for (const auto& record : _records)
    {
        const QByteArrayView time(reinterpret_cast<const char*>(&record.time), sizeof(record.time));
        const QByteArrayView payload(reinterpret_cast<const char*>(record.payload.data()),
                                     static_cast<qsizetype>(record.payload.size()));
        if (!writeHashed(time, QStringLiteral("sample timestamp")) ||
            !writeHashed(payload, QStringLiteral("sample payload")))
            return false;
    }
    const QByteArray digest = hash.result();
    if (!write(digest, QStringLiteral("checksum")))
        return false;
    if (!file.flush() || file.error() != QFileDevice::NoError)
        return fileFailure(QStringLiteral("Could not flush the BIN staging file"));

    // Flush the Windows file buffers before publishing, as QSaveFile does during commit.
    const int descriptor = file.handle();
    if (descriptor < 0 || _commit(descriptor) != 0)
    {
        const std::error_code syncError(errno, std::generic_category());
        return fail(QStringLiteral("Could not sync the BIN staging file to disk. %1 (errno %2)")
                        .arg(QString::fromLocal8Bit(syncError.message().c_str())).arg(syncError.value()));
    }

    // QTemporaryFile::rename releases the native handle and publishes atomically without replacing a file.
    if (!file.rename(destination.absoluteFilePath()))
        return fileFailure(QStringLiteral("Could not publish the BIN by renaming it to %1")
                               .arg(QDir::toNativeSeparators(destination.absoluteFilePath())));
    file.setAutoRemove(false);
    return true;
}

std::optional<DataRecorder::FileInfo> DataRecorder::inspect(const QString& filename)
{
    QFile file(filename);
    if (!file.open(QIODevice::ReadOnly))
        return std::nullopt;
    const auto header = file.peek(headerSize);
    FileInfo info;
    qint64 size = file.size(), stride = 0, trailing = 0;
    if (header.startsWith(magic))
    {
        if (header.size() != headerSize)
            return std::nullopt;
        info.version = qFromLittleEndian<quint32>(header.constData() + 8);
        stride = qFromLittleEndian<quint32>(header.constData() + 12);
        const auto count = qFromLittleEndian<quint64>(header.constData() + 16);
        trailing = digestSize;
        if (info.version < 1 || info.version > latestFormatVersion || stride <= qint64(sizeof(double)) ||
            !matchesFileSize(size - headerSize - trailing, count, stride))
            return std::nullopt;
        info.payloadBytes = stride - sizeof(double);
        info.schema = header.mid(24);
    }
    else
    {
        if (header.size() < 8)
            return std::nullopt;
        const auto payload64 = header.size() >= 16 ? qFromLittleEndian<quint64>(header.constData()) : 0;
        if (payload64 > 0 && payload64 <= quint64(size) &&
            matchesFileSize(size - 16, qFromLittleEndian<quint64>(header.constData() + 8), payload64 + sizeof(float)))
            info.payloadBytes = payload64;
        else
        {
            info.payloadBytes = qFromLittleEndian<quint32>(header.constData());
            if (!info.payloadBytes || !matchesFileSize(size - 8, qFromLittleEndian<quint32>(header.constData() + 4),
                                                        info.payloadBytes + sizeof(float)))
                return std::nullopt;
        }
        stride = info.payloadBytes + sizeof(float);
    }
    if (!file.seek(size - trailing - stride))
        return std::nullopt;
    const qint64 timeBytes = info.version ? sizeof(double) : sizeof(float);
    const auto time = file.read(timeBytes);
    if (time.size() != timeBytes)
        return std::nullopt;
    const auto* bytes = reinterpret_cast<const unsigned char*>(time.constData());
    info.duration = info.version ? readValue<double>(bytes) : readValue<float>(bytes);
    if (!std::isfinite(info.duration) || info.duration < 0)
        return std::nullopt;
    return info;
}

bool DataRecorder::accepts(const FileInfo& file) const
{
    if (_blockSize == 0 || _schema.empty())
        return false;
    if (file.version == 0)
        return file.payloadBytes == _blockSize - _legacyDefaults.size();
    return file.version <= std::max(2u, _schema.back().sinceVersion) &&
        file.payloadBytes == payloadSizeForVersion(file.version) && file.schema == schemaDigest(file.version);
}

bool DataRecorder::load(std::string filename) try
{
    QFile file(QString::fromStdString(filename));
    if (_blockSize == 0 || !file.open(QIODevice::ReadOnly))
        return false;

    const bool versioned = file.peek(magic.size()) == magic;
    const auto legacySize = _blockSize - _legacyDefaults.size();
    QCryptographicHash hash(QCryptographicHash::Sha256);
    quint64 count = 0;
    size_t payloadSize = _blockSize;
    qint64 timeSize = sizeof(double);
    if (versioned)
    {
        const QByteArray header = file.read(headerSize);
        if (header.size() != headerSize)
            return false;
        const auto version = qFromLittleEndian<quint32>(header.constData() + 8);
        if (version < 1 || version > latestFormatVersion || version > std::max(2u, _schema.back().sinceVersion))
            return false;
        payloadSize = payloadSizeForVersion(version);
        if (qFromLittleEndian<quint32>(header.constData() + 12) != payloadSize + sizeof(double)
            || header.mid(24) != schemaDigest(version))
            return false;
        count = qFromLittleEndian<quint64>(header.constData() + 16);
        if (!matchesFileSize(file.size() - headerSize - digestSize, count, payloadSize + sizeof(double)))
            return false;
        hash.addData(header);
    }
    else
    {
        const QByteArray header = file.peek(16);
        if (header.size() < 8)
            return false;

        // Older builds used native size_t for the block size and record count.
        payloadSize = legacySize;
        timeSize = sizeof(float);
        const quint64 stride = payloadSize + timeSize;
        if (header.size() == 16 && qFromLittleEndian<quint64>(header.constData()) == payloadSize
            && matchesFileSize(file.size() - 16, qFromLittleEndian<quint64>(header.constData() + 8), stride))
        {
            count = qFromLittleEndian<quint64>(header.constData() + 8);
            if (!file.seek(16))
                return false;
        }
        else if (qFromLittleEndian<quint32>(header.constData()) == payloadSize
                 && matchesFileSize(file.size() - 8, qFromLittleEndian<quint32>(header.constData() + 4), stride))
        {
            count = qFromLittleEndian<quint32>(header.constData() + 4);
            if (!file.seek(8))
                return false;
        }
        else
            return false;
    }

    std::vector<Record> loaded;
    double previousTime = 0.0;
    for (quint64 i = 0; i < count; ++i)
    {
        const QByteArray bytes = file.read(timeSize + static_cast<qint64>(payloadSize));
        if (bytes.size() != timeSize + static_cast<qint64>(payloadSize))
            return false;
        const auto* raw = reinterpret_cast<const unsigned char*>(bytes.constData());
        const double time = versioned ? readValue<double>(raw) : readValue<float>(raw);
        if (!std::isfinite(time) || time < previousTime)
            return false;

        Record record{time, std::vector<unsigned char>(raw + timeSize, raw + bytes.size())};
        if (versioned)
            hash.addData(bytes);
        // Optional fields are appended in version order. Preserve the exact
        // authenticated prefix, then mark channels absent from old files.
        record.payload.insert(record.payload.end(), _legacyDefaults.end() - (_blockSize - payloadSize),
                              _legacyDefaults.end());
        if (!validPayload(record.payload))
            return false;
        loaded.push_back(std::move(record));
        previousTime = time;
    }
    if ((versioned && file.read(digestSize) != hash.result()) || !file.atEnd())
        return false;

    _records.swap(loaded);
    return moveFirst();
}
catch (const std::bad_alloc&)
{
    return false;
}
