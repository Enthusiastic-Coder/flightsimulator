#include "stdafx.h"
#include "FlightRecorder.h"

#include <QCoreApplication>
#include <QDebug>
#include <QTemporaryDir>
#include <array>

namespace
{
struct Sample
{
    double altitude = 0.0;
    RecordedMouseJoystick mouse;
    float engineN1 = 0.0f;

    void bind(FlightRecorder& recorder)
    {
        recorder.addDataRef(altitude);
        recorder.hookMouseJoystick(mouse);
        recorder.addOptionalDataRef(engineN1, false, 6);
    }
};

int fail(const QString& message)
{
    qCritical().noquote() << message;
    return 1;
}
}

int main(int argc, char** argv)
{
    const QCoreApplication app(argc, argv);
    const QTemporaryDir directory;
    if (!directory.isValid())
        return fail(directory.errorString());
    const auto path = directory.filePath(QStringLiteral("Test replay \u00e9.bin"));

    // Exercise the discrete-channel prefix used by pre-engine recordings.
    {
        const auto legacy=directory.filePath("prefix5.bin");
        FlightRecorder before,after;
        double sourceHeight=200,readHeight=0;
        int state=1,readState=0;
        float absent=0;
        before.addDataRef(sourceHeight);
        before.addOptionalDataRef(state,true,5,2);
        before.recordInitialSample();
        sourceHeight=230;
        state=2;
        before.record(.5);
        after.addDataRef(readHeight);
        after.addOptionalDataRef(readState,true,5,2);
        after.addOptionalDataRef(absent,false,6);
        QString message;
        if (!before.save(legacy,&message)) return fail(message);
        const auto data=DataRecorder::inspect(legacy);
        if (!data || data->version!=5 || !after.accepts(*data) || !after.load(legacy.toStdString()) ||
            !after.seek(.5) || readState!=2 || readHeight!=230 || !after.seek(0) ||
            readState!=1 || readHeight!=200 || absent!=0)
            return fail(QStringLiteral("v5 prefix load or seek failed."));
    }

    Sample source;
    FlightRecorder writer;
    source.bind(writer);
    constexpr double initialAltitude = 1234.567890123;
    source.altitude = initialAltitude;
    source.mouse.available = 1;
    source.engineN1 = 25.5f;
    writer.recordInitialSample();
    source.altitude = 1250.25;
    source.mouse.x = 0.25;
    source.mouse.enabled = 1;
    source.mouse.buttonPressed = 1;
    source.engineN1 = 53.25f;
    writer.record(0.25);

    QString error;
    if (writer.save(directory.filePath(QStringLiteral("missing/test.bin")), &error) ||
        !error.contains(QStringLiteral("create the BIN staging file")) ||
        !error.contains(QStringLiteral("Qt file error")) || !writer.hasRecording())
        return fail(QStringLiteral("Expected a staging-file error and samples retained in memory. %1").arg(error));
    if (!writer.save(path, &error))
        return fail(error);

    source.altitude = 1500.0;
    writer.record(0.25);
    if (writer.save(path, &error) || !error.contains(QStringLiteral("already exists")))
        return fail(QStringLiteral("Saving to the same destination must fail. %1").arg(error));

    Sample restored;
    FlightRecorder reader;
    restored.bind(reader);
    const auto info = DataRecorder::inspect(path);
    if (!info || info->version != 6 || info->duration != 0.25 || !reader.accepts(*info))
        return fail(QStringLiteral("The published BIN header or duration was incorrect."));
    if (!reader.load(path.toStdString()) || reader.totalTime() != 0.25)
        return fail(QStringLiteral("The published BIN failed native replay validation."));
    if (!reader.seek(0.0) || restored.altitude != initialAltitude || restored.engineN1 != 25.5f ||
        restored.mouse.available != 1 || restored.mouse.enabled != 0 || restored.mouse.buttonPressed != 0)
        return fail(QStringLiteral("The initial replay sample did not round-trip."));
    if (!reader.seek(0.25) || restored.altitude != 1250.25 || restored.engineN1 != 53.25f ||
        restored.mouse.x != 0.25 || restored.mouse.enabled != 1 || restored.mouse.buttonPressed != 1)
        return fail(QStringLiteral("The final replay sample did not round-trip."));

    const auto bindIndependent=[&](FlightRecorder& recorder,Sample& base,std::array<float,4>& angles,int& marker) {
        base.bind(recorder);
        for (auto& angle:angles)
            recorder.addOptionalDataRef(angle,false,7);
        recorder.addOptionalDataRef(marker,true,7,1);
    };
    FlightRecorder independentReader, independentWriter;
    Sample independentSource, independentDestination;
    std::array<float,4> recorded{},received{};
    int present=0,receivedPresent=0;
    bindIndependent(independentReader,independentDestination,received,receivedPresent);
    if (!independentReader.accepts(*info) || !independentReader.load(path.toStdString()) ||
        !independentReader.seek(0) ||
        receivedPresent!=0 || received!=std::array<float,4>{} || independentDestination.engineN1!=25.5f)
        return fail(QStringLiteral("A v6 file did not load through the v7 prefix and missing-channel defaults."));
    bindIndependent(independentWriter,independentSource,recorded,present);
    present=1;
    recorded={1,2,-3,-4};
    independentWriter.recordInitialSample();
    recorded={3,6,-7,-8};
    independentWriter.record(.25);
    const auto extended=directory.filePath(QStringLiteral("Independent ailerons.bin"));
    if (!independentWriter.save(extended,&error))
        return fail(error);
    const auto v7=DataRecorder::inspect(extended);
    if (!v7 || v7->version!=7 || !independentReader.accepts(*v7) || reader.accepts(*v7) ||
        !independentReader.load(extended.toStdString()) || !independentReader.seek(.125) ||
        receivedPresent!=1 || received!=std::array<float,4>{2,4,-5,-6} ||
        !independentReader.seek(.25) || received!=recorded ||
        !independentReader.seek(0) || received!=std::array<float,4>{1,2,-3,-4})
        return fail(QStringLiteral("Independent v7 channels or native seeking were incorrect."));
    const auto bindWind = [&](FlightRecorder& recorder, Sample& sample, std::array<float,4>& angles,
                              int& presentAngles, Vector3D& wind, double& seconds, int& presentWind) {
        bindIndependent(recorder,sample,angles,presentAngles);
        recorder.addOptionalDataRef(wind.x,false,8);
        recorder.addOptionalDataRef(wind.y,false,8);
        recorder.addOptionalDataRef(wind.z,false,8);
        recorder.addOptionalDataRef(seconds,false,8);
        recorder.addOptionalDataRef(presentWind,true,8);
    };
    FlightRecorder windWriter,windReader;
    Sample windy,windDestination;
    Vector3D wind,readWind;
    double seconds=0,readSeconds=0;
    int haveWind=0,readHaveWind=0;
    bindWind(windReader,windDestination,received,receivedPresent,readWind,readSeconds,readHaveWind);
    for (const auto& legacy : {path,extended})
    {
        const auto old=DataRecorder::inspect(legacy);
        if (!old || !windReader.accepts(*old) || !windReader.load(legacy.toStdString()) ||
            !windReader.seek(.125) || readHaveWind!=0 || !(readWind==Vector3D{}) || readSeconds!=0)
            return fail(QStringLiteral("Legacy replay exposed fabricated wind data."));
    }
    bindWind(windWriter,windy,recorded,present,wind,seconds,haveWind);
    wind={-7,0,2};
    seconds=100;
    haveWind=1;
    windWriter.recordInitialSample();
    wind={-11,4,-2};
    seconds=100.25;
    windWriter.record(.25);
    const auto windyPath=directory.filePath(QStringLiteral("Windy flight.bin"));
    if (!windWriter.save(windyPath,&error))
        return fail(error);
    const auto v8=DataRecorder::inspect(windyPath);
    if (!v8 || v8->version!=8 || !windReader.accepts(*v8) || !windReader.load(windyPath.toStdString()) ||
        !windReader.seek(.125) || !(readWind==Vector3D(-9,2,0)) || readSeconds!=100.125 || readHaveWind!=1 ||
        !windReader.seek(0) || !(readWind==Vector3D(-7,0,2)) || readSeconds!=100)
        return fail(QStringLiteral("v8 wind channels failed round trip and seek."));
    return 0;
}
