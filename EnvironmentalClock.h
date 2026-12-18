#pragma once

#include <QDateTime>
#include <QJsonObject>
#include <jibbs/vector/vector3.h>

struct SkyConditions
{
    Vector3F sunDirection;
    Vector3F moonDirection;
    Vector3F brightness;
    float daylight = 0;
    float twilight = 0;
    float sunStrength = 0;
    int season = 0;
};

SkyConditions calculateSky(const QDateTime& utc, double latitude, double longitude);

class EnvironmentalClock
{
public:
    QDateTime utc() const;
    bool isLive() const { return _live; }
    void selectLive() { _live = true; }
    void selectUtc(QDate date, QTime time);
    void selectTime(QTime time);
    QJsonObject save() const;
    void restore(const QJsonObject& state);

private:
    QDateTime _manualUtc;
    bool _live = true;
};
