#ifndef __CAMERA_VIEW__
#define __CAMERA_VIEW__

#include <string>
#include <jibbs/vector/vector3.h>
#include <jibbs/gps/GPSLocation.h>
#include <interfaces.h>

class CameraView : public IFilePersist, public IJsonPersist
{
public:
    virtual ~CameraView() = default;

    void setDescription(std::string str);
    void setPosition(const Vector3D& loc);
    void setPosition(const GPSLocation& loc);
    void setOrientation(const Vector3F& orientation);
    void setZoom(double zoom);
    void setSmoothMode(bool bSmoothTransition);
    void setFixedTrackingMode(bool fixedTracking);
    void setXOrientation(float x);
    void setYOrientation(float y);
    void setZOrientation(float z);

    void incrZoom(double diff);
    void incrOrientation(const Vector3F &v);
    void incrOrientation(float dx, float dy, float dz);

    std::string getDescription() const;
    GPSLocation getPosition() const;
    Vector3F getOrientation() const;
    double getZoom() const;
    bool getSmoothMode() const;
    bool getFixedTrackingMode() const;

// IFilePersist
    void persistReadState(FILE* fPersistFile) override;
    void persistWriteState(FILE* fPersistFile) override;

// IJsonPersist
    void persistReadState(const QJsonObject& doc) override;
    void persistWriteState(QJsonObject& doc) override;

private:
    std::string _description;
    GPSLocation _location;
    Vector3F _orientation;
    double _zoom = 1.0;
    bool _bSmoothTransition = true;
    bool _fixedTrackingMode = false;
};


#endif
