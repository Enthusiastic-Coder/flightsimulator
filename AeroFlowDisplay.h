#pragma once
#include "AeroFlow.h"
#include <jibbs/matrix/Matrix4x4.h>
#include "TrackerAircraftExterior.h"

#include <QElapsedTimer>
#include <QOpenGLBuffer>
#include <QOpenGLShaderProgram>
#include <memory>

class OpenGLPipeline;
class Renderer;

namespace AeroFlow
{
class Display
{
public:
    Display();
    ~Display();
    void reset();
    void release();
    void draw(Renderer&,const Frame&,Aircraft,const Options&,bool tunnel,bool rebuild=false);
    void preview(Renderer&,const Frame&,Aircraft,const AircraftExteriorPose&,const Options&,int width,int height);
    bool previewLoading() const;
    void orbit(double yaw,double pitch);
    void pan(double horizontal,double vertical);
    void zoom(double multiplier);
    void setView(int view);
    int pick(const Frame&,double u,double v) const;
    void selectPanel(int index) { _selected=index; _dirty=true; }
    const Statistics& statistics() const { return _stats; }
private:
    struct Impl;
    std::unique_ptr<Impl> _state;
    Statistics _stats;
    Matrix4x4D _clip;
    int _selected=-1;
    double _yaw=35,_pitch=18,_zoom=1;
    Vector3D _pan;
    bool _dirty=true;
};
}
