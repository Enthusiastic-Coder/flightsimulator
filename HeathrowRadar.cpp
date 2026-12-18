#include "stdafx.h"
#include "HeathrowRadar.h"

HeathrowRadarRigidBody::HeathrowRadarRigidBody()
    : ObjMeshRigidBody("HeathrowRadar", QStringLiteral("heathrowradar.obj"),
        {{0.000923128042f, 26.6821175f, 1.16622353f},
         {79398.625f, 25.733532f, 5.83253384f,
          25.733532f, 15509.5586f, -5481.33643f,
          5.83253384f, -5481.33643f, 74984.2031f},
         {{-8.75477028f, 0.0f, -7.29214001f}, {8.74964046f, 52.8627014f, 9.40573025f}}})
{
    setMass(100);
    Matrix3x3D m;
    m.LoadIdentity();
    setInertiaMatrix(m);
    setCG(Vector3D());
    setEuler(0, 0, 0);
    setPosition(GPSLocation(51.473206,-0.454542));

    addForceGenerator( "RadarPivot", &_RadarPivot, 15 );
    JSONRigidBodyBuilder body(this);

    try
    {
        body.build(getPath() + "HeathrowRadar.body");
    }
    catch( const std::string& str )
    {
        std::cout << str << " : JSON config parse failed";
    }
}

void HeathrowRadarRigidBody::update(double dt)
{
    _rotation -= 360/ 4.0f * dt;
    _RadarPivot.setAngle(_rotation);
}

void HeathrowRadarRigidBody::drawWindTunnel(double dt)
{
}

void HeathrowRadarRigidBody::setRecorderHook(FlightRecorder &a)
{
    a.addDataRef( _rotation );
}
