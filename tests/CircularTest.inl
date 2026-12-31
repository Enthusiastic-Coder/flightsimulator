#include "CircularSurface.h"
#include "AircraftWheelContact.h"
inline int testCircular()
{
    using namespace CircularSurface;
    const auto& v=layout();
    auto old=vertices(40,1750,50,20,219,14,false);
    std::vector<QuadPlaneBoundaryT> cells;
    double seam=0;
    for(int i=0;i<14;i++) {
        if ((v[i]-v[218*14+i]).Magnitude()!=0) return 1;
        seam=std::max(seam,double((old[i]-old[218*14+i]).Magnitude()));
    }
    for (int i=0;i<218*14;++i) if (i%14!=13) {
        QuadPlaneBoundaryT q;
        q[0]=v[i+14];q[1]=v[i];q[2]=v[i+1];q[3]=v[i+15];
        cells.push_back(q);
    }
    std::printf("face,x,y,z,nx,ny,nz,gap,legacyAltitudeError,legacySeam_m,normalError_deg\n");
    int k=0;
    for(const auto& q:cells) for(int side=0;side<2;side++) {
        const auto p=(q[0].toDouble()+q[1+side].toDouble()+q[2+side].toDouble())/3.;
        Hit h;
        auto world=origin().position()+QVRotate(origin().makeQOrientation(),p);
        const GPSLocation gps(world);
        if (!query(cells,p,h) || std::abs(h.gap)>1e-6 || !query(cells,local(gps),h) || h.face!=k || std::abs(h.gap)>3e-6 ||
            !(h.normal.y>.9 && std::abs(h.normal.Magnitude()-1)<1e-6)) return 2;
        const auto n=QVRotate(~gps.makeQOrientation(),QVRotate(origin().makeQOrientation(),h.normal)).Unit();
        const auto up=QVRotate(contactFrame(n),Vector3F(0,1,0)).toDouble().Unit();
        if (!((up-n).Magnitude()<1e-6)) return 7;
        const double error=RadiansToDegrees(std::acos(std::clamp(up*n,-1.,1.)));
        std::printf("%d,%.10f,%.10f,%.10f,%.10f,%.10f,%.10f,%.12g,%.9g,%.9g,%.10g\n",k++,p.x,p.y,p.z,h.normal.x,h.normal.y,h.normal.z,h.gap,gps._height-p.y,seam,error);
    }
    for (double angle:{-30.,-20.,-15.,-10.,-5.,-3.,-1.,0.,1.,3.,5.,10.,15.,20.,30.}) {
        auto slope=DegreesToRadians(angle);
        Hit h;
        if(!triangle({0,0,0},{-1,-std::tan(slope),-1},{1,std::tan(slope),-1},{0,0,1},h)) return 3;
        if(std::abs(h.normal.x+std::sin(slope))>1e-8) return 4;
        auto t=Vector3D(0,0,-1)^h.normal;
        if(std::abs(t*h.normal)>1e-8 || std::abs(t.y-std::sin(slope))>1e-8) return 5;
    }
    for(int hz:{30,60,120,240}) for(double n:{0.,5000.}) for(double sign:{-1.,1.}) {
        AircraftWheel::Contact c;
        AircraftWheel::Parameters p;
        p.inertia=2;p.brakeForcePerDesignLoad=.6;
        c.surfaceFriction=.7;c.normal=n;c.speed=20;c.lateralSpeed=sign*3;c.omega=40;c.brakeRequest=1;
        AircraftWheel::resolveTyre(c,p,1./hz,.4,5000,true);
        if(!(std::hypot(c.longitudinal,c.lateral)<=.7*n+1e-8 && c.lateral*sign<=0 && c.longitudinal<=0)) return 6;
    }
    return 0;
}
