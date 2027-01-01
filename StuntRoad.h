#pragma once
#include "CircularSurface.h"
#include <array>
#include <algorithm>
#include <limits>

// Local east/up/south. Each pair of consecutive edges forms one planar
// trapezoid. Both rendered triangles share its plane and material side.
class JSONRigidBody;
namespace Proving {
void observe(JSONRigidBody&,double,Vector3D);
using V=Vector3D;
constexpr double g=9.80665, pi=3.141592653589793;
inline GPSLocation origin(){return GPSLocation(51.440,-.435,65);}
inline V local(V position){return QVRotate(~origin().makeQOrientation(),position-origin().position());}
struct Strip {
    V a,b,n;
    double width,angle,k;
    int part; // approach, loop, exit, ramp, landing
};
struct Hit {V point{},normal{};double travel=0;int index=-1;};
struct Track {
    std::vector<Strip> cells;
    V start,entry,exit,jump,lip,landing;
    double radius=0,width=0;
    struct Block {V lo,hi;int begin,end;};
    std::vector<Block> blocks;
    void build(int preset,double launch){
        cells.clear();blocks.clear();
        const bool original=preset<3;
        radius=preset==0?15:preset==1?50:preset==2?10:30;
        width=preset==2?7:original?10:5;
        V p{};
        auto add=[&](V d,int part,double a=0.,double k=0.,double w=0.){
            cells.push_back({p,p+d,(V(1,0,0)^d).Unit(),w?w:width,a,k,part});p+=d;
        };
        auto flat=[&](double length,int part){
            for(int i=0;i<int(length);++i)add({0,0,-1},part,part==2?360:0);
        };
        // Port of RingRoadOpenGL::Initialise. Translate the first edge to
        // the new datum and centre its width. Keep the float loop bound.
        if(original){
            const double step=preset==2?10:1,dir=preset==0?-.05:preset==1?-.2:-1;
            const double ds=2*pi*radius*step/360.;
            const float extra=float(40/ds);
            const auto bend=MathSupport<double>::MakeQOrientation(-step,-dir,0);
            const auto lead=MathSupport<double>::MakeQOrientation(0,-dir,0);
            V d(0,.02,-ds);
            int count=0;
            for(double a=-extra;a<360+extra;a+=step){
                const bool turn=a>0 && a<370;
                d=QVRotate(turn?bend:lead,d);
                if(turn && !count)entry=p;
                if(turn)++count;
                add(d,turn?1:count?2:0,count*step,turn?1/radius:0.);
            }
            exit=p;
            // Extend backwards along the first authored segment.
            auto originalCells=cells;
            cells.clear();
            V unit=originalCells.front().b.Unit();
            // Ease the new run-up to the archived nonzero entry gradient.
            std::vector<V> steps;
            p={};
            for(int i=0;i<650;++i){
                V v=unit;v.y*=std::max(0.,(i-590)/59.);
                steps.push_back(v.Unit());p-=steps.back();
            }
            start=p;
            for(auto v:steps)add(v,0);
            cells.insert(cells.end(),originalCells.begin(),originalCells.end());p=exit;
        } else {
            // Continuous pitch, equal steps of projected arc. Ease the
            // pitch rate at the bottom in the variable-curvature control.
            const double length=2*pi*radius;
            const double slope=6.5/length;
            p={-650*slope,0,650};start=p;
            for(int i=0;i<650;++i)add({slope,0,-1},0);
            entry=p;
            const double e=preset==4?.38:0;
            for(int i=0;i<1440;++i){
                double t=(i+.5)*2*pi/1440,theta=t-e*std::sin(t);
                add(V(slope,std::sin(theta),-std::cos(theta))*(length/1440),1,
                    theta*180/pi,(1-e*std::cos(t))/radius);
            }
            exit=p;
        }
        // A separate reachable jump straight clear of all loop layers.
        // Connect to the final segment along its projected heading.
        auto last=(cells.back().b-cells.back().a).Unit();
        if(!original){
            // Continue the helix heading through the ramp. Widen only
            // beyond the lower crossing, so entrance and exit stay disjoint.
            const double slope=6.5/(2*pi*radius);
            for(int i=0;i<150;++i)add({slope,0,-1},2,360,0,i<40?width:12.);
            jump=p;
            for(int i=0;i<65;++i)add({slope,0,-1},2,360,0,12.);
        }else{
        if(last.z<-.3){
            for(int j=0;j<35;++j)add((last*(34.-j)+V(0,0,-1)*(j+1.)).Unit(),2,360);
        }
        flat(90,2);jump=p;flat(65,2);
        }
        for(int i=0;i<160;++i){
            const double t=(i+.5)/160,angle=launch*pi/180*(.5-.5*std::cos(pi*t));
            add({original?0:.25*6.5/(2*pi*radius),.25*std::sin(angle),-.25*std::cos(angle)},3,angle*180/pi,
                launch*pi*pi/14400*std::sin(pi*t),12.);
        }
        lip=p;p.y=jump.y;p.z-=6;landing=p;
        for(int j=0;j<400;++j)add({0,0,-1},4,0,0,22);
        for(int i=0;i<int(cells.size());i+=16){
            Block box{cells[i].a,cells[i].a,i,std::min(i+16,int(cells.size()))};
            for(int j=i;j<box.end;++j){
                auto& c=cells[j];
                for(auto v:{c.a,c.b}){
                    box.lo.x=std::min(box.lo.x,v.x-c.width/2);box.hi.x=std::max(box.hi.x,v.x+c.width/2);
                    box.lo.y=std::min(box.lo.y,v.y);box.hi.y=std::max(box.hi.y,v.y);
                    box.lo.z=std::min(box.lo.z,v.z);box.hi.z=std::max(box.hi.z,v.z);
                }
            }
            blocks.push_back(box);
        }
    }
    bool query(V p,V axis,Hit& hit,double low,double high,bool point=false,double radius=0,double shortest=-1e9,int previous=-1,double expected=-1,V sweep={})const{
        hit={};double best=1e10;
        const double reach=std::max(std::abs(low),std::abs(high))+.001;
        for(auto& box:blocks){
            if(p.x<box.lo.x-reach||p.x>box.hi.x+reach||p.y<box.lo.y-reach||
               p.y>box.hi.y+reach||p.z<box.lo.z-reach||p.z>box.hi.z+reach)continue;
            for(int j=box.begin;j<box.end;++j){
                auto& c=cells[j];
                const V ray=point?-c.n:axis;
                const double incidence=-(ray*c.n);
                if(incidence<.32)continue;
                double d=((p-c.a)*c.n)/incidence;
                if(d<low || d>high)continue;
                // Reject a new face whose offset plane was already behind
                // the tyre on the previous leaf. Adjacency never creates a hit.
                const double length=d-radius/incidence;
                if(radius>0 && length<shortest && (previous<0 || std::abs(j-previous)>1))continue;
                const bool neighbour=previous>=0 && std::abs(j-previous)<=1;
                // Signed distance of a newly encountered hull plane at
                // the preceding point. Ignore a back-face entry from below.
                if(point && expected>=0 && !neighbour && d-sweep*c.n<-.002)continue;
                const double score=expected>=0 && !point?std::abs(length-expected):std::abs(d);
                if(score>=best)continue;
                auto q=p+ray*d;
                V v=c.b-c.a;v.x=0;
                double u=((q-c.a)*v)/(v*v);
                if(u< -1e-8||u>1+1e-8||std::abs(q.x-c.a.x-u*(c.b.x-c.a.x))>c.width*.5)continue;
                best=score;hit={q,c.n,d,j};
            }
        }
        return hit.index>=0;
    }
};
inline double minimum(double r){return std::sqrt(5*g*r);}
inline double flight(double vy,double height){return (vy+std::sqrt(vy*vy+2*g*height))/g;}
struct Patch {V from{},road{},n{};double load=0,travel=0,slip=0,rim=0,work=0;int face=-1;};
struct State {
    Track track;
    void* car=nullptr;
    bool visible=false;
    int preset=-1,launch=0,camera=0;
    std::array<Patch,4> wheel{};
    double structure=0,penetration=0,damping=0,brake=0,tyre=0,drive=0;
    double time=0,air=0,maxAir=0,peak=0,highest=0,impact=0,entrySpeed=0,angle=0,curvature=0;
    double speed=0,total=0,landingNs=0,vertical=0,bodyG=0,landingTime=-1;
    int loaded=0,part=-1,saturated=0;
    long long queryNs=0,queries=0;
    double stopJ=0,lastStopJ=0;
    bool profile=false,filtered=false,swept=false;
    std::array<const void*,32> hullId{};
    std::array<int,32> hullFace{};
    int hullCount=0;
    double residual=0,work=0;
    int iterations=0,exhausted=0;
    std::vector<V> path;
    void clear(){
        auto saved=std::move(track);int i=preset,j=launch,k=camera;
        *this=State{};track=std::move(saved);preset=i;launch=j;camera=k;visible=true;
    }
};
inline State lab;
}
