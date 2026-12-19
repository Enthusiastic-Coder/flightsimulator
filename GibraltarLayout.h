#pragma once
#include <array>
#include <cmath>
#include <vector>

namespace GibraltarLayout {
// East physical pavement end, calculated from published threshold midpoint,
// nominal 1798 m pavement and 1528 m LDA. Local +lateral is north (right of RWY27).
inline constexpr double eastLat=36.1515276131, eastLon=-5.3396765779;
inline constexpr float heading=-92.5f, length=1798.f, width=45.f;
inline constexpr char runwayTerrainTile[] = "n36w006";
inline constexpr char runwayTerrainCacheVersion[] = "runway-grade-v1";
inline constexpr short runwayElevationMetres = 4; // Height samples use whole metres.
inline constexpr float eastThreshold=133.f, westThreshold=1661.f;
inline constexpr double glideSlope=3., meht=31.*0.3048;
inline constexpr float eastRed=eastThreshold-61.f, westRed=westThreshold+91.f;
inline constexpr float edgeSpacing=90.f, approachLength=300.f;
inline constexpr double towerLat=36.15259, towerLon=-5.34813;
struct Point { float lateral, along; };
struct Route { char name; std::vector<Point> points; };
// Provisional diagram-based routes, NOT surveyed OSM centre lines.
inline const std::array<Route,5> routes{{
    {'A',{{0,755},{32,755},{64,755}}},
    {'B',{{64,265},{64,410},{64,620},{64,755}}},
    {'C',{{0,960},{-32,960},{-65,960},{-100,915}}},
    {'D',{{0,780},{-32,780},{-65,780},{-100,815}}},
    {'E',{{0,265},{32,265},{64,265}}}
}};

enum class Colour { White, Green, Red, Blue };
enum class Gate { Always, EastApproach, WestApproach, EastEnd, WestEnd };
enum class Kind { Steady, Papi };
struct Lamp { Point p; float height; Colour colour; Gate gate; Kind kind; int index=-1; bool overWater=false; };
inline std::vector<Lamp> makeLamps() {
    std::vector<Lamp> v;
    auto add=[&](float x,float s,float h,Colour c,Gate g=Gate::Always,Kind k=Kind::Steady,int i=-1,bool sea=false){
        v.push_back({{x,s},h,c,g,k,i,sea});
    };
    for(float s=45;s<length;s+=edgeSpacing)
        for(float x:{-width/2,width/2}) add(x,s,.22f,Colour::White);
    for(int side=0;side<2;++side) {
        const float t=side==0?eastThreshold:westThreshold;
        const float stop=side==0?eastRed:westRed;
        const float dir=side==0?1.f:-1.f;
        const Gate arr=side==0?Gate::EastApproach:Gate::WestApproach;
        const Gate end=side==0?Gate::EastEnd:Gate::WestEnd;
        for(int i=0;i<12;++i){
            const float x=-width/2+width*i/11;
            add(x,t,.22f,Colour::Green,arr);
            add(x,stop,.22f,Colour::Red,end);
        }
        for(float sign:{-1.f,1.f}){
            for(int n=1;n<=4;++n) add(sign*(width/2+2*n),t,.32f,Colour::Green,arr);
            const float s=t+dir*static_cast<float>(meht/std::tan(glideSlope*3.141592653589793/180.));
            for(int n=0;n<4;++n) add(sign*(54.f-6.f*n),s,.55f,Colour::White,arr,Kind::Papi,n);
        }
        // Simplified steady SALS stations and 300 m crossbar; not Heathrow strobes.
        for(int d=30;d<=300;d+=30) {
            const float s=t-dir*d;
            add(0,s,.8f,Colour::White,arr,Kind::Steady,-1,s<0||s>length);
            if(d==300) for(int j=1;j<=5;++j) for(float sign:{-1.f,1.f})
                add(sign*j*3.f,s,.8f,Colour::White,arr,Kind::Steady,-1,s<0||s>length);
        }
    }
    // Blue side lights on the provisional taxiway routes only, no lights on runway.
    constexpr float taxiWidth=19;
    for(const auto& route:routes) for(std::size_t k=1;k<route.points.size();++k){
        auto a=route.points[k-1],b=route.points[k]; float dx=b.lateral-a.lateral,ds=b.along-a.along;
        float d=std::hypot(dx,ds);
        if(d<.01f)continue;
        for(float z=7.5f;z<d;z+=15.f) for(float sign:{-1.f,1.f}){
            const float x=a.lateral+dx*z/d-sign*ds/d*taxiWidth/2;
            const float s=a.along+ds*z/d+sign*dx/d*taxiWidth/2;
            if(std::abs(x)>width/2+2) add(x,s,.3f,Colour::Blue);
        }
    }
    return v;
}
} // namespace GibraltarLayout
