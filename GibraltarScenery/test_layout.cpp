#include "GibraltarLayout.h"
#include <cassert>
#include <iostream>
using namespace GibraltarLayout;
int main(){
    static_assert(westThreshold-eastThreshold==1528);
    static_assert(length==1798 && width==45);
    int papi=0,green=0,red=0,white=0,blue=0,sea=0;
    for(auto l:makeLamps()){
        assert(std::isfinite(l.p.lateral)&&std::isfinite(l.p.along));
        if(l.kind==Kind::Papi) {++papi;assert(l.index>=0&&l.index<=3);}
        switch(l.colour) {
        case Colour::Green:++green;break;
        case Colour::Red:++red;break;
        case Colour::White:++white;break;
        case Colour::Blue:++blue;assert(std::abs(l.p.lateral)>width/2);break;
        }
        if(l.overWater){++sea;assert(l.p.along<0||l.p.along>length);}
    }
    assert(papi==16&&green==40&&red==24&&sea>0&&blue>0);
    std::cout<<papi<<" PAPI, "<<green<<" green, "<<red<<" red, "<<white<<" white (incl PAPI), "<<blue<<" blue, "<<sea<<" over-water fixtures\n";
}
