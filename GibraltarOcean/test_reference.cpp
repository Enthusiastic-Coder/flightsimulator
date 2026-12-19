#include "OceanReference.h"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace GibraltarOcean;
int main() {
    auto zero=metres(36,-6); assert(zero.x==0 && zero.y==0);
    auto n=metres(37,-5); assert(n.x==90000 && n.y==111000);
    auto west=windTo(270); assert(std::abs(west.x-1)<1e-8 && std::abs(west.y)<1e-8);
    auto north=windTo(0); assert(north.y==-1);
    assert(std::abs(advanceClock(119.9,.2)-.1)<1e-8);
    assert(advanceClock(10,-1)==10 && advanceClock(0,1)==.25);
    assert(strength(-1)==0 && strength(25)==1 && strength(100)==1);
    assert(wakeStrength(.5)==0 && wakeStrength(5.5)==1);
    std::cout<<"Ocean coordinate, wind, phase and wake tests passed\n";
}
