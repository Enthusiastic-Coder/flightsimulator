#include "ShadowReference.h"
#include <cassert>
#include <iostream>
using namespace ShadowReference;
int main() {
    for(int res:{1024,2048}) {
        for(double x:{-2.013,-.94,.1,2.41}) {
            double snapped=(x+clipSnap(x,res))*res*.5;
            assert(std::abs(snapped-std::round(snapped))<1e-9);
            assert(std::abs(clipSnap(x,res))<=1./res+1e-12);
        }
        assert(bias(nearMap,res)>0. && bias(nearMap,res)<.001);
    }
    assert(nearMap.widthMetres<middleMap.widthMetres && middleMap.widthMetres<farMap.widthMetres);
    std::cout<<"Shadow texel snap, extent and bias checks passed\n";
}
