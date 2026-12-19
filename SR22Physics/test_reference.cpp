#include "SR22Reference.h"
#include <cassert>
#include <iostream>
#include <iomanip>
using namespace SR22Reference;
int main() {
    for(const auto& c:configs) {
        assert(std::abs(evaluate(c,c.zeroLift).cl)<1e-8);
        assert(std::abs(evaluate(c,c.stallAoA).cl-clMax(c))<1e-8);
        assert(evaluate(c,c.stallAoA+5).cl<clMax(c));
        const double v=std::sqrt(2*massMax*g/(rho0*area*clMax(c)))/knot;
        assert(std::abs(v-c.stallKcas)<1e-8);
        for(double a=-180;a<=180;a+=.1) {
            const auto cfs=evaluate(c,a);
            assert(std::isfinite(cfs.cl)&&std::isfinite(cfs.cd)&&cfs.cd>=0);
        }
    }
    double flap=0;
    for(int i=0;i<80;++i) flap=updateFlap(flap,2,.1);
    assert(std::abs(flap-32)<1e-8);
    assert(updateFlap(31,0,100)==0);
    assert(thrust(0,rho0,0)==0);
    assert(thrust(1,rho0,0)>thrust(1,rho0,50));
    assert(thrust(1,.8,50)<thrust(1,rho0,50));
    for(double v=0;v<150;v+=1) {
        double T=thrust(1,rho0,v);
        assert(T>=0 && T*v<=powerRated*.78+1e-5);
    }
    assert(std::abs(advancePropeller(0,2700,1./45))<1e-8);
    std::cout<<std::fixed<<std::setprecision(6);
    std::cout<<"alpha_deg,CL_0,CL_50,CL_100,CD_0,CD_50,CD_100\n";
    for(double a=-30;a<=45;a+=.25) {
        std::cout<<a;
        for(auto c:configs) std::cout<<","<<evaluate(c,a).cl;
        for(auto c:configs) std::cout<<","<<evaluate(c,a).cd;
        std::cout<<"\n";
    }
}
