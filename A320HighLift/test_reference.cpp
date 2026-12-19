#include "A320HighLiftReference.h"
#include <cassert>
#include <iomanip>
#include <iostream>
#include <limits>
using namespace A320HighLiftReference;
int main() {
    for(const auto& c: configurations) {
        assert(std::abs(evaluate(c,c.zeroLiftDeg).cl)<1e-9);
        assert(std::abs(evaluate(c,c.stallDeg).cl-c.clMax)<1e-9);
        assert(evaluate(c,c.stallDeg+5).cl<c.clMax);
        for(double a=-90;a<=90;a+=0.1) {
            const auto v=evaluate(c,a);
            assert(std::isfinite(v.cl)&&std::isfinite(v.cd)&&v.cd>=0);
            assert(v.cl<=c.clMax+1e-8);
        }
    }
    for(double a=-90;a<=90;a+=1) {
        for(int i=0;i<5;++i) {
            const auto l=evaluate(double(i),a),r=evaluate(double(i+1),a);
            const auto m=evaluate(i+0.5,a);
            assert(std::abs(m.cl-(l.cl+r.cl)*0.5)<1e-9);
            assert(std::abs(m.cd-(l.cd+r.cd)*0.5)<1e-9);
        }
    }
    assert(evaluate(std::numeric_limits<double>::quiet_NaN(),0).cl==0);
    std::cout<<"alpha_deg";
    for(const auto& c: configurations) std::cout<<",CL_"<<c.name;
    for(const auto& c: configurations) std::cout<<",CD_"<<c.name;
    std::cout<<"\n"<<std::fixed<<std::setprecision(5);
    for(double a=-30;a<=45;a+=0.25) {
        std::cout<<a;
        for(const auto& c: configurations) std::cout<<","<<evaluate(c,a).cl;
        for(const auto& c: configurations) std::cout<<","<<evaluate(c,a).cd;
        std::cout<<"\n";
    }
}
