#include "SR22Reference.h"
#include <fstream>
#include <iomanip>
#include <string>
using namespace SR22Reference;
// First-pass section curves for the project's existing AoaClData parser.
// Invert only its incompressible finite-wing correction. The target is still
// approximate because the real subelement area, tail, incidence and forces vary.
int main() {
    for(unsigned i=0;i<4;++i) {
        std::string name=i<3?std::array<std::string,3>{"sr22_clean.afl","sr22_half.afl","sr22_full.afl"}[i]:"sr22_tail.afl";
        std::ofstream f("Models/SR22/"+name);
        if(!f) return 1;
        f<<"I\n700 version\n// FlightSimulator provisional section data; not a measured polar\nalpha cl cd cm:\n";
        for(int a=-1800;a<=1800;a+=(a<-200||a>=200)?10:1) {
            const double alpha=a/10.;
            double cl,cd;
            if(i<3) {
                const auto c=evaluate(configs[i],alpha);
                const double K=pi*ar*oswald;
                cl=c.cl/(1-std::abs(c.cl)/K);
                // Profile-only estimate; no total drag or induced drag in AFL.
                cd=.011+.011*i+.012*cl*cl+.9*smooth((std::abs(alpha)-16)/29)*std::pow(std::sin(alpha*pi/180),2);
            } else {
                // Approximate symmetrical tail section before finite-wing correction.
                const double aa=std::remainder(alpha,180.);
                cl=mix(std::clamp(.10*aa,-1.25,1.25),1.1*std::sin(2*alpha*pi/180),smooth((std::abs(aa)-12)/25));
                cd=.009+.012*cl*cl+1.1*std::pow(std::sin(alpha*pi/180),2)*smooth((std::abs(aa)-12)/30);
            }
            f<<std::fixed<<std::setprecision(1)<<alpha<<" "<<std::setprecision(6)<<cl<<" "<<cd<<" 0.000000\n";
        }
    }
}
