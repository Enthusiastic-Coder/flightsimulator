#pragma once

// Only set during synchronous, isolated benchmark steps. Ordinary play
// and manual inspection never use the scripted driver or test plane.
namespace GroundExperiment {
struct Inputs {
    double steer=0,accelerator=0;
    bool progressive=false,plane=false;
    bool circularGrip=false,tangentSlip=false;
    double dx=0,dz=0;
};
inline thread_local const Inputs* driver=nullptr;
}
