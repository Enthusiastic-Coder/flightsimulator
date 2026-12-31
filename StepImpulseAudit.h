#pragma once
#include <functional>

// Optional, scoped to an isolated calibration step. Accumulate every solver
// branch, including the branches omitted by the last-sample force snapshot.
struct StepImpulseAudit
{
    inline static thread_local StepImpulseAudit* current=nullptr;
    Vector3D impulse{0,0,0};
    double branchY[8]{};
    struct Branch {
        double dt=0;
        Vector3D force{}, torque{}, applied{}, spring{}, angularChange{}, gyro{}, error{};
    };
    std::function<void(const Branch&,Vector3D,QuarternionD)> observe;
    Branch detail[8]{};
    Vector3D springWorld{};
    int branches=0;
    double peak=0;
};
