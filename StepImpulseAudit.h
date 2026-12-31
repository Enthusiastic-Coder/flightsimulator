#pragma once
#include <functional>
#include <array>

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
    // The eight branchY columns are a legacy CSV preview only. Stream
    // detailed leaves synchronously, without a fixed-length sample array.
    Branch detail[8]{}; // fixed-width 4E preview, independent of observer
    std::array<Vector3D,4> torqueWorld{};
    int expected=1, stored=0, nestedIndex=0;
    double elapsed=0;
    int dropped() const { return branches-stored; }
    bool complete() const { return expected==branches && !dropped(); }
    void emitBranch(const Branch& b,Vector3D omega,QuarternionD q) {
        if (branches>0 && branches<=8) detail[branches-1]=b;
        if (observe) { observe(b,omega,q); ++stored; }
        elapsed+=b.dt;
    }
    Vector3D springWorld{};
    int branches=0;
    double peak=0;
};
