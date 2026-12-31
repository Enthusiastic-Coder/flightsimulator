#pragma once

// Optional, scoped to an isolated calibration step. Accumulate every solver
// branch, including the branches omitted by the last-sample force snapshot.
struct StepImpulseAudit
{
    inline static thread_local StepImpulseAudit* current=nullptr;
    Vector3D impulse{0,0,0};
    double branchY[8]{};
    int branches=0;
    double peak=0;
};
