#pragma once

// Same-thread trace only. Cleared before each calibration step.
namespace FeedbackShadow {
struct Result {
    bool valid=false;
    double pitch[3]{};
};
inline thread_local Result current{};
}
