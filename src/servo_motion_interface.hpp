#pragma once
#include "result.hpp"
namespace rocos {
// Optional hooks shared by the UDP servo and the local trajectory generator.
struct ServoMotionInterface {
    virtual ~ServoMotionInterface() = default;
    virtual void CompleteCycle(Result) = 0;
    virtual void Abort() = 0;
};
}  // namespace rocos
