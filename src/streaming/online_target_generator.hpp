#pragma once
#include "streaming_types.hpp"
#include <ruckig/ruckig.hpp>
namespace rocos::stream {
// Fixed capacity. Unused axes remain at rest and have finite positive limits.
class Generator {
    using Trajectory = ruckig::Trajectory<axes>;
    Limits limits_;
    ruckig::Ruckig<axes> otg_;
    ruckig::InputParameter<axes> input_;
    Trajectory path_, stop_, scratch_;
    Point committed_{}, pending_{};
    uint64_t tick_ = 0;
    uint64_t brake_tick_ = 0;
    bool stopping_ = false, at_end_ = false;
    bool plan(const Point&, const Target*, Trajectory&);
    bool safeBrake(const Trajectory&) const;
    bool safeStep(const Point&) const;

  public:
    explicit Generator(const Limits&);
    bool Reset(const Joints& q);
    // Output is tentative until the executor has submitted it successfully.
    bool Next(const Target* changed);
    bool Brake();
    void Commit();
    const Point& current() const { return committed_; }
    const Point& candidate() const { return pending_; }
    bool ended() const { return at_end_; }
    bool stationary() const;
};
}  // namespace rocos::stream
