#include "online_target_generator.hpp"
namespace rocos::stream {
Generator::Generator(const Limits& l) : limits_(l), otg_(l.dt) {
    for (size_t i = 0; i < axes; ++i) {
        input_.max_velocity[i] = i < l.dof ? l.v[i] : 1.;
        input_.max_acceleration[i] = i < l.dof ? l.a[i] : 1.;
        input_.max_jerk[i] = i < l.dof ? l.j[i] : 1.;
    }
}
bool Generator::Reset(const Joints& q) {
    if (!limits_.valid()) return false;
    pending_ = committed_ = {q, {}, {}};
    stopping_ = false;
    at_end_ = true;
    tick_ = brake_tick_ = 0;
    return safeStep(pending_) && plan(committed_, nullptr, stop_) && safeBrake(stop_);
}
bool Generator::plan(const Point& p, const Target* goal, Trajectory& out) {
    using namespace ruckig;
    input_.current_position = p.q;
    input_.current_velocity = p.v;
    input_.current_acceleration = p.a;
    input_.target_position = goal ? goal->q : p.q;
    input_.target_velocity = goal && goal->has_dq ? goal->dq : Joints{};
    input_.control_interface = goal ? ControlInterface::Position : ControlInterface::Velocity;
    input_.synchronization = goal ? Synchronization::Time : Synchronization::None;
    input_.duration_discretization =
        goal ? DurationDiscretization::Discrete : DurationDiscretization::Continuous;
    return otg_.calculate(input_, out) == ruckig::Result::Working && std::isfinite(out.get_duration()) &&
           out.get_duration() >= 0;
}
// A cubic lies in its Bernstein control hull. Bound both position and
// directional speed on every constant-jerk piece, independently of duration.
bool Generator::safeBrake(const Trajectory& traj) const {
    auto profiles = traj.get_profiles();
    const auto& l = limits_;
    for (unsigned i = 0; i < l.dof; ++i) {
        const auto& p = profiles[0][i];
        if (std::abs(p.v.back()) > 1e-8 || std::abs(p.a.back()) > 1e-8) return false;
        auto bounded = [&](double d, double x, double y, double v, double w, double a, double j) {
            double lo = std::min({x, y, x + v * d / 3, y - w * d / 3});
            double hi = std::max({x, y, x + v * d / 3, y - w * d / 3});
            // Velocity is quadratic. Its only possible interior extremum is at a(t) = 0.
            const double t = j == 0 ? 0. : std::clamp(-a / j, 0., d);
            const double m = v + t * (a + .5 * j * t);
            if (!(d > 0 && std::isfinite(x + y + v + w + m) && lo >= l.lo[i] && hi <= l.hi[i] &&
                  std::abs(j) <= l.j[i] + 1e-8 && std::abs(a) <= l.a[i] + 1e-8 &&
                  std::abs(a + j * d) <= l.a[i] + 1e-8))
                return false;
            auto speed = [&](double gap) {
                return std::min(l.v[i], std::max(0., std::sqrt(2 * l.decel[i] * gap) - l.offset[i]));
            };
            if (std::max({v, w, m}) > speed(l.hi[i] - hi) + 1e-9 ||
                std::min({v, w, m}) < -speed(lo - l.lo[i]) - 1e-9)
                return false;
            return true;
        };
        // A rounding residual at the acceleration bound can cause Ruckig
        // to prepend a tiny recovery phase. Validate that phase as well.
        const auto& b = p.brake;
        for (size_t k = 0; k < 2 && b.duration > 0; ++k) {
            if (b.t[k] == 0) continue;
            auto [y, w, a] = ruckig::integrate(b.t[k], b.p[k], b.v[k], b.a[k], b.j[k]);
            if (!bounded(b.t[k], b.p[k], y, b.v[k], w, b.a[k], b.j[k])) return false;
        }
        for (size_t k = 0; k < 7; ++k) {
            if (p.t[k] != 0 && !bounded(p.t[k], p.p[k], p.p[k + 1], p.v[k], p.v[k + 1], p.a[k], p.j[k]))
                return false;
        }
    }
    return true;
}
bool Generator::safeStep(const Point& x) const {
    const auto& l = limits_;
    for (unsigned i = 0; i < l.dof; ++i) {
        double gap = x.v[i] > 0 ? l.hi[i] - x.q[i] : x.q[i] - l.lo[i];
        if (!(x.q[i] >= l.lo[i] && x.q[i] <= l.hi[i] &&
              std::abs(x.q[i] - committed_.q[i]) <= l.v[i] * l.dt + 1e-12 &&
              std::abs(x.v[i]) <= l.v[i] + 1e-9 &&
              std::abs(x.v[i]) <= std::max(0., std::sqrt(2 * l.decel[i] * gap) - l.offset[i]) + 1e-9 &&
              std::abs(x.a[i]) <= l.a[i] + 1e-8 &&
              std::abs(x.a[i] - committed_.a[i]) <= l.j[i] * l.dt + 1e-8))
            return false;
    }
    return true;
}
bool Generator::Next(const Target* changed) {
    if (changed) {
        if (!limits_.accepts(*changed) || !plan(committed_, changed, path_)) return false;
        tick_ = 0;
    } else if (at_end_ || stopping_)
        return false;
    double duration = path_.get_duration();
    double t = (tick_ + 1) * limits_.dt;
    at_end_ = t + 1e-12 >= duration;
    path_.at_time(at_end_ ? duration : t, pending_.q, pending_.v, pending_.a);
    if (!safeStep(pending_) || !plan(pending_, nullptr, scratch_) || !safeBrake(scratch_)) return false;
    stopping_ = false;
    return true;
}
bool Generator::Brake() {
    stopping_ = true;
    auto duration = stop_.get_duration();
    double t = (brake_tick_ + 1) * limits_.dt;
    at_end_ = t + 1e-12 >= duration;
    stop_.at_time(std::min(duration, t), pending_.q, pending_.v, pending_.a);
    return safeStep(pending_);
}
void Generator::Commit() {
    committed_ = pending_;
    if (stopping_)
        ++brake_tick_;
    else {
        ++tick_;
        brake_tick_ = 0;
        stop_ = scratch_;
    }
}
bool Generator::stationary() const {
    for (unsigned i = 0; i < limits_.dof; ++i)
        if (std::abs(committed_.v[i]) > 1e-8 || std::abs(committed_.a[i]) > 1e-8) return false;
    return true;
}
}  // namespace rocos::stream
