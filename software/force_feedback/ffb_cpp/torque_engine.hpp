#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ffb {
constexpr double pi = 3.14159265358979323846;
constexpr double radians(double degrees) { return degrees * pi / 180.0; }

struct Config {
    // Simulation / monitor parameters only; not validated hardware ratings.
    double full_scale = 1.0;       // raw game value corresponding to 100%
    double gain = 0.5;             // dimensionless
    double game_sign = 1.0;        // only game torque direction
    double torque_limit = 1.0;     // N m
    double slew = 10.0;            // N m/s
    double cutoff_hz = 20.0;        // 0 bypasses filter
    double damping = 0.0;          // N m/(rad/s), optional local effect
    double soft_k = 0.0;           // N m/rad
    double soft_c = 0.0;           // N m/(rad/s)
    double half_travel = radians(450.0); // virtual limit from center
    double soft_zone = radians(15.0);   // start soft-stop before limit
    double max_speed = radians(360.0);  // rad/s, illustrative only
    double max_dt = 0.10;          // s: don't integrate over long stalls

    void validate() const {
        const double v[] = {full_scale,gain,game_sign,torque_limit,slew,
            cutoff_hz,damping,soft_k,soft_c,half_travel,soft_zone,max_speed,max_dt};
        for (double x : v) if (!std::isfinite(x)) throw std::invalid_argument("Non-finite config");
        if (full_scale <= 0 || gain < 0 || gain > 1 ||
            (game_sign != 1 && game_sign != -1) ||
            torque_limit <= 0 || slew <= 0 || cutoff_hz < 0 ||
            damping < 0 || soft_k < 0 || soft_c < 0 ||
            half_travel <= 0 || soft_zone < 0 || soft_zone >= half_travel ||
            max_speed <= 0 || max_dt <= 0)
            throw std::invalid_argument("Invalid torque engine configuration");
    }
};

struct GameSample {
    double raw = 0.0;
    bool live = false;
    bool fresh = false; // established by packet-ID tracker, not force changes
};
struct WheelSample {
    double angle = 0.0; // rad, in motor-coordinate sign convention
    double speed = 0.0; // rad/s, same convention
    bool valid = false;
};

enum class Status { ok, no_game, no_wheel, invalid, over_speed, travel_limit, late };
inline const char* name(Status s) {
    switch(s) {
    case Status::ok:return "ok";
    case Status::no_game:return "no_game";
    case Status::no_wheel:return "no_wheel";
    case Status::invalid:return "invalid";
    case Status::over_speed:return "over_speed";
    case Status::travel_limit:return "travel_limit";
    case Status::late:return "late";
    }
    return "invalid";
}
struct Result {
    Status status = Status::invalid;
    double normalized = 0, filtered = 0, game = 0, damping = 0,
        soft_stop = 0, target = 0, command = 0;
};

/* Pure torque calculation: no OS APIs, no USB, no game SDK. */
class TorqueEngine {
    Config c_;
    double filtered_ = 0.0, previous_ = 0.0;
    Result stop(Status reason) {
        reset(); // safety stop bypasses slew limiter; no stale force retained
        Result r; r.status = reason; return r;
    }
public:
    explicit TorqueEngine(Config c) : c_(c) { c_.validate(); }
    void reset() { filtered_ = previous_ = 0.0; }
    Result update(GameSample g, WheelSample w, double dt) {
        if (!g.live || !g.fresh) return stop(Status::no_game);
        if (!w.valid) return stop(Status::no_wheel);
        if (!std::isfinite(g.raw) || !std::isfinite(w.angle) ||
            !std::isfinite(w.speed) || !std::isfinite(dt))
            return stop(Status::invalid);
        if (dt <= 0 || dt > c_.max_dt) return stop(Status::late);
        if (std::abs(w.speed) > c_.max_speed) return stop(Status::over_speed);
        if (std::abs(w.angle) >= c_.half_travel) return stop(Status::travel_limit);

        Result r; r.status = Status::ok;
        r.normalized = std::clamp(g.raw / c_.full_scale, -1.0, 1.0);
        // Exact discrete-time coefficient for a continuous first-order low-pass.
        const double alpha = c_.cutoff_hz == 0 ? 1.0 :
            -std::expm1(-2.0 * pi * c_.cutoff_hz * dt);
        filtered_ += alpha * (r.normalized - filtered_);
        r.filtered = filtered_;
        r.game = c_.game_sign * c_.gain * c_.torque_limit * filtered_;
        r.damping = -c_.damping * w.speed;

        const double start = c_.half_travel - c_.soft_zone;
        const double excess = std::max(0.0, std::abs(w.angle) - start);
        if (excess > 0) {
            const double side = w.angle > 0 ? 1.0 : -1.0;
            const double outward_speed = std::max(0.0, side * w.speed);
            r.soft_stop = -side * (c_.soft_k * excess + c_.soft_c * outward_speed);
        }
        const double sum = r.game + r.damping + r.soft_stop;
        if (!std::isfinite(sum)) return stop(Status::invalid);
        r.target = std::clamp(sum, -c_.torque_limit, c_.torque_limit);
        const double delta = c_.slew * dt;
        r.command = std::clamp(previous_ + std::clamp(r.target - previous_, -delta, delta),
                               -c_.torque_limit, c_.torque_limit);
        previous_ = r.command;
        return r;
    }
};
}
