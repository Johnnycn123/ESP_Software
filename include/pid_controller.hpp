#ifndef PID_CONTROLLER_HPP
#define PID_CONTROLLER_HPP

#include <algorithm>
#include <cmath>

class PIDController {
public:
    PIDController(float kp, float ki, float kd, float out_min, float out_max)
        : kp_(kp), ki_(ki), kd_(kd), out_min_(out_min), out_max_(out_max),
          integral_(0.0f), prev_error_(0.0f), integral_limit_(0.0f),
          derivative_limit_(1e6f), anti_windup_enabled_(true),
          first_update_(true) {}

    // Runtime configuration interface
    void set_gains(float kp, float ki, float kd) { kp_ = kp; ki_ = ki; kd_ = kd; reset(); }
    void set_kp(float kp) { kp_ = kp; reset(); }
    void set_ki(float ki) { ki_ = ki; reset(); }
    void set_kd(float kd) { kd_ = kd; reset(); }
    
    float get_kp() const { return kp_; }
    float get_ki() const { return ki_; }
    float get_kd() const { return kd_; }
    void set_integral_limit(float limit) { integral_limit_ = (limit < 0.0f) ? -limit : limit; }
    void set_derivative_limit(float limit) { derivative_limit_ = (limit <= 0.0f) ? 1e6f : limit; }
    void set_anti_windup(bool enabled) { anti_windup_enabled_ = enabled; }

    float update(float target, float actual, float dt) {
        if (dt <= 0.0f) return 0.0f;
        float error = target - actual;
        // Suppress derivative kick on the very first sample after construction/reset:
        // align prev_error_ with current error so the initial derivative is 0.
        if (first_update_) {
            prev_error_ = error;
            first_update_ = false;
        }
        float p_out = kp_ * error;
        float derivative = (error - prev_error_) / dt;
        derivative = std::max(-derivative_limit_, std::min(derivative_limit_, derivative));
        float d_out = kd_ * derivative;
        prev_error_ = error;

        float candidate_integral = integral_ + error * dt;
        float i_limit = integral_limit_;
        if (i_limit <= 0.0f) {
            i_limit = (ki_ > 0.0f) ? (1.0f / ki_) : 0.0f;
        }
        if (i_limit > 0.0f) {
            candidate_integral = std::max(-i_limit, std::min(i_limit, candidate_integral));
        }

        float i_out_candidate = ki_ * candidate_integral;
        float output_candidate = p_out + i_out_candidate + d_out;
        // Conditional integration anti-windup:
        // only integrate when not saturating or when integral helps pull output back.
        bool should_integrate = true;
        if (anti_windup_enabled_) {
            if (output_candidate > out_max_ && error > 0.0f) should_integrate = false;
            if (output_candidate < out_min_ && error < 0.0f) should_integrate = false;
        }
        if (should_integrate) {
            integral_ = candidate_integral;
        }

        float output = p_out + ki_ * integral_ + d_out;
        return std::max(out_min_, std::min(out_max_, output));
    }

    void reset() { integral_ = 0.0f; prev_error_ = 0.0f; first_update_ = true; }
    void reset_integral_only() { integral_ = 0.0f; }

private:
    float kp_, ki_, kd_, out_min_, out_max_, integral_, prev_error_;
    float integral_limit_;
    float derivative_limit_;
    bool anti_windup_enabled_;
    bool first_update_;
};

#endif
