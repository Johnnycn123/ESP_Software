#ifndef PID_CONTROLLER_HPP
#define PID_CONTROLLER_HPP

#include <algorithm>

class PIDController {
public:
    PIDController(float kp, float ki, float kd, float out_min, float out_max)
        : kp_(kp), ki_(ki), kd_(kd), out_min_(out_min), out_max_(out_max),
          integral_(0.0f), prev_error_(0.0f) {}

    // Bluetooth configuration interface
    void set_kp(float kp) { kp_ = kp; reset(); }
    void set_ki(float ki) { ki_ = ki; reset(); }
    void set_kd(float kd) { kd_ = kd; reset(); }
    
    float get_kp() const { return kp_; }
    float get_ki() const { return ki_; }
    float get_kd() const { return kd_; }

    float update(float target, float actual, float dt) {
        if (dt <= 0.0f) return 0.0f;
        float error = target - actual;
        float p_out = kp_ * error;
        integral_ += error * dt;
        
        // Anti-saturation limiting for integral term
        float i_limit = (ki_ > 0) ? (1.0f / ki_) : 0.0f;
        integral_ = std::max(-i_limit, std::min(i_limit, integral_));
        float i_out = ki_ * integral_;

        float d_out = kd_ * (error - prev_error_) / dt;
        prev_error_ = error;

        float output = p_out + i_out + d_out;
        return std::max(out_min_, std::min(out_max_, output));
    }

    void reset() { integral_ = 0.0f; prev_error_ = 0.0f; }

private:
    float kp_, ki_, kd_, out_min_, out_max_, integral_, prev_error_;
};

#endif