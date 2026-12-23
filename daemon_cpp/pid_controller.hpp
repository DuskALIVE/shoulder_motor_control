#pragma once

#include <cmath>
#include <algorithm>

namespace exo {

struct PidConfig {
    double kp = 2.0;
    double ki = 0.2;
    double kd = 0.15;
    double out_min = -1.5;
    double out_max = 1.5;
    double i_limit = 0.8;       // anti-windup integral clamp (N*m)
    double d_lpf_alpha = 0.25;  // derivative low-pass filter alpha in (0, 1]
    double max_slew_rate = 15.0; // max torque slew rate (N*m/s)
};

class AntiWindupPID {
public:
    void reset(double init_output = 0.0) {
        integral_ = 0.0;
        d_filt_ = 0.0;
        prev_meas_ = 0.0;
        prev_out_ = init_output;
        initialized_ = false;
    }

    double update(double target_q, double meas_q,
                  double target_dq, double meas_dq,
                  double dt, const PidConfig& cfg) {
        if (dt <= 1e-5 || dt > 0.2) {
            return prev_out_;
        }

        double err = target_q - meas_q;

        // Velocity error (derivative on measurement / velocity feedback avoids setpoint kick)
        double d_err = target_dq - meas_dq;
        if (!initialized_) {
            d_filt_ = d_err;
            prev_meas_ = meas_q;
            initialized_ = true;
        } else {
            double alpha = std::clamp(cfg.d_lpf_alpha, 0.01, 1.0);
            d_filt_ = alpha * d_err + (1.0 - alpha) * d_filt_;
        }
        prev_meas_ = meas_q;

        double p_term = cfg.kp * err;
        double d_term = cfg.kd * d_filt_;

        // Conditional integration (clamping anti-windup)
        double tentative_i = integral_ + cfg.ki * err * dt;
        tentative_i = std::clamp(tentative_i, -cfg.i_limit, cfg.i_limit);

        double raw_out = p_term + tentative_i + d_term;
        double clamped_out = std::clamp(raw_out, cfg.out_min, cfg.out_max);

        // Only accept integration if not pushing further into saturation
        bool pushing_high = (raw_out > cfg.out_max && err > 0.0);
        bool pushing_low  = (raw_out < cfg.out_min && err < 0.0);
        if (!pushing_high && !pushing_low) {
            integral_ = tentative_i;
        }

        // Slew-rate limit to eliminate torque chatter
        if (cfg.max_slew_rate > 0.0) {
            double max_delta = cfg.max_slew_rate * dt;
            clamped_out = std::clamp(clamped_out, prev_out_ - max_delta, prev_out_ + max_delta);
        }

        prev_out_ = clamped_out;
        return clamped_out;
    }

    double integral() const { return integral_; }
    double last_output() const { return prev_out_; }

private:
    double integral_ = 0.0;
    double d_filt_ = 0.0;
    double prev_meas_ = 0.0;
    double prev_out_ = 0.0;
    bool initialized_ = false;
};

} // namespace exo
