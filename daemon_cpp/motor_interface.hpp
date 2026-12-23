#pragma once

#include <cmath>
#include <memory>
#include <string>
#include <algorithm>
#include <iostream>

#if defined(EXO_HAS_UNITREE_SDK) && EXO_HAS_UNITREE_SDK
#include "serialPort/SerialPort.h"
#include "unitreeMotor/unitreeMotor.h"
#endif

namespace exo {

struct RotorCommand {
    bool brake_mode = false;
    double q = 0.0;
    double dq = 0.0;
    double tau = 0.0;
    double kp = 0.0;
    double kd = 0.0;
};

struct RotorFeedback {
    bool comm_ok = false;
    double q = 0.0;
    double dq = 0.0;
    double tau = 0.0;
    int temp_c = 25;
    int merror = 0;
};

class MotorBackend {
public:
    virtual ~MotorBackend() = default;
    virtual double gear_ratio() const = 0;
    virtual bool is_sim() const = 0;
    virtual bool send_recv(const RotorCommand& cmd, RotorFeedback& fb, double dt) = 0;
};

// Realistic 1-DOF simulated GO-M8010-6 motor (starts at non-zero absolute multi-turn angle)
class SimMotorBackend : public MotorBackend {
public:
    explicit SimMotorBackend(double start_rotor_q = 665.42)
        : q_(start_rotor_q), dq_(0.0), tau_meas_(0.0) {}

    double gear_ratio() const override { return 6.33; }
    bool is_sim() const override { return true; }

    bool send_recv(const RotorCommand& cmd, RotorFeedback& fb, double dt) override {
        double safe_dt = std::clamp(dt, 0.0005, 0.05);
        double tau_rotor = 0.0;
        if (cmd.brake_mode) {
            tau_rotor = -0.35 * dq_;
        } else {
            tau_rotor = cmd.tau + cmd.kp * (cmd.q - q_) + cmd.kd * (cmd.dq - dq_);
        }
        // Physical GO-M8010-6 rotor torque saturation (~3.7 N*m rotor => ~23.7 N*m output)
        tau_rotor = std::clamp(tau_rotor, -3.5, 3.5);

        // Equivalent rotor inertia + viscous friction
        constexpr double J_rotor = 0.0025;
        constexpr double B_rotor = 0.004;
        double ddq = (tau_rotor - B_rotor * dq_) / J_rotor;
        dq_ += ddq * safe_dt;
        dq_ = std::clamp(dq_, -60.0, 60.0);
        q_ += dq_ * safe_dt;
        tau_meas_ = tau_rotor;

        fb.comm_ok = true;
        fb.q = q_;
        fb.dq = dq_;
        fb.tau = tau_meas_;
        fb.temp_c = 27;
        fb.merror = 0;
        return true;
    }

private:
    double q_;
    double dq_;
    double tau_meas_;
};

#if defined(EXO_HAS_UNITREE_SDK) && EXO_HAS_UNITREE_SDK
class UnitreeGoM8010Backend : public MotorBackend {
public:
    UnitreeGoM8010Backend(const std::string& port, unsigned short motor_id)
        : serial_(port), motor_id_(motor_id) {
        gear_ratio_ = static_cast<double>(queryGearRatio(MotorType::GO_M8010_6));
        if (gear_ratio_ < 1.0) gear_ratio_ = 6.33;
    }

    double gear_ratio() const override { return gear_ratio_; }
    bool is_sim() const override { return false; }

    bool send_recv(const RotorCommand& cmd, RotorFeedback& fb, double /*dt*/) override {
        MotorCmd mcmd;
        MotorData mdata;
        mcmd.motorType = MotorType::GO_M8010_6;
        mdata.motorType = MotorType::GO_M8010_6;
        mcmd.id = motor_id_;
        mcmd.mode = static_cast<unsigned short>(
            queryMotorMode(MotorType::GO_M8010_6,
                           cmd.brake_mode ? MotorMode::BRAKE : MotorMode::FOC));
        mcmd.q = static_cast<float>(cmd.q);
        mcmd.dq = static_cast<float>(cmd.dq);
        mcmd.tau = static_cast<float>(cmd.tau);
        mcmd.kp = static_cast<float>(cmd.kp);
        mcmd.kd = static_cast<float>(cmd.kd);
        mdata.correct = false;

        serial_.sendRecv(&mcmd, &mdata);
        fb.comm_ok = mdata.correct;
        if (mdata.correct) {
            fb.q = static_cast<double>(mdata.q);
            fb.dq = static_cast<double>(mdata.dq);
            fb.tau = static_cast<double>(mdata.tau);
            fb.temp_c = mdata.temp;
            fb.merror = mdata.merror;
        }
        return mdata.correct;
    }

private:
    SerialPort serial_;
    unsigned short motor_id_;
    double gear_ratio_ = 6.33;
};
#endif

} // namespace exo
