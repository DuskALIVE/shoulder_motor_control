// ============================================================================
// exo_motor_daemon — 200 Hz Real-Time Motor + Anti-Windup PID + Safety Watchdog
//
// Owns /dev/ttyUSB0 (Unitree GO-M8010-6) or simulated 1-DOF motor (--sim).
// Listens on UDP 127.0.0.1:9101 for Python exo_brain commands (20–50 Hz),
// runs 200 Hz inner PID + MIT feedforward loop, and enforces graded safety
// convergence (<= 0.5 s) even if Python crashes or IMU drops out.
// ============================================================================

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "ipc_protocol.hpp"
#include "motor_interface.hpp"
#include "pid_controller.hpp"

using Clock = std::chrono::steady_clock;

static volatile std::sig_atomic_t g_running = 1;
static void handle_sig(int) { g_running = 0; }

static uint64_t now_ms() {
    auto dur = Clock::now().time_since_epoch();
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(dur).count());
}

enum class DaemonFSM {
    IDLE,
    READY,
    ACTIVE,
    FREEWHEEL,
    STOPPING,
    FAULT
};

static const char* fsm_name(DaemonFSM s) {
    switch (s) {
        case DaemonFSM::IDLE:      return "IDLE";
        case DaemonFSM::READY:     return "READY";
        case DaemonFSM::ACTIVE:    return "ACTIVE";
        case DaemonFSM::FREEWHEEL: return "FREEWHEEL";
        case DaemonFSM::STOPPING:  return "STOPPING";
        case DaemonFSM::FAULT:     return "FAULT";
    }
    return "FAULT";
}

struct DaemonOptions {
    bool sim = false;
    std::string port = "/dev/ttyUSB0";
    int motor_id = 0;
    int udp_port = 9101;
    double loop_hz = 200.0;
    double q_sign = 1.0;
    double tau_sign = 1.0;
    double tau_scale = 1.0;
    int temp_fault_c = 65;
    uint64_t heartbeat_timeout_ms = 250;
    uint64_t imu_timeout_ms = 350;
    double soft_stop_ramp_s = 0.30;
    double soft_stop_hold_s = 0.45;
};

static DaemonOptions parse_args(int argc, char** argv) {
    DaemonOptions opt;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next_val = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << flag << "\n";
                std::exit(1);
            }
            return argv[++i];
        };
        if (a == "--sim") opt.sim = true;
        else if (a == "--port") opt.port = next_val("--port");
        else if (a == "--id") opt.motor_id = std::stoi(next_val("--id"));
        else if (a == "--udp-port") opt.udp_port = std::stoi(next_val("--udp-port"));
        else if (a == "--hz") opt.loop_hz = std::stod(next_val("--hz"));
        else if (a == "--q-sign") opt.q_sign = std::stod(next_val("--q-sign"));
        else if (a == "--tau-sign") opt.tau_sign = std::stod(next_val("--tau-sign"));
        else if (a == "--tau-scale") opt.tau_scale = std::stod(next_val("--tau-scale"));
        else if (a == "--temp-fault") opt.temp_fault_c = std::stoi(next_val("--temp-fault"));
        else if (a == "--help" || a == "-h") {
            std::cout << "Usage: exo_motor_daemon [--sim] [--port /dev/ttyUSB0] [--id 0] "
                         "[--udp-port 9101] [--hz 200] [--q-sign 1] [--tau-sign 1]\n";
            std::exit(0);
        }
    }
    return opt;
}

static int create_udp_socket(int port) {
    int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    int yes = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(fd);
        return -1;
    }

    int flags = ::fcntl(fd, F_GETFL, 0);
    ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    return fd;
}

static bool capture_safe_zero(exo::MotorBackend& motor, double& q_zero_rotor,
                              std::string& err_reason) {
    // Hold BRAKE for 0.35s, then read 10 samples and check stillness + no merror
    std::vector<double> samples;
    exo::RotorCommand bcmd;
    bcmd.brake_mode = true;
    exo::RotorFeedback fb;

    for (int i = 0; i < 70; ++i) {
        motor.send_recv(bcmd, fb, 0.005);
        ::usleep(5000);
    }
    int ok_cnt = 0;
    for (int i = 0; i < 12; ++i) {
        if (motor.send_recv(bcmd, fb, 0.005) && fb.comm_ok) {
            if (fb.merror != 0) {
                err_reason = "MOTOR_MERROR";
                return false;
            }
            if (std::fabs(fb.dq) > 1.5) {
                err_reason = "ZERO_UNSTABLE";
                return false;
            }
            samples.push_back(fb.q);
            ++ok_cnt;
        }
        ::usleep(5000);
    }
    if (ok_cnt < 5) {
        err_reason = "MOTOR_COMM_ERR";
        return false;
    }
    std::sort(samples.begin(), samples.end());
    q_zero_rotor = samples[samples.size() / 2];
    return true;
}

int main(int argc, char** argv) {
    std::signal(SIGINT, handle_sig);
    std::signal(SIGTERM, handle_sig);

    DaemonOptions opt = parse_args(argc, argv);

    std::unique_ptr<exo::MotorBackend> motor;
    if (opt.sim) {
        motor = std::make_unique<exo::SimMotorBackend>();
        std::cout << "[daemon] Starting in SIM mode (1-DOF virtual GO-M8010-6)\n";
    } else {
#if defined(EXO_HAS_UNITREE_SDK) && EXO_HAS_UNITREE_SDK
        try {
            motor = std::make_unique<exo::UnitreeGoM8010Backend>(opt.port, static_cast<unsigned short>(opt.motor_id));
            std::cout << "[daemon] Connected to Unitree GO-M8010-6 on " << opt.port
                      << " (id=" << opt.motor_id << ", r=" << motor->gear_ratio() << ")\n";
        } catch (const std::exception& e) {
            std::cerr << "[daemon] Failed to open motor serial port " << opt.port << ": " << e.what() << "\n";
            return 1;
        }
#else
        std::cerr << "[daemon] Built without Unitree SDK! Pass --sim or compile on Raspberry Pi with SDK.\n";
        return 1;
#endif
    }

    int sock = create_udp_socket(opt.udp_port);
    if (sock < 0) {
        std::cerr << "[daemon] Failed to bind UDP 127.0.0.1:" << opt.udp_port << "\n";
        return 1;
    }
    std::cout << "[daemon] Listening UDP 127.0.0.1:" << opt.udp_port
              << " @ " << opt.loop_hz << " Hz\n";

    const double gear_r = motor->gear_ratio();
    double q_zero_rotor = 0.0;
    DaemonFSM fsm = DaemonFSM::IDLE;
    std::string fault_code = "NONE";

    std::string zero_err;
    if (capture_safe_zero(*motor, q_zero_rotor, zero_err)) {
        fsm = DaemonFSM::READY;
        std::cout << "[daemon] Safe zero captured: q_zero_rotor=" << q_zero_rotor
                  << " rad -> state=READY\n";
    } else {
        fsm = DaemonFSM::FAULT;
        fault_code = zero_err;
        std::cerr << "[daemon] Startup zero failed (" << fault_code << ") -> state=FAULT\n";
    }

    exo::AntiWindupPID pid;
    exo::BrainCommand last_cmd;
    exo::DaemonState dstate;
    dstate.sim_mode = motor->is_sim() ? 1 : 0;
    dstate.gear_ratio = gear_r;
    dstate.q_zero_rotor = q_zero_rotor;

    uint64_t last_rx_ms = 0;
    uint64_t last_imu_ok_ms = now_ms();
    uint64_t stopping_start_ms = 0;
    double stopping_init_tau = 0.0;
    double last_tau_out_cmd = 0.0;
    int comm_fail_streak = 0;
    uint32_t tx_seq = 0;

    auto trigger_hard_fault = [&](const std::string& code) {
        if (fsm != DaemonFSM::FAULT) {
            std::cerr << "[daemon] HARD FAULT: " << code << " -> immediate zero-torque lock\n";
        }
        fsm = DaemonFSM::FAULT;
        fault_code = code;
        last_tau_out_cmd = 0.0;
        pid.reset(0.0);
    };

    auto trigger_soft_stop = [&](const std::string& code) {
        if (fsm == DaemonFSM::FAULT || fsm == DaemonFSM::STOPPING) return;
        std::cerr << "[daemon] SOFT STOP (" << code << ") -> graded ramp <= "
                  << opt.soft_stop_hold_s << " s\n";
        fsm = DaemonFSM::STOPPING;
        fault_code = code;
        stopping_start_ms = now_ms();
        stopping_init_tau = last_tau_out_cmd;
        pid.reset(0.0);
    };

    const auto period = std::chrono::microseconds(static_cast<int64_t>(1e6 / opt.loop_hz));
    auto next_tick = Clock::now();
    auto prev_tick = next_tick;
    double actual_hz = opt.loop_hz;

    while (g_running) {
        next_tick += period;
        auto t_now = Clock::now();
        double dt = std::chrono::duration<double>(t_now - prev_tick).count();
        prev_tick = t_now;
        if (dt > 1e-4 && dt < 0.5) {
            actual_hz = 0.9 * actual_hz + 0.1 * (1.0 / dt);
        }
        uint64_t ms_now = now_ms();

        // 1. Drain UDP packets and reply immediately with latest DaemonState
        char rx_buf[1536];
        sockaddr_in peer{};
        socklen_t peer_len = sizeof(peer);
        while (true) {
            ssize_t n = ::recvfrom(sock, rx_buf, sizeof(rx_buf) - 1, 0,
                                   reinterpret_cast<sockaddr*>(&peer), &peer_len);
            if (n <= 0) break;
            rx_buf[n] = '\0';
            exo::BrainCommand incoming;
            if (exo::parse_brain_command(std::string(rx_buf, static_cast<size_t>(n)), incoming)) {
                last_rx_ms = ms_now;
                if (incoming.imu_ok) last_imu_ok_ms = ms_now;

                if (incoming.cmd == "ESTOP") {
                    trigger_soft_stop("ESTOP");
                } else if (incoming.cmd == "RESET_FAULT") {
                    if (fsm == DaemonFSM::FAULT || fsm == DaemonFSM::STOPPING) {
                        std::string zerr;
                        if (capture_safe_zero(*motor, q_zero_rotor, zerr)) {
                            fsm = DaemonFSM::READY;
                            fault_code = "NONE";
                            comm_fail_streak = 0;
                            last_imu_ok_ms = ms_now;
                            pid.reset(0.0);
                            std::cout << "[daemon] Fault reset OK -> READY (q_zero=" << q_zero_rotor << ")\n";
                        } else {
                            trigger_hard_fault(zerr);
                        }
                    }
                } else if (incoming.cmd == "ZERO_MOTOR") {
                    if (fsm == DaemonFSM::READY || fsm == DaemonFSM::FREEWHEEL || fsm == DaemonFSM::IDLE) {
                        std::string zerr;
                        if (capture_safe_zero(*motor, q_zero_rotor, zerr)) {
                            fsm = DaemonFSM::READY;
                            fault_code = "NONE";
                            pid.reset(0.0);
                            std::cout << "[daemon] Motor re-zeroed: q_zero_rotor=" << q_zero_rotor << "\n";
                        } else {
                            trigger_hard_fault(zerr);
                        }
                    }
                } else if (incoming.cmd == "DISABLE") {
                    if (fsm == DaemonFSM::ACTIVE || fsm == DaemonFSM::FREEWHEEL) {
                        fsm = DaemonFSM::READY;
                        last_tau_out_cmd = 0.0;
                        pid.reset(0.0);
                    }
                } else if (incoming.cmd == "FREEWHEEL_CAL") {
                    if (fsm == DaemonFSM::READY || fsm == DaemonFSM::ACTIVE) {
                        fsm = DaemonFSM::FREEWHEEL;
                        last_tau_out_cmd = 0.0;
                        pid.reset(0.0);
                    }
                } else if (incoming.cmd == "ENABLE") {
                    if (fsm == DaemonFSM::READY || fsm == DaemonFSM::FREEWHEEL) {
                        fsm = DaemonFSM::ACTIVE;
                        last_imu_ok_ms = ms_now;
                        pid.reset(0.0);
                        std::cout << "[daemon] Enabled ACTIVE mode (" << incoming.op_mode << ")\n";
                    }
                } else if (incoming.cmd == "CONTROL") {
                    last_cmd = incoming;
                }

                // Reply immediately with fresh telemetry snapshot
                dstate.seq = ++tx_seq;
                dstate.daemon_ms = ms_now;
                dstate.loop_hz = actual_hz;
                dstate.state = fsm_name(fsm);
                dstate.fault_code = fault_code;
                dstate.op_mode = last_cmd.op_mode;
                dstate.q_zero_rotor = q_zero_rotor;
                std::string reply = exo::serialize_daemon_state(dstate);
                ::sendto(sock, reply.data(), reply.size(), 0,
                         reinterpret_cast<const sockaddr*>(&peer), peer_len);
            }
        }

        // 2. Watchdog checks when ACTIVE
        if (fsm == DaemonFSM::ACTIVE) {
            if (last_rx_ms == 0 || (ms_now - last_rx_ms) > opt.heartbeat_timeout_ms) {
                trigger_soft_stop("HEARTBEAT_TIMEOUT");
            } else if ((ms_now - last_imu_ok_ms) > opt.imu_timeout_ms) {
                trigger_soft_stop("IMU_TIMEOUT");
            }
        }

        // 3. Compute safe rotor command according to FSM
        exo::RotorCommand rcmd{};
        double tau_out_cmd = 0.0;

        if (fsm == DaemonFSM::ACTIVE) {
            double q_out = dstate.q_out;
            double dq_out = dstate.dq_out;

            // Overspeed / soft travel hard guard
            if (std::fabs(dq_out) > last_cmd.dq_out_max * 1.6 + 1.0) {
                trigger_soft_stop("OVERSPEED");
            } else if (q_out < last_cmd.q_out_min - 0.35 || q_out > last_cmd.q_out_max + 0.35) {
                trigger_soft_stop("SOFT_LIMIT");
            }

            if (fsm == DaemonFSM::ACTIVE) {
                exo::PidConfig pcfg;
                pcfg.kp = std::max(0.0, last_cmd.kp_pid);
                pcfg.ki = std::max(0.0, last_cmd.ki_pid);
                pcfg.kd = std::max(0.0, last_cmd.kd_pid);
                double tmax = std::clamp(last_cmd.tau_out_max, 0.0, 3.0);
                pcfg.out_min = -tmax;
                pcfg.out_max = tmax;
                pcfg.i_limit = 0.5 * tmax;
                pcfg.max_slew_rate = 18.0;

                double q_ref_clamped = std::clamp(last_cmd.q_out_ref, last_cmd.q_out_min, last_cmd.q_out_max);
                double dq_ref_clamped = std::clamp(last_cmd.dq_out_ref, -last_cmd.dq_out_max, last_cmd.dq_out_max);

                if (last_cmd.intent_state == "FREE") {
                    // Zero-torque free region (<45 deg)
                    pid.reset(0.0);
                    tau_out_cmd = 0.0;
                    rcmd.kp = 0.0;
                    rcmd.kd = (last_cmd.op_mode == "bench_track") ? 0.03 : 0.02;
                    rcmd.dq = 0.0;
                    rcmd.tau = 0.0;
                } else if (last_cmd.op_mode == "bench_torque_feel") {
                    // Scaled assist torque + virtual end-stop barrier + viscous damping (safe by hand)
                    double barrier_tau = 0.0;
                    if (q_out < last_cmd.q_out_min) {
                        barrier_tau = 3.0 * (last_cmd.q_out_min - q_out) - 0.25 * dq_out;
                    } else if (q_out > last_cmd.q_out_max) {
                        barrier_tau = 3.0 * (last_cmd.q_out_max - q_out) - 0.25 * dq_out;
                    }
                    double u_pid = pid.update(q_ref_clamped, q_out, dq_ref_clamped, dq_out, dt, pcfg);
                    tau_out_cmd = std::clamp(last_cmd.ff_gain * last_cmd.tau_out_ff + u_pid + barrier_tau,
                                             -tmax, tmax);
                    rcmd.kp = 0.0;
                    rcmd.kd = std::clamp(last_cmd.mit_kd, 0.05, 0.35);
                    rcmd.dq = dq_ref_clamped * gear_r * opt.q_sign;
                    rcmd.tau = (tau_out_cmd / gear_r) * opt.tau_sign / opt.tau_scale;
                } else {
                    // bench_track or exo_coupled: 200 Hz anti-windup PID + MPC/gravity feedforward + MIT damping
                    double u_pid = pid.update(q_ref_clamped, q_out, dq_ref_clamped, dq_out, dt, pcfg);
                    tau_out_cmd = std::clamp(last_cmd.ff_gain * last_cmd.tau_out_ff + u_pid, -tmax, tmax);
                    rcmd.kp = std::clamp(last_cmd.mit_kp, 0.0, 2.0);
                    rcmd.kd = std::clamp(last_cmd.mit_kd, 0.02, 0.40);
                    rcmd.q  = q_zero_rotor + q_ref_clamped * gear_r * opt.q_sign;
                    rcmd.dq = dq_ref_clamped * gear_r * opt.q_sign;
                    rcmd.tau = (tau_out_cmd / gear_r) * opt.tau_sign / opt.tau_scale;
                }
            }
        }

        if (fsm == DaemonFSM::STOPPING) {
            double elapsed_s = static_cast<double>(ms_now - stopping_start_ms) / 1000.0;
            if (elapsed_s < opt.soft_stop_ramp_s) {
                double ratio = 1.0 - (elapsed_s / opt.soft_stop_ramp_s);
                tau_out_cmd = stopping_init_tau * ratio;
                rcmd.kp = 0.0;
                rcmd.kd = (last_cmd.op_mode == "exo_coupled") ? 0.35 : 0.15;
                rcmd.dq = 0.0;
                rcmd.tau = (tau_out_cmd / gear_r) * opt.tau_sign / opt.tau_scale;
            } else if (elapsed_s < opt.soft_stop_hold_s) {
                // Brief anti-drop viscous damping before full release (< 0.5 s total)
                tau_out_cmd = 0.0;
                rcmd.kp = 0.0;
                rcmd.kd = (last_cmd.op_mode == "exo_coupled") ? 0.30 : 0.10;
                rcmd.dq = 0.0;
                rcmd.tau = 0.0;
            } else {
                tau_out_cmd = 0.0;
                rcmd.kp = 0.0;
                rcmd.kd = 0.0;
                rcmd.dq = 0.0;
                rcmd.tau = 0.0;
                fsm = DaemonFSM::FAULT;
                std::cerr << "[daemon] Graded stop complete -> FAULT (" << fault_code << ")\n";
            }
        } else if (fsm != DaemonFSM::ACTIVE) {
            // IDLE, READY, FREEWHEEL, FAULT -> strictly zero torque & zero gain
            tau_out_cmd = 0.0;
            rcmd.brake_mode = false;
            rcmd.kp = 0.0;
            rcmd.kd = 0.0;
            rcmd.q = 0.0;
            rcmd.dq = 0.0;
            rcmd.tau = 0.0;
        }

        last_tau_out_cmd = tau_out_cmd;

        // 4. Transact with motor at 200 Hz
        exo::RotorFeedback fb{};
        bool ok = motor->send_recv(rcmd, fb, dt);
        if (ok && fb.comm_ok) {
            comm_fail_streak = 0;
            dstate.comm_ok = 1;
            dstate.q_out = ((fb.q - q_zero_rotor) / gear_r) * opt.q_sign;
            dstate.dq_out = (fb.dq / gear_r) * opt.q_sign;
            dstate.tau_out_meas = fb.tau * gear_r * opt.tau_sign * opt.tau_scale;
            dstate.tau_out_cmd = tau_out_cmd;
            dstate.temp_c = fb.temp_c;
            dstate.merror = fb.merror;

            if (fb.merror != 0) {
                trigger_hard_fault("MOTOR_MERROR");
            } else if (fb.temp_c >= opt.temp_fault_c) {
                trigger_hard_fault("OVERTEMP");
            }
        } else {
            ++comm_fail_streak;
            dstate.comm_ok = 0;
            if (comm_fail_streak >= 10) {
                trigger_hard_fault("MOTOR_COMM_ERR");
            }
        }

        // Sleep until next 200 Hz tick
        auto sleep_until = next_tick;
        if (sleep_until > Clock::now()) {
            std::this_thread::sleep_until(sleep_until);
        } else {
            next_tick = Clock::now();
        }
    }

    // Explicit safe shutdown frame (zero gain + zero torque)
    std::cout << "\n[daemon] Shutting down safely (sending zero-torque frames)...\n";
    exo::RotorCommand zcmd{};
    exo::RotorFeedback zfb{};
    for (int i = 0; i < 10; ++i) {
        motor->send_recv(zcmd, zfb, 0.005);
        ::usleep(5000);
    }
    ::close(sock);
    return 0;
}
