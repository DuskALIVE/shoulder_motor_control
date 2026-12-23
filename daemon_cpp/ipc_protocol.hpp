#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <cstdlib>

namespace exo {

struct BrainCommand {
    uint32_t seq = 0;
    uint64_t t_ms = 0;
    std::string cmd = "CONTROL";          // CONTROL, ENABLE, DISABLE, ESTOP, RESET_FAULT, ZERO_MOTOR, FREEWHEEL_CAL
    std::string op_mode = "bench_track";  // bench_track, bench_torque_feel, exo_coupled
    std::string intent_state = "FREE";    // FREE, LIFT, HOLD, LOWER
    double q_out_ref = 0.0;               // rad (output shaft relative to zero)
    double dq_out_ref = 0.0;              // rad/s
    double tau_out_ff = 0.0;              // N*m (output shaft feedforward torque)
    double kp_pid = 2.2;
    double ki_pid = 0.35;
    double kd_pid = 0.18;
    double mit_kp = 0.0;                  // rotor-side MIT kp
    double mit_kd = 0.08;                 // rotor-side MIT kd
    double ff_gain = 0.05;
    double tau_out_max = 1.5;             // N*m
    double dq_out_max = 3.0;              // rad/s
    double q_out_min = -0.15;             // rad
    double q_out_max = 2.80;              // rad
    int imu_ok = 1;
};

struct DaemonState {
    uint32_t seq = 0;
    uint64_t daemon_ms = 0;
    double loop_hz = 200.0;
    std::string state = "IDLE";           // IDLE, READY, ACTIVE, FREEWHEEL, STOPPING, FAULT
    std::string fault_code = "NONE";
    std::string op_mode = "bench_track";
    int sim_mode = 1;
    double gear_ratio = 6.33;
    double q_zero_rotor = 0.0;
    double q_out = 0.0;
    double dq_out = 0.0;
    double tau_out_meas = 0.0;
    double tau_out_cmd = 0.0;
    int temp_c = 25;
    int merror = 0;
    int comm_ok = 1;
};

// Minimal zero-dependency JSON field extractors for flat IPC packets
inline bool json_get_string(const std::string& json, const char* key, std::string& out) {
    std::string pat = std::string("\"") + key + "\"";
    size_t pos = json.find(pat);
    if (pos == std::string::npos) return false;
    pos = json.find(':', pos + pat.size());
    if (pos == std::string::npos) return false;
    size_t q1 = json.find('"', pos + 1);
    if (q1 == std::string::npos) return false;
    size_t q2 = json.find('"', q1 + 1);
    if (q2 == std::string::npos) return false;
    out = json.substr(q1 + 1, q2 - q1 - 1);
    return true;
}

inline bool json_get_double(const std::string& json, const char* key, double& out) {
    std::string pat = std::string("\"") + key + "\"";
    size_t pos = json.find(pat);
    if (pos == std::string::npos) return false;
    pos = json.find(':', pos + pat.size());
    if (pos == std::string::npos) return false;
    const char* start = json.c_str() + pos + 1;
    while (*start == ' ' || *start == '\t') ++start;
    char* end = nullptr;
    double val = std::strtod(start, &end);
    if (end == start) return false;
    out = val;
    return true;
}

inline bool parse_brain_command(const std::string& json, BrainCommand& c) {
    double tmp = 0.0;
    if (!json_get_string(json, "cmd", c.cmd)) return false;
    if (json_get_double(json, "seq", tmp)) c.seq = static_cast<uint32_t>(tmp);
    if (json_get_double(json, "t_ms", tmp)) c.t_ms = static_cast<uint64_t>(tmp);
    json_get_string(json, "op_mode", c.op_mode);
    json_get_string(json, "intent_state", c.intent_state);
    json_get_double(json, "q_out_ref", c.q_out_ref);
    json_get_double(json, "dq_out_ref", c.dq_out_ref);
    json_get_double(json, "tau_out_ff", c.tau_out_ff);
    json_get_double(json, "kp_pid", c.kp_pid);
    json_get_double(json, "ki_pid", c.ki_pid);
    json_get_double(json, "kd_pid", c.kd_pid);
    json_get_double(json, "mit_kp", c.mit_kp);
    json_get_double(json, "mit_kd", c.mit_kd);
    json_get_double(json, "ff_gain", c.ff_gain);
    json_get_double(json, "tau_out_max", c.tau_out_max);
    json_get_double(json, "dq_out_max", c.dq_out_max);
    json_get_double(json, "q_out_min", c.q_out_min);
    json_get_double(json, "q_out_max", c.q_out_max);
    if (json_get_double(json, "imu_ok", tmp)) c.imu_ok = (tmp >= 0.5) ? 1 : 0;
    return true;
}

inline std::string serialize_daemon_state(const DaemonState& s) {
    char buf[768];
    std::snprintf(
        buf, sizeof(buf),
        "{\"seq\":%u,\"daemon_ms\":%llu,\"loop_hz\":%.2f,"
        "\"state\":\"%s\",\"fault_code\":\"%s\",\"op_mode\":\"%s\","
        "\"sim_mode\":%d,\"gear_ratio\":%.4f,\"q_zero_rotor\":%.5f,"
        "\"q_out\":%.5f,\"dq_out\":%.5f,\"tau_out_meas\":%.5f,\"tau_out_cmd\":%.5f,"
        "\"temp_c\":%d,\"merror\":%d,\"comm_ok\":%d}",
        s.seq,
        static_cast<unsigned long long>(s.daemon_ms),
        s.loop_hz,
        s.state.c_str(),
        s.fault_code.c_str(),
        s.op_mode.c_str(),
        s.sim_mode,
        s.gear_ratio,
        s.q_zero_rotor,
        s.q_out,
        s.dq_out,
        s.tau_out_meas,
        s.tau_out_cmd,
        s.temp_c,
        s.merror,
        s.comm_ok
    );
    return std::string(buf);
}

} // namespace exo
