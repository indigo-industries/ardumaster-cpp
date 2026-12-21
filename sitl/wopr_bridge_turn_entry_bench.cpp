// Turn-entry coordination bench (WOPR ticket 63d0201c).
//
// Flies the real bridge + plant (no UDP, no editor) for a list of
// kff_rudder_mix values and prints one row per case: how far the nose yaws
// ahead of (or behind) the turn the bank is actually producing. A coordinated
// entry has near-zero sideslip change and a body yaw rate that follows
// g*sin(bank)/V (the body-axis share of the turn rate g*tan(bank)/V).
//
//   wopr_bridge_turn_entry_bench <model.json> step [bankDeg=25] [speedMps=cruise] [csvDir]
//       120 s FBWB trim, then a bank step from the roll stick, both directions.
//   wopr_bridge_turn_entry_bench <model.json> auto [speedMps=cruise] [csvDir]
//       AUTO mission with two 90 degree corners (L1 commands the bank).
//   BENCH_MODEL_ONLY=1 in the environment flies the model file as written
//   (one case, mix column -1) instead of sweeping the rudder mix.
//
// Columns are signed so "+" / "lead" = toward the inside of the turn.
// Limits: the nose-vs-track columns include an angle-of-attack * sin(bank) term,
// so compare them between mix values at ONE speed only; auto scores entry and
// exit of a corner together, and its 9 km legs only complete a corner up to
// about 95 m/s. FBWB caps the bank at 25 degrees for the C-130 models.
// This is a measurement tool, not a pass/fail test.
#define main wopr_bridge_server_main
#include "wopr_bridge.cpp"
#undef main

namespace {
constexpr float kRad2Deg = 57.29577951f;
constexpr float kG = 9.80665f;

struct ModelLoaderTestAccess {
    static void set_mix(Bridge& b, float mix) { b.plane_.aparm.kff_rudder_mix = mix; }
    static void set_cruise(Bridge& b, float mps) { b.plane_.aparm.airspeed_cruise = mps; }
    static void set_slip(Bridge& b, float k_a, float k_i) {
        b.plane_.yaw_controller.mutable_gains().k_a = k_a;
        b.plane_.yaw_controller.mutable_gains().k_i = k_i;
    }
};

float wrap180(float d) {
    while (d > 180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}

struct Sample {
    float t, bank, roll_rate, yaw_rate, heading, track, beta, coord_rate, speed, alt, ail, rud, north, east, ball;
};

Sample sample(const Bridge& b, float t) {
    const auto& s = b.sim();
    float roll, pitch, yaw;
    s.dcm.to_euler(&roll, &pitch, &yaw);
    Sample o{};
    o.t = t;
    o.bank = roll * kRad2Deg;
    o.roll_rate = s.gyro.x * kRad2Deg;
    o.yaw_rate = s.gyro.z * kRad2Deg;
    o.heading = yaw * kRad2Deg;
    o.track = std::atan2(s.velocity_ef.y, s.velocity_ef.x) * kRad2Deg;
    o.beta = std::atan2(s.velocity_air_bf.y, s.velocity_air_bf.x) * kRad2Deg;
    o.speed = std::sqrt(s.velocity_ef.x * s.velocity_ef.x + s.velocity_ef.y * s.velocity_ef.y);
    // Body-axis yaw rate of a level coordinated turn at this bank and speed.
    o.coord_rate = kG * std::sin(roll) / std::fmax(o.speed, 1.0f) * kRad2Deg;
    // Slip-ball angle from the lateral specific force the cockpit would feel.
    o.ball = std::atan2(s.accel_body.y, -s.accel_body.z) * kRad2Deg;
    o.alt = -s.position.z;
    o.north = s.position.x;
    o.east = s.position.y;
    StateReply r{};
    b.fill_state(r);
    o.ail = r.servo_norm[0];
    o.rud = r.servo_norm[2];
    return o;
}

// Running turn-entry statistics. dir = +1 right turn, -1 left.
struct Stats {
    float pk_roll = 0, pk_yaw = 0, pk_yaw_t = 0, coord_at_pk = 0, pk_excess = 0, pk_bank_seen = 0;
    float beta_lead = 0, beta_lag = 0, sep_lead = 0, sep_lag = 0, ball_pk = 0, pk_under = 0;
    void add(const Sample& s, const Sample& ref, int dir, float t_rel) {
        const float yaw_t = s.yaw_rate * dir;
        const float excess = yaw_t - s.coord_rate * dir;
        // v_air_bf.y > 0 = air from the right = nose left of the airflow, so a
        // nose that is inside a right turn has beta < 0.
        const float lead_beta = -(s.beta - ref.beta) * dir;
        const float sep = (wrap180(s.heading - s.track) - wrap180(ref.heading - ref.track)) * dir;
        if (std::fabs(s.roll_rate) > pk_roll) pk_roll = std::fabs(s.roll_rate);
        pk_bank_seen = std::fmax(pk_bank_seen, std::fabs(s.bank));
        if (yaw_t > pk_yaw) {
            pk_yaw = yaw_t;
            pk_yaw_t = t_rel;
            coord_at_pk = s.coord_rate * dir;
        }
        pk_excess = std::fmax(pk_excess, excess);
        pk_under = std::fmin(pk_under, excess);  // most negative: yaw rate BELOW the coordinated rate
        beta_lead = std::fmax(beta_lead, lead_beta);
        beta_lag = std::fmax(beta_lag, -lead_beta);
        sep_lead = std::fmax(sep_lead, sep);
        sep_lag = std::fmax(sep_lag, -sep);
        ball_pk = std::fmax(ball_pk, std::fabs(s.ball - ref.ball));
    }
};

void csv_row(std::FILE* f, const Sample& s) {
    if (!f) return;
    std::fprintf(f, "%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.2f,%.4f,%.4f,%.1f,%.1f,%.4f\n", s.t, s.bank, s.roll_rate,
                 s.yaw_rate, s.coord_rate, s.heading, s.track, s.beta, s.speed, s.alt, s.ail, s.rud, s.north, s.east, s.ball);
}

std::FILE* csv_open(const char* dir, const char* tag, float mix, const char* suffix) {
    if (!dir) return nullptr;
    char path[512];
    std::snprintf(path, sizeof(path), "%s/%s_mix%03d_%s.csv", dir, tag, static_cast<int>(std::lround(mix * 100)), suffix);
    std::FILE* f = std::fopen(path, "w");
    if (f) std::fprintf(f, "t,bank,rollRate,yawRate,coordRate,heading,track,beta,speed,alt,ail,rud,north,east,ball\n");
    return f;
}

bool start(Bridge& b, const char* model, float mix, float speed) {
    InitPayload init{};
    init.in_air = 1;
    init.pos_ned_m[2] = -1500.0f;
    init.vel_ned_mps[0] = speed > 0 ? speed : 125.0f;
    init.rpy_rad[1] = 0.03f;
    std::strcpy(init.model_json, model);
    if (b.init(init) != Status::kOk) return false;
    if (mix >= 0.0f) ModelLoaderTestAccess::set_mix(b, mix);  // < 0 = keep the model file's own value
    if (speed > 0) ModelLoaderTestAccess::set_cruise(b, speed);
    // Optional what-if: YAW2SRV_SLIP / YAW2SRV_INT from the environment.
    const char* ka = std::getenv("BENCH_YAW2SRV_SLIP");
    const char* ki = std::getenv("BENCH_YAW2SRV_INT");
    if (ka && ki) ModelLoaderTestAccess::set_slip(b, static_cast<float>(std::atof(ka)), static_cast<float>(std::atof(ki)));
    b.gcs_arm(true);
    return true;
}

int run_step(const char* model, float bank_cmd, float speed, const char* csv_dir, const float* mixes, int n_mix) {
    std::printf("mix dir speed pkRoll pkYaw atSec coordThen pkYawExcess betaLead betaLag noseLead noseLag "
                "steadyBank steadyYaw steadyCoord steadyBeta altDrift ballPk steadyBall pkYawBelow t90 pkBank\n");
    for (int k = 0; k < n_mix; ++k) {
        const float mix = mixes[k];
        for (int dir : {-1, 1}) {
            Bridge b;
            if (!start(b, model, mix, speed)) return 1;
            ModePayload m{};
            m.mode = static_cast<std::uint8_t>(BridgeMode::kFbwb);
            if (b.set_mode(m) != Status::kOk) return 1;
            StepPayload rc{};
            rc.n_steps = 1;
            for (int i = 0; i < 6000; ++i) {
                if (b.step(rc) != Status::kOk) return 1;
            }
            const Sample trim = sample(b, 0.0f);
            const float limit = b.plane().aparm.roll_limit_deg;
            rc.rc_pwm[0] = static_cast<std::uint16_t>(std::lround(1500.0f + dir * 400.0f * bank_cmd / limit));
            std::FILE* csv = csv_open(csv_dir, "step", mix, dir < 0 ? "L" : "R");
            Stats st;
            double sb = 0, sy = 0, sc = 0, sbeta = 0, sball = 0;
            int sn = 0;
            Sample last{};
            float t90 = -1.0f;  // seconds to 90 % of the commanded bank
            for (int i = 1; i <= 1500; ++i) {
                if (b.step(rc) != Status::kOk) return 1;
                const Sample s = sample(b, i * 0.02f);
                csv_row(csv, s);
                if (s.t <= 10.0f) st.add(s, trim, dir, s.t);
                if (t90 < 0.0f && std::fabs(s.bank) >= 0.9f * std::fabs(bank_cmd)) t90 = s.t;
                st.pk_bank_seen = std::fmax(st.pk_bank_seen, std::fabs(s.bank));
                if (s.t > 25.0f) {
                    sb += s.bank;
                    sy += s.yaw_rate;
                    sc += s.coord_rate;
                    sbeta += s.beta - trim.beta;
                    sball += s.ball - trim.ball;
                    ++sn;
                }
                last = s;
            }
            if (csv) std::fclose(csv);
            std::printf("%.2f %s %.1f %.2f %.3f %.2f %.3f %.3f %.3f %.3f %.3f %.3f %.2f %.3f %.3f %.3f %.1f %.3f %.3f %.3f %.2f %.2f\n", mix,
                        dir < 0 ? "L" : "R", trim.speed, st.pk_roll, st.pk_yaw, st.pk_yaw_t, st.coord_at_pk,
                        st.pk_excess, st.beta_lead, st.beta_lag, st.sep_lead, st.sep_lag, sb / sn, sy / sn, sc / sn,
                        sbeta / sn, last.alt - trim.alt, st.ball_pk, sball / sn, st.pk_under, t90, st.pk_bank_seen);
            std::fflush(stdout);
        }
    }
    return 0;
}

// North 9 km, right 90, east 9 km, left 90, north 9 km. Each corner is scored
// from the tick the mission index advances until the bank returns below 3 deg.
int run_auto(const char* model, float speed, const char* csv_dir, const float* mixes, int n_mix) {
    std::printf("mix corner speed pkBank pkRoll pkYaw coordThen pkYawExcess betaLead betaLag noseLead noseLag "
                "turnSec maxCrossAfterM endCrossM ballPk pkYawBelow\n");
    for (int k = 0; k < n_mix; ++k) {
        const float mix = mixes[k];
        Bridge b;
        if (!start(b, model, mix, speed)) return 1;
        MissionItemWire items[4]{};
        const float n[4] = {4000, 13000, 13000, 22000};
        const float e[4] = {0, 0, 9000, 9000};
        for (int i = 0; i < 4; ++i) {
            items[i].cmd = 0;
            items[i].north_m = n[i];
            items[i].east_m = e[i];
            items[i].up_m = 1500.0f;
            items[i].acceptance_radius_m = 0.0f;
        }
        if (b.set_mission(items, 4) != Status::kOk) return 1;
        ModePayload m{};
        m.mode = static_cast<std::uint8_t>(BridgeMode::kAuto);
        if (b.set_mode(m) != Status::kOk) return 1;
        std::FILE* csv = csv_open(csv_dir, "auto", mix, "circuit");
        StepPayload rc{};
        rc.n_steps = 1;
        StateReply r{};
        b.fill_state(r);
        std::uint16_t idx = r.mission_index;
        int corner = 0;        // 1 = right turn onto east leg, 2 = left turn onto north leg
        bool scoring = false;
        Stats st;
        Sample ref{};
        float t_begin = 0, max_cross = 0;
        Sample prev = sample(b, 0.0f);
        Sample straight = prev;  // last wings-level sample: the sideslip / nose-vs-track reference
        for (int i = 1; i <= 20000; ++i) {
            if (b.step(rc) != Status::kOk) return 1;
            const Sample s = sample(b, i * 0.02f);
            csv_row(csv, s);
            (void)idx;
            // A corner starts when the bank first leaves wings-level in the
            // corner's own direction, inside that corner's region.
            const bool region = corner == 0 ? s.north > 8000.0f : (corner == 1 && s.east > 4500.0f);
            const float want = corner == 0 ? 1.0f : -1.0f;
            if (!scoring && corner < 2 && region && s.bank * want > 1.0f && prev.bank * want <= 1.0f) {
                ++corner;
                scoring = true;
                st = Stats{};
                ref = straight;
                t_begin = s.t;
                max_cross = 0;
            }
            if (!scoring && std::fabs(s.bank) < 0.5f && std::fabs(s.roll_rate) < 0.2f) straight = s;
            if (scoring) {
                const int dir = corner == 1 ? 1 : -1;
                st.add(s, ref, dir, s.t - t_begin);
                // Cross-track from the new leg once the nose is within 20 deg of it.
                const float leg_hdg = corner == 1 ? 90.0f : 0.0f;
                const float cross = corner == 1 ? (s.north - 13000.0f) : (s.east - 9000.0f);
                if (std::fabs(wrap180(s.heading - leg_hdg)) < 20.0f) max_cross = std::fmax(max_cross, std::fabs(cross));
                const bool done = (s.t - t_begin) > 20.0f && std::fabs(s.bank) < 3.0f &&
                                  std::fabs(wrap180(s.heading - leg_hdg)) < 5.0f;
                if (done || (s.t - t_begin) > 150.0f) {
                    std::printf("%.2f %d %.1f %.2f %.2f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.1f %.1f %.1f %.3f %.3f\n", mix, corner,
                                ref.speed, st.pk_bank_seen, st.pk_roll, st.pk_yaw, st.coord_at_pk, st.pk_excess,
                                st.beta_lead, st.beta_lag, st.sep_lead, st.sep_lag, s.t - t_begin, max_cross, cross, st.ball_pk, st.pk_under);
                    std::fflush(stdout);
                    scoring = false;
                    if (corner == 2) break;
                }
            }
            prev = s;
        }
        if (csv) std::fclose(csv);
    }
    return 0;
}
}  // namespace

int main(int argc, char** argv) {
    if (argc < 3 || std::strlen(argv[1]) >= sizeof(InitPayload::model_json)) {
        std::fprintf(stderr, "usage: %s <model.json> step [bankDeg] [speedMps] [csvDir]\n"
                             "       %s <model.json> auto [speedMps] [csvDir]\n", argv[0], argv[0]);
        return 2;
    }
    // BENCH_MODEL_ONLY=1: one case that flies the model file exactly as written
    // (mix column prints -1), for comparing whole model files instead of mix values.
    const bool model_only = std::getenv("BENCH_MODEL_ONLY") != nullptr;
    const float sweep[] = {0.5f, 0.4f, 0.3f, 0.2f, 0.15f, 0.1f, 0.05f, 0.0f};
    const float own[] = {-1.0f};
    const float* mixes = model_only ? own : sweep;
    const int n_mix = model_only ? 1 : static_cast<int>(sizeof(sweep) / sizeof(sweep[0]));
    if (std::strcmp(argv[2], "step") == 0) {
        const float bank = argc > 3 ? static_cast<float>(std::atof(argv[3])) : 25.0f;
        const float speed = argc > 4 ? static_cast<float>(std::atof(argv[4])) : 0.0f;
        return run_step(argv[1], bank, speed, argc > 5 ? argv[5] : nullptr, mixes, n_mix);
    }
    if (std::strcmp(argv[2], "auto") == 0) {
        const float speed = argc > 3 ? static_cast<float>(std::atof(argv[3])) : 0.0f;
        return run_auto(argv[1], speed, argc > 4 ? argv[4] : nullptr, mixes, n_mix);
    }
    return 2;
}
