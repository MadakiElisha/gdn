// Unit tests for the ROS-free navigation core.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <functional>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <initializer_list>
#include <random>
#include <sstream>
#include <tuple>
#include <vector>
#include "gdn/map_db.hpp"
#include "gdn/eskf.hpp"
#include "gdn/filter_config.hpp"
#include "gdn/nav_core.hpp"
#include "gdn/odom_cross.hpp"
#include "gdn/odom_health.hpp"
#include "gdn/scan_geometry.hpp"
#include "gdn/consistency.hpp"
#include "gdn/ground_monitor.hpp"
#include "gdn/imu_model.hpp"
#include "gdn/paths.hpp"
#include "gdn/sim_sensors.hpp"
#include "gdn/vehicle_profile.hpp"

using namespace gdn;
static int g_fail = 0;
#define CHECK(cond, name) do { \
    if (cond) std::printf("PASS  %s\n", name); \
    else { std::printf("FAIL  %s\n", name); g_fail++; } } while (0)

// R1.10: the filter's tuning lives in config/filter/default.yaml, not in the code. Every
// test starts from that file, as the node and the MC do.
static const FilterConfig& DefaultConfig() {
    static FilterConfig fc;
    static bool loaded = false;
    if (!loaded) {
        std::string err;
        if (!LoadFilterConfig(DataPath(kDefaultFilterConfig), &fc, &err)) {
            std::printf("FAIL  config: %s (every filter test needs it; is GDN_ROOT set?)\n", err.c_str());
            std::exit(1);
        }
        loaded = true;
    }
    return fc;
}
static EskfConfig Cfg() { return DefaultConfig().eskf; }
static GroundConfig GCfg() { return DefaultConfig().ground; }

// Planar test map centred on (lat_c, lon_c): h = base + slope_n*N + slope_e*E.
static void WritePlaneMap(const std::string& path, double slope_n, double base,
                          double slope_e = 0.0, double lat_c = 45.9632,
                          double lon_c = 7.6440) {
    const int nx = 64, ny = 64;
    const double dlat = 0.001, dlon = 0.001;
    const double lat0 = lat_c - 0.032, lon0 = lon_c - 0.032;   // grid centre == (lat_c, lon_c)
    const double m_lon = MapDb::kMPerDegLat * std::cos(lat_c * M_PI / 180.0);
    std::ofstream f(path, std::ios::binary);
    const int32_t a = nx, b = ny;
    f.write(reinterpret_cast<const char*>(&a), 4);
    f.write(reinterpret_cast<const char*>(&b), 4);
    f.write(reinterpret_cast<const char*>(&lat0), 8);
    f.write(reinterpret_cast<const char*>(&lon0), 8);
    f.write(reinterpret_cast<const char*>(&dlat), 8);
    f.write(reinterpret_cast<const char*>(&dlon), 8);
    std::vector<float> alt(static_cast<size_t>(nx) * ny);
    for (int i = 0; i < ny; ++i)
        for (int j = 0; j < nx; ++j) {
            const double n = (lat0 + i * dlat - lat_c) * MapDb::kMPerDegLat;
            const double e = (lon0 + j * dlon - lon_c) * m_lon;
            alt[static_cast<size_t>(i) * nx + j] = static_cast<float>(base + slope_n * n + slope_e * e);
        }
    f.write(reinterpret_cast<const char*>(alt.data()), 4LL * nx * ny);
}

// Map of a terrain defined in geographic coordinates, cut around (lat_c, lon_c), so two
// maps with different centres sample the same ground (R1.3 shared-origin test).
static void WriteGeoMap(const std::string& path, double lat_c, double lon_c) {
    const int nx = 64, ny = 64;
    const double dlat = 0.001, dlon = 0.001;
    const double lat0 = lat_c - 0.032, lon0 = lon_c - 0.032;
    std::ofstream f(path, std::ios::binary);
    const int32_t a = nx, b = ny;
    f.write(reinterpret_cast<const char*>(&a), 4);
    f.write(reinterpret_cast<const char*>(&b), 4);
    f.write(reinterpret_cast<const char*>(&lat0), 8);
    f.write(reinterpret_cast<const char*>(&lon0), 8);
    f.write(reinterpret_cast<const char*>(&dlat), 8);
    f.write(reinterpret_cast<const char*>(&dlon), 8);
    std::vector<float> alt(static_cast<size_t>(nx) * ny);
    for (int i = 0; i < ny; ++i)
        for (int j = 0; j < nx; ++j) {
            const double n = (lat0 + i * dlat - 45.96) * MapDb::kMPerDegLat;
            const double e = (lon0 + j * dlon - 7.64) * MapDb::kMPerDegLat * std::cos(45.96 * M_PI / 180.0);
            alt[static_cast<size_t>(i) * nx + j] =
                static_cast<float>(1000.0 + 0.2 * n + 50.0 * std::sin(n / 300.0) * std::cos(e / 400.0));
        }
    f.write(reinterpret_cast<const char*>(alt.data()), 4LL * nx * ny);
}

// The bit pattern of a double, for "bit for bit" comparisons.
static uint64_t Bits(double x) {
    uint64_t b = 0;
    std::memcpy(&b, &x, sizeof b);
    return b;
}

// TEST-028 (R1.10): the filter configuration file. The tuning lives in
// config/filter/default.yaml only, so the loader must refuse anything that would let a
// value differ silently from the file (a missing key, a typo, a key given twice, a bad
// number), and the fingerprint printed with every result must name the values exactly.
static void TestFilterConfig() {
    const std::string def_path = DataPath(kDefaultFilterConfig);
    FilterConfig d;
    std::string err;
    const bool loaded = LoadFilterConfig(def_path, &d, &err);
    if (!loaded) std::printf("      %s\n", err.c_str());
    CHECK(loaded && d.name == "default" && ValidateFilterConfig(d, &err),
          "config: TEST-028 default.yaml loads, with every setting given");
    const FilterConfig blank;
    CHECK(!ValidateFilterConfig(blank, &err),
          "config: TEST-028 the code holds no tuning (a config not read from a file is refused)");
    std::printf("      %zu settings, fingerprint %s\n", ConfigFields(&d).size(), FilterFingerprint(d).c_str());

    // Broken copies of the default file.
    std::vector<std::string> lines;
    {
        std::ifstream f(def_path);
        for (std::string l; std::getline(f, l);) lines.push_back(l);
    }
    auto edited = [&](const std::string& key, const std::string& repl) {  // repl "" drops the line
        std::vector<std::string> out;
        for (const auto& l : lines)
            if (l.rfind(key + ":", 0) != 0)
                out.push_back(l);
            else if (!repl.empty())
                out.push_back(repl);
        return out;
    };
    const std::string tp = "/tmp/gdn_selftest_filter.yaml";
    auto load_lines = [&](const std::vector<std::string>& ls, FilterConfig* x, std::string* e) {
        {
            std::ofstream f(tp);
            for (const auto& l : ls) f << l << "\n";
        }
        return LoadFilterConfig(tp, x, e);
    };
    auto refused = [&](const std::vector<std::string>& ls, const std::string& expect) {
        FilterConfig x;
        std::string e;
        const bool ok = load_lines(ls, &x, &e);
        const bool good = !ok && e.find(expect) != std::string::npos;
        if (!good)
            std::printf("      expected an error with '%s', got: %s\n", expect.c_str(), ok ? "loaded" : e.c_str());
        return good;
    };
    CHECK(refused(edited("r_agl", ""), "missing r_agl"), "config: TEST-028 a missing key is an error that names it");
    std::vector<std::string> typo = lines, dup = lines;
    typo.emplace_back("r_alg: 50");
    dup.emplace_back("r_agl: 50");
    CHECK(refused(typo, "unknown key 'r_alg'"), "config: TEST-028 a misspelt key is an error, not a silent default");
    CHECK(refused(dup, "given twice"), "config: TEST-028 a key given twice is an error");
    CHECK(refused(edited("r_agl", "r_agl: 1OO"), "bad value for r_agl") &&
              refused(edited("static_n", "static_n: 500.5"), "bad value for static_n"),
          "config: TEST-028 a value that isn't a number (or a whole number) is an error");
    CHECK(refused(edited("r_agl", "r_agl: -100"), "r_agl must be > 0") &&
              refused(edited("mag_fusion", "mag_fusion: magic"), "mag_fusion must be"),
          "config: TEST-028 an out-of-range value is an error");
    CHECK(refused(edited("schema", "schema: " + std::to_string(kFilterConfigSchema + 1)), "schema"),
          "config: TEST-028 a file of another schema version is refused");

    // What the MC writes with --dump-config loads back to the same numbers, bit for bit.
    { std::ofstream(tp) << DumpFilterConfig(d); }
    FilterConfig r;
    bool same = LoadFilterConfig(tp, &r, &err) && !ConfigFields(&d).empty() &&
                FilterFingerprint(r) == FilterFingerprint(d) && FilterOverrides(d, r).empty();
    const auto fd = ConfigFields(&d), fr = ConfigFields(&r);
    for (size_t i = 0; same && i < fd.size() && i < fr.size(); ++i) {
        if (const auto* p = std::get_if<double*>(&fd[i].ptr))
            same = Bits(**p) == Bits(*std::get<double*>(fr[i].ptr));
        else if (const auto* n = std::get_if<int*>(&fd[i].ptr))
            same = **n == *std::get<int*>(fr[i].ptr);
        else
            same = *std::get<std::string*>(fd[i].ptr) == *std::get<std::string*>(fr[i].ptr);
    }
    CHECK(same, "config: TEST-028 a dumped config loads back bit for bit");

    // The fingerprint changes when any one setting moves by the smallest step, and not
    // with comments, key order or the file's name.
    int unchanged = 0;
    for (size_t i = 0; i < fd.size(); ++i) {
        FilterConfig x = d;
        const ConfigField f = ConfigFields(&x)[i];
        if (auto* p = std::get_if<double*>(&f.ptr))
            **p = std::nextafter(**p, 1e300);
        else if (auto* n = std::get_if<int*>(&f.ptr))
            **n += 1;
        else
            *std::get<std::string*>(f.ptr) += "x";
        if (FilterFingerprint(x) == FilterFingerprint(d)) {
            ++unchanged;
            std::printf("      fingerprint ignores %s\n", f.key);
        }
    }
    CHECK(!fd.empty() && unchanged == 0,
          "config: TEST-028 the fingerprint changes when any one setting changes by 1 ulp");
    std::vector<std::string> shuffled;
    for (auto it = lines.rbegin(); it != lines.rend(); ++it)
        shuffled.push_back(it->rfind("name:", 0) == 0 ? "name: renamed  # a different comment" : *it);
    FilterConfig s;
    CHECK(load_lines(shuffled, &s, &err) && s.name == "renamed" && FilterFingerprint(s) == FilterFingerprint(d),
          "config: TEST-028 the fingerprint ignores comments, key order and the name");

    // Overrides, as the MC's --set and the node's parameters apply them.
    FilterConfig o = d;
    const bool set_ok = SetFilterValue(&o, "r_agl", "50", &err) && o.eskf.r_agl == 50.0;
    const bool typo_refused = !SetFilterValue(&o, "r_alg", "50", &err);
    CHECK(set_ok && typo_refused && FilterOverrides(d, o) == "r_agl=50",
          "config: TEST-028 an override changes one setting and is listed; a misspelt one is refused");

    // Every file in config/filter/ loads (other vehicles' files will join the default).
    int nfiles = 0, nbad = 0;
    std::error_code ec;
    for (const auto& ent : std::filesystem::directory_iterator(DataPath("config/filter"), ec)) {
        if (ent.path().extension() != ".yaml") continue;
        ++nfiles;
        FilterConfig x;
        if (!LoadFilterConfig(ent.path().string(), &x, &err)) {
            ++nbad;
            std::printf("      %s\n", err.c_str());
        }
    }
    CHECK(nfiles >= 1 && nbad == 0, "config: TEST-028 every file in config/filter/ loads");
}

// TEST-029 (R1.11): the run log. Every update must say what it did and why, and the
// node's logic (NavCore) must be deterministic, so a logged run can be replayed bit for
// bit, and must report every input, update and start-up step to its log.
struct RecordingSink : NavSink {
    std::vector<StateVec> states;
    std::vector<std::pair<std::uint64_t, Eskf::UpdateInfo>> updates;
    std::vector<std::string> events;
    void State(std::uint64_t, const NavCore& c) override { states.push_back(c.State()); }
    void Update(std::uint64_t seq, double, const Eskf::UpdateInfo& u) override { updates.emplace_back(seq, u); }
    void Event(std::uint64_t, double, EventLevel, const std::string& text, bool) override { events.push_back(text); }
};

// A synthetic run through NavCore: parked, then south at 2 m/s^2 for 5 s and 10 m/s for
// 10 s over a sloping map. IMU 100 Hz; mag, baro and AGL 10 Hz. Includes one IMU hole,
// one repeated timestamp and one wild AGL reading. `nudge` changes one accel sample by
// 1e-6 m/s^2 (a 1-ulp change can vanish in the rounding of the next additions). Returns the number of measurement
// inputs fed.
static int FeedSyntheticRun(NavCore* c, bool nudge) {
    using V3 = Eigen::Vector3d;
    std::mt19937_64 rng(29);
    std::normal_distribution<double> n(0.0, 1.0);
    const FilterConfig& fc = DefaultConfig();
    const V3 m_ref(fc.eskf.mag_ref_north, fc.eskf.mag_ref_east, fc.eskf.mag_ref_down);
    std::uint64_t t_us = 1000000;
    double pn = 0.0, vn = 0.0;
    int meas = 0;
    for (int i = 0; i < 2300; ++i) {
        const double tt = i * 0.01;
        const double acc = (tt >= 8.0 && tt < 13.0) ? -2.0 : 0.0;  // south
        vn += acc * 0.01;
        pn += vn * 0.01;
        V3 a(acc + 0.02 * n(rng), 0.02 * n(rng), -Eskf::kG + 0.02 * n(rng));
        const V3 w(1e-4 * n(rng), 1e-4 * n(rng), 1e-4 * n(rng));
        if (nudge && i == 1500) a.x() += 1e-6;
        std::uint64_t step = 10000;
        std::uint32_t integ = 10000;
        if (i == 1200) step = 60000;  // a 50 ms hole: the message covers 10 ms of 60
        if (i == 1300) step = 0;      // a repeated timestamp: dropped
        t_us += step;
        c->Imu(t_us, a, w, integ);
        if (i % 10 == 5) {
            c->Mag(m_ref + V3(0.5 * n(rng), 0.5 * n(rng), 0.5 * n(rng)));
            ++meas;
        }
        if (i % 10 == 7) {
            c->Baro(3.0 + 0.5 * n(rng));  // z = 0, baro bias 3 m
            ++meas;
        }
        if (i % 10 == 9) {
            // AGL over the plane h = 500 + 0.2 n; the vehicle stays at 502 m AMSL.
            const double agl = 502.0 - (500.0 + 0.2 * pn) + 0.5 * n(rng);
            c->Agl(i == 1909 ? agl + 500.0 : agl);  // one wild reading
            ++meas;
        }
        if (i % 50 == 3) {
            c->Trn(500.0);  // not used in "agl" mode
            ++meas;
        }
    }
    return meas;
}

static void TestRunLog() {
    using V3 = Eigen::Vector3d;
    const FilterConfig& fc = DefaultConfig();
    const std::string mp = "/tmp/gdn_selftest_log_map.bin";
    WritePlaneMap(mp, 0.2, 500.0);
    MapDb map;
    map.Load(mp);
    using R = Eskf::Reason;

    // Each update says why it wasn't applied.
    {
        Eskf e(fc.eskf);
        const MapQuery q = map.Query(0.0, 0.0), off = map.Query(1e6, 0.0);
        e.ApplyAgl(2.0, q);
        const bool r1 = e.last_update().reason == R::kNotAligned && e.last_update().sensor == Eskf::Sensor::kAgl;
        for (int i = 0; i < 700 && !e.aligned(); ++i) e.FeedStatic(V3(0, 0, -Eskf::kG), V3::Zero());
        e.ApplyAgl(2.0, q);
        const bool r2 = e.last_update().reason == R::kNoHeading;
        e.TransferAlignYaw(0.0);
        e.ApplyAgl(2.0, q);
        const bool r3 = e.last_update().reason == R::kNoDatum;
        e.SetAltitudeDatum(502.0, 5.0);
        e.ApplyAgl(2.0, off);
        const bool r4 = e.last_update().reason == R::kOffMap;
        MapDb flat;
        WritePlaneMap("/tmp/gdn_selftest_log_flat.bin", 0.0, 500.0);
        flat.Load("/tmp/gdn_selftest_log_flat.bin");
        e.ApplyTrn(500.0, flat.Query(0.0, 0.0));
        const bool r5 = e.last_update().reason == R::kFlat && e.last_update().sensor == Eskf::Sensor::kTrn;
        e.ApplyMagHeading(V3(0.1, 0.1, 50.0));
        const bool r6 = e.last_update().reason == R::kWeakField;
        CHECK(
            r1 && r2 && r3 && r4 && r5 && r6,
            "eskf: TEST-029 a skipped update says why (not aligned, no heading, no datum, off map, flat, weak field)");

        // Applied and gated updates carry their innovation, its variance and the NIS.
        double innov = 0.0, S = 0.0;
        const auto res = e.ApplyAgl(3.0, q, &innov, &S);
        const Eskf::UpdateInfo& u = e.last_update();
        CHECK(res == Eskf::UpdResult::kApplied && u.reason == R::kApplied && u.dim == 1 && u.y[0] == innov &&
                  u.s[0] == S && std::abs(u.nis - innov * innov / S) < 1e-12,
              "eskf: TEST-029 an applied update logs its innovation, variance and NIS");
        const auto rg = e.ApplyAgl(300.0, q, &innov, &S);
        CHECK(rg == Eskf::UpdResult::kInnovGate && e.last_update().reason == R::kInnovGate &&
                  e.last_update().nis > fc.eskf.gate_agl_sigma * fc.eskf.gate_agl_sigma,
              "eskf: TEST-029 a gated update logs how far outside the gate it was");
        const V3 m_ref(fc.eskf.mag_ref_north, fc.eskf.mag_ref_east, fc.eskf.mag_ref_down);
        e.ApplyMagAuto(m_ref);
        const bool clean3 = e.last_update().sensor == Eskf::Sensor::kMag3 && e.last_update().dim == 3;
        for (int i = 0; i < 40; ++i) e.ApplyMagAuto(m_ref * 1.3);  // field too strong: disturbed
        CHECK(clean3 && e.last_update().sensor == Eskf::Sensor::kMagHeading,
              "eskf: TEST-029 the mag record names the update auto chose (3-axis or heading)");
    }

    // NavCore: the same inputs give the same states, bit for bit; a 1e-6 change on one input shows.
    RecordingSink s1, s2, s3;
    NavCore c1(fc, map, TrnModel::kAgl, &s1), c2(fc, map, TrnModel::kAgl, &s2), c3(fc, map, TrnModel::kAgl, &s3);
    const int meas = FeedSyntheticRun(&c1, false);
    FeedSyntheticRun(&c2, false);
    FeedSyntheticRun(&c3, true);
    bool same = !s1.states.empty() && s1.states.size() == s2.states.size();
    for (size_t i = 0; same && i < s1.states.size(); ++i)
        for (int k = 0; k < kStateSize; ++k) same = same && Bits(s1.states[i][k]) == Bits(s2.states[i][k]);
    bool differs = s3.states.size() == s1.states.size();
    if (differs) {
        differs = false;
        for (size_t i = 0; !differs && i < s1.states.size(); ++i)
            for (int k = 0; k < kStateSize; ++k) differs = differs || Bits(s1.states[i][k]) != Bits(s3.states[i][k]);
    }
    std::printf("      synthetic run: %zu states, %zu update records, %zu events, final pos (%.1f, %.1f) m\n",
                s1.states.size(), s1.updates.size(), s1.events.size(), c1.eskf().pos().x(), c1.eskf().pos().y());
    CHECK(same && differs, "nav: TEST-029 the same inputs give the same states bit for bit; 1e-6 on one input shows");

    // Every input leaves a state; every measurement and every ZUPT an update record.
    int zupts = 0, gated = 0, notused = 0;
    for (const auto& [seq, u] : s1.updates) {
        zupts += u.sensor == Eskf::Sensor::kZupt;
        gated += u.sensor == Eskf::Sensor::kAgl && u.reason == R::kInnovGate;
        notused += u.sensor == Eskf::Sensor::kTrn && u.reason == R::kNotUsed;
    }
    std::printf("      inputs %llu, measurements %d, ZUPTs %d, AGL gated %d, TRN not used %d\n",
                static_cast<unsigned long long>(c1.inputs()), meas, zupts, gated, notused);
    CHECK(c1.inputs() == 2300 + static_cast<std::uint64_t>(meas) && s1.states.size() == c1.inputs() &&
              s1.updates.size() == static_cast<size_t>(meas + zupts) && zupts > 0 && gated >= 1 && notused == 46,
          "nav: TEST-029 every input leaves a state, every measurement and ZUPT an update record");

    // Start-up steps, IMU holes and dropped samples are events.
    auto has = [&](const char* what) {
        return std::any_of(s1.events.begin(), s1.events.end(),
                           [&](const std::string& e) { return e.find(what) != std::string::npos; });
    };
    for (const auto& e : s1.events) std::printf("      event: %s\n", e.c_str());
    CHECK(has("static alignment") && has("heading from magnetometer") && has("altitude datum") && has("airborne") &&
              has("IMU hole") && has("dropped"),
          "nav: TEST-029 start-up steps, IMU holes and dropped samples are logged as events");
}

// TEST-038 (R2.5a): vehicle profiles. The same made-up profile as tools/check_profiles.py
// --selfcheck, so the C++ and Python readers must give the same fingerprint.
static const char* const kProfileGood = R"(schema: 1
name: test
kind: multirotor
px4_airframe: 4001_gz_x500
sim_model: x500_gdn
filter_config: config/filter/default.yaml
filter.r_agl: 40
aiding.agl: true
aiding.baro: true
aiding.mag: true
aiding.zupt: false
sensor.fc_imu.kind: imu
sensor.fc_imu.topic: /fmu/out/sensor_combined
sensor.fc_imu.frame_id: base_link
sensor.fc_imu.mount_xyz_m: 0 0 0
sensor.fc_imu.mount_rpy_deg: 0 0 0
sensor.fc_imu.mount_source: placeholder
sensor.fc_imu.gdn_input: imu
sensor.radar.kind: radar_altimeter
sensor.radar.topic: /gdn/agl_meas
sensor.radar.frame_id: agl_link
sensor.radar.mount_xyz_m: 0 0 -0.06
sensor.radar.mount_rpy_deg: 0 90 0
sensor.radar.mount_source: placeholder
sensor.radar.gdn_input: agl
sensor.baro.kind: baro
sensor.baro.topic: /gdn/baro_meas
sensor.baro.frame_id: base_link
sensor.baro.mount_xyz_m: 0 0 0
sensor.baro.mount_rpy_deg: 0 0 0
sensor.baro.mount_source: placeholder
sensor.baro.gdn_input: baro
sensor.mag.kind: mag
sensor.mag.topic: /gdn/mag_meas
sensor.mag.frame_id: base_link
sensor.mag.mount_xyz_m: 0 0 0
sensor.mag.mount_rpy_deg: 0 0 0
sensor.mag.mount_source: placeholder
sensor.mag.gdn_input: mag
)";

static Aiding MakeAiding(bool agl, bool baro, bool mag, bool zupt) {
    Aiding a;
    a.agl = agl;
    a.baro = baro;
    a.mag = mag;
    a.zupt = zupt;
    return a;
}

static std::string ReplaceOnce(std::string s, const std::string& a, const std::string& b) {
    const auto i = s.find(a);
    if (i != std::string::npos) s.replace(i, a.size(), b);
    return s;
}

static void TestVehicleProfiles() {
    const FilterConfig& def = DefaultConfig();
    std::string err;
    // Every profile in config/vehicles/ loads, and its filter config and overrides apply.
    int nfiles = 0, nbad = 0;
    std::vector<std::string> names;
    std::error_code ec;
    for (const auto& ent : std::filesystem::directory_iterator(DataPath("config/vehicles"), ec)) {
        if (ent.path().extension() != ".yaml") continue;
        ++nfiles;
        VehicleProfile vp;
        FilterConfig fc;
        const bool ok = LoadVehicleProfile(ent.path().string(), &vp, &err) &&
                        LoadFilterConfig(DataPath(vp.filter_config), &fc, &err) && ApplyProfileFilter(vp, &fc, &err) &&
                        vp.name == ent.path().stem().string();
        if (!ok) {
            std::printf("      %s: %s\n", ent.path().filename().c_str(), err.c_str());
            ++nbad;
        } else {
            names.push_back(vp.name);
        }
    }
    std::sort(names.begin(), names.end());
    CHECK(nfiles >= 3 && nbad == 0 && std::binary_search(names.begin(), names.end(), "x500") &&
              std::binary_search(names.begin(), names.end(), "standard_vtol") &&
              std::binary_search(names.begin(), names.end(), "rc_cessna"),
          "profile: TEST-038 every file in config/vehicles/ loads (x500, standard_vtol, rc_cessna), with its filter");

    const std::string good = kProfileGood;
    VehicleProfile p;
    const bool read = ParseVehicleProfile(good, "t", &p, &err);
    CHECK(read && p.filter_overrides.size() == 1 && p.aiding.agl && p.aiding.baro && p.aiding.mag && !p.aiding.zupt &&
              p.sensors.size() == 4 && std::abs(p.sensors[1].xyz[2] + 0.06) < 1e-12 &&
              std::abs(p.sensors[1].rpy_deg[1] - 90.0) < 1e-12,
          "profile: TEST-038 a good profile reads (an override, zupt off, 4 sensors, mounts)");
    const auto refused = [](const std::string& text, const char* expect) {
        VehicleProfile q;
        std::string e;
        const bool ok = ParseVehicleProfile(text, "t", &q, &e);
        if (ok || e.find(expect) == std::string::npos) std::printf("      expected '%s', got: %s\n", expect, e.c_str());
        return !ok && e.find(expect) != std::string::npos;
    };
    CHECK(refused(good + "aiding.zupt: true\n", "given twice") && refused(good + "colour: red\n", "unknown key") &&
              refused(ReplaceOnce(good, "kind: multirotor", "kind: blimp"), "kind must be") &&
              refused(ReplaceOnce(good, "aiding.mag: true\n", ""), "missing aiding.mag") &&
              refused(ReplaceOnce(good, "mount_xyz_m: 0 0 -0.06", "mount_xyz_m: 0 -0.06"), "three numbers") &&
              refused(ReplaceOnce(good, "sensor.mag.gdn_input: mag", "sensor.mag.gdn_input: baro"),
                      "more than one sensor") &&
              refused(ReplaceOnce(good, "sensor.radar.gdn_input: agl", "sensor.radar.gdn_input: none"),
                      "aiding.agl is true") &&
              refused(ReplaceOnce(good, "sensor.baro.mount_source: placeholder\n", ""), "missing mount_source"),
          "profile: TEST-038 refused: a key twice, unknown key, unknown kind, missing aiding, bad mount, two sensors "
          "on one input, aiding without its sensor, a missing sensor field");
    VehicleProfile shuffled, changed;
    std::string reversed = "# a comment\n";
    {
        std::vector<std::string> lines;
        std::istringstream is(good);
        for (std::string l; std::getline(is, l);) lines.push_back(l);
        for (auto it = lines.rbegin(); it != lines.rend(); ++it) reversed += ReplaceOnce(*it, ": ", ":   ") + "\n";
    }
    const bool fp = ParseVehicleProfile(reversed, "t", &shuffled, &err) &&
                    ParseVehicleProfile(ReplaceOnce(good, "filter.r_agl: 40", "filter.r_agl: 41"), "t", &changed, &err);
    std::printf("      fingerprint %s (tools/check_profiles.py --selfcheck: d50f83eda51b)\n", p.fingerprint.c_str());
    CHECK(
        fp && p.fingerprint == "d50f83eda51b" && shuffled.fingerprint == p.fingerprint &&
            changed.fingerprint != p.fingerprint,
        "profile: TEST-038 fingerprint as tools/vehicle_profile.py's; comments, order, spacing don't count, values do");

    // The filter overrides apply on top of the file; an unknown key is refused.
    FilterConfig fc = def;
    const bool applied = ApplyProfileFilter(p, &fc, &err);
    VehicleProfile badkey;
    FilterConfig fc2 = def;
    const bool refused_key =
        ParseVehicleProfile(ReplaceOnce(good, "filter.r_agl", "filter.r_algae"), "t", &badkey, &err) &&
        !ApplyProfileFilter(badkey, &fc2, &err) && err.find("unknown key") != std::string::npos;
    CHECK(applied && fc.eskf.r_agl == 40.0 && FilterOverrides(def, fc) == "r_agl=40" &&
              FilterFingerprint(fc) != FilterFingerprint(def) && refused_key,
          "profile: TEST-038 filter overrides apply on top of the file (and change its fingerprint); unknown refused");

    // Aiding in NavCore: the same synthetic run with each aiding on, and with all off.
    const std::string mp = "/tmp/gdn_selftest_profile_map.bin";
    WritePlaneMap(mp, 0.2, 500.0);
    MapDb map;
    map.Load(mp);
    using S = Eskf::Sensor;
    using R = Eskf::Reason;
    const auto count = [](const RecordingSink& k, std::initializer_list<S> ss, R r) {
        int n = 0;
        for (const auto& [seq, u] : k.updates)
            for (S s : ss) n += u.sensor == s && u.reason == r;
        return n;
    };
    RecordingSink on, off, only_baro_off;
    NavCore c_on(def, map, TrnModel::kAgl, &on);
    NavCore c_off(def, map, TrnModel::kAgl, &off, MakeAiding(false, false, false, false));
    NavCore c_nb(def, map, TrnModel::kAgl, &only_baro_off, MakeAiding(true, false, true, true));
    FeedSyntheticRun(&c_on, false);
    FeedSyntheticRun(&c_off, false);
    FeedSyntheticRun(&c_nb, false);
    const std::initializer_list<S> mag = {S::kMag3, S::kMagHeading};
    const int on_zupt = count(on, {S::kZupt}, R::kApplied), on_baro = count(on, {S::kBaro}, R::kApplied),
              on_mag = count(on, mag, R::kApplied), on_agl = count(on, {S::kAgl}, R::kApplied);
    const int off_applied = count(off, {S::kZupt, S::kBaro, S::kAgl, S::kMag3, S::kMagHeading}, R::kApplied);
    const int off_unused_zupt = count(off, {S::kZupt}, R::kNotUsed),
              off_unused_baro = count(off, {S::kBaro}, R::kNotUsed), off_unused_mag = count(off, mag, R::kNotUsed),
              off_unused_agl = count(off, {S::kAgl}, R::kNotUsed);
    bool heading = false;
    for (const std::string& e : off.events)
        heading = heading || e.find("heading from magnetometer") != std::string::npos;
    std::printf(
        "      all on: applied zupt %d, baro %d, mag %d, agl %d; all off: applied %d, not used zupt %d, baro %d, "
        "mag %d, agl %d\n",
        on_zupt, on_baro, on_mag, on_agl, off_applied, off_unused_zupt, off_unused_baro, off_unused_mag,
        off_unused_agl);
    CHECK(on_zupt > 0 && on_baro > 0 && on_mag > 0 && on_agl > 0 && off_applied == 0 && off_unused_zupt > 0 &&
              off_unused_baro > 0 && off_unused_mag > 0 && off_unused_agl > 0 && heading,
          "profile: TEST-038 aiding off is 'not used' in the log (zupt, baro, mag, agl); the magnetometer still gives "
          "the heading");
    CHECK(count(only_baro_off, {S::kBaro}, R::kApplied) == 0 && count(only_baro_off, {S::kAgl}, R::kApplied) > 0 &&
              count(only_baro_off, {S::kZupt}, R::kApplied) == on_zupt,
          "profile: TEST-038 one aiding off leaves the others: baro off, AGL and ZUPT still applied");
    // A run with every aiding on is the run before profiles: the default Aiding.
    RecordingSink dflt;
    NavCore c_d(def, map, TrnModel::kAgl, &dflt, Aiding{});
    FeedSyntheticRun(&c_d, false);
    bool same = dflt.states.size() == on.states.size();
    for (size_t i = 0; same && i < on.states.size(); ++i) same = dflt.states[i] == on.states[i];
    CHECK(same, "profile: TEST-038 all aiding on gives the run without a profile, state for state");
}

// TEST-039 (R2.5b): the flight regime from PX4. A synthetic flight: parked 8 s, take-off,
// north at 5 m/s, back down, then parked 25 s after rolling 2 deg on touchdown (a slope).
// gentle: the climb is at 0.2 m/s^2 (under ground_accel_tol), which the IMU alone reads as
// still. regime: PX4's status (1 Hz) and land detector (on change) are fed. IMU 100 Hz;
// mag, baro and AGL 10 Hz. Returns the touchdown time (filter clock, s).
static double FeedLandingRun(NavCore* c, bool regime, bool gentle) {
    using V3 = Eigen::Vector3d;
    std::mt19937_64 rng(39);
    std::normal_distribution<double> n(0.0, 1.0);
    const FilterConfig& fc = DefaultConfig();
    const V3 m_ref(fc.eskf.mag_ref_north, fc.eskf.mag_ref_east, fc.eskf.mag_ref_down);
    const double t0 = 1.0;  // the IMU clock's start, s
    // Vertical profile (NED down acceleration) and the north leg.
    const double climb_a = gentle ? -0.2 : -2.0, climb_s = gentle ? 5.0 : 1.0;
    const double t_up0 = 8.0, t_up1 = t_up0 + climb_s, t_upstop = t_up1 + climb_s;  // accel, then brake
    const double t_n0 = t_upstop + 1.0, t_n1 = t_n0 + 1.0, t_n2 = t_n1 + 9.0, t_n3 = t_n2 + 1.0;
    const double t_dn0 = t_n3 + 1.0, t_dn1 = t_dn0 + climb_s, t_land = t_dn1 + climb_s;
    const double t_end = t_land + 25.0, roll = 2.0 * Eskf::kDeg;
    double vd = 0.0, pd = 0.0, vn = 0.0, pn = 0.0, phi = 0.0;
    bool landed_now = true, first_land = true;
    for (int i = 0; t0 + i * 0.01 < t0 + t_end; ++i) {
        const double tt = i * 0.01;
        double ad = 0.0, an = 0.0, wx = 0.0;
        if (tt >= t_up0 && tt < t_up1) ad = climb_a;
        if (tt >= t_up1 && tt < t_upstop) ad = -climb_a;
        if (tt >= t_n0 && tt < t_n1) an = 5.0;
        if (tt >= t_n2 && tt < t_n3) an = -5.0;
        if (tt >= t_dn0 && tt < t_dn1) ad = -climb_a;
        if (tt >= t_dn1 && tt < t_land) ad = climb_a;
        if (tt >= t_land && tt < t_land + 1.0) wx = roll;  // touchdown on a 2 deg slope
        vd += ad * 0.01;
        pd += vd * 0.01;
        vn += an * 0.01;
        pn += vn * 0.01;
        phi += wx * 0.01;
        const Eigen::Matrix3d R = Eigen::AngleAxisd(phi, V3::UnitX()).toRotationMatrix();  // body to NED
        const V3 f_b = R.transpose() * V3(an, 0.0, ad - Eskf::kG);
        const V3 a = f_b + V3(0.02 * n(rng), 0.02 * n(rng), 0.02 * n(rng));
        const V3 w = V3(wx, 0.0, 0.0) + V3(1e-4 * n(rng), 1e-4 * n(rng), 1e-4 * n(rng));
        const std::uint64_t t_us = static_cast<std::uint64_t>(std::llround((t0 + tt) * 1e6));
        c->Imu(t_us, a, w, 10000);
        if (regime) {
            const bool landed = tt < t_up0 + 0.5 || tt >= t_land + 1.0;  // PX4's detector lags a little
            if (i % 100 == 2) c->Px4Status(kPx4ArmingArmed, 1, false);
            if (first_land || landed != landed_now) {
                c->LandDetected(landed);
                landed_now = landed;
                first_land = false;
            }
        }
        if (i % 10 == 5) c->Mag(R.transpose() * m_ref + V3(0.5 * n(rng), 0.5 * n(rng), 0.5 * n(rng)));
        if (i % 10 == 7) c->Baro(pd + 3.0 + 0.3 * n(rng));
        if (i % 10 == 9) c->Agl(2.0 - pd - 0.2 * pn + 0.2 * n(rng));  // over h = 500 + 0.2 n, 2 m up when parked
    }
    return t0 + t_land;
}

static void TestFlightRegime() {
    const FilterConfig& def = DefaultConfig();
    using S = Eskf::Sensor;
    using R = Eskf::Reason;
    // The regime from PX4's fields.
    CHECK(RegimeFromPx4(2, 1, false, false) == Regime::kHover && RegimeFromPx4(2, 1, false, true) == Regime::kGround &&
              RegimeFromPx4(1, 1, false, false) == Regime::kGround &&
              RegimeFromPx4(2, 2, false, false) == Regime::kCruise &&
              RegimeFromPx4(2, 1, true, false) == Regime::kTransition &&
              RegimeFromPx4(2, 2, true, false) == Regime::kTransition &&
              RegimeFromPx4(1, 2, false, true) == Regime::kGround,
          "regime: TEST-039 from PX4: landed or disarmed ground, else transition, cruise (fixed wing) or hover");

    // Profiles: schema 2 rules read; ZUPT in flight and a missing rule are refused; schema 1
    // reads with the default rules.
    std::string err;
    std::string rules;
    for (const char* r : {"ground", "hover", "transition", "cruise"})
        for (const char* a : {"agl", "baro", "mag"})
            rules += std::string("regime.") + r + "." + a + ": " +
                     (std::string(r) == "ground" && std::string(a) == "agl" ? "false" : "true") + "\n";
    const std::string good2 =
        ReplaceOnce(kProfileGood, "schema: 1", "schema: 2") + rules + "regime.ground.zupt: true\n";
    VehicleProfile p2, p1, bad;
    const bool r2 = ParseVehicleProfile(good2, "t", &p2, &err);
    const bool r1 = ParseVehicleProfile(kProfileGood, "t", &p1, &err);
    const bool zupt_air = !ParseVehicleProfile(good2 + "regime.cruise.zupt: true\n", "t", &bad, &err) &&
                          err.find("ground's alone") != std::string::npos;
    const bool missing = !ParseVehicleProfile(ReplaceOnce(good2, "regime.hover.mag: true\n", ""), "t", &bad, &err) &&
                         err.find("missing regime.hover.mag") != std::string::npos;
    CHECK(
        r2 && !p2.aiding.rules.ground.agl && p2.aiding.rules.ground_zupt && p2.aiding.rules.cruise.agl && r1 &&
            !p1.aiding.rules.ground.agl && zupt_air && missing,
        "regime: TEST-039 profile rules read (schema 2); ZUPT in flight and a missing rule refused; schema 1 defaults");

    const std::string mp = "/tmp/gdn_selftest_regime_map.bin";
    WritePlaneMap(mp, 0.2, 500.0);
    MapDb map;
    map.Load(mp);
    // RecordingSink keeps updates without their time; keep a timed copy.
    struct TimedSink : RecordingSink {
        std::vector<std::tuple<double, S, R>> timed;
        std::vector<std::uint32_t> flags;
        void Update(std::uint64_t seq, double t, const Eskf::UpdateInfo& u) override {
            RecordingSink::Update(seq, t, u);
            timed.emplace_back(t, u.sensor, u.reason);
        }
        void State(std::uint64_t seq, const NavCore& c) override {
            RecordingSink::State(seq, c);
            flags.push_back(static_cast<std::uint32_t>(c.State()[kStateSize - 1]));
        }
    };
    const auto n_upd = [](const TimedSink& k, S s, R r, double lo, double hi) {
        int n = 0;
        for (const auto& [t, ss, rr] : k.timed) n += ss == s && rr == r && t >= lo && t < hi;
        return n;
    };
    TimedSink with, without;
    NavCore c_with(def, map, TrnModel::kAgl, &with), c_without(def, map, TrnModel::kAgl, &without);
    const double t_land = FeedLandingRun(&c_with, true, false);
    FeedLandingRun(&c_without, false, false);
    const double t_up = 1.0 + 8.0, t_end = t_land + 25.0;
    const int z_after_with = n_upd(with, S::kZupt, R::kApplied, t_land + 1.0, 1e9);
    const int z_after_without = n_upd(without, S::kZupt, R::kApplied, t_land + 1.0, 1e9);
    const int z_air_with = n_upd(with, S::kZupt, R::kApplied, t_up + 0.5, t_land + 1.0);
    bool rearmed = false, seq_ok = false;
    std::string regimes;
    for (const std::string& e : with.events) {
        rearmed = rearmed || e.find("ZUPT re-armed") != std::string::npos;
        if (e.rfind("regime: ", 0) == 0) regimes += e.substr(8, e.find(" at t=") - 8) + "; ";
    }
    seq_ok = regimes == "unknown -> ground; ground -> hover; hover -> ground; ";
    const double v_end_with = c_with.eskf().vel().head<2>().norm(),
                 v_end_without = c_without.eskf().vel().head<2>().norm();
    std::printf(
        "      regimes: %s ZUPT after landing: %d with the regime, %d without; in the air %d; "
        "final speed %.3f with, %.3f m/s without\n",
        regimes.c_str(), z_after_with, z_after_without, z_air_with, v_end_with, v_end_without);
    CHECK(
        seq_ok && rearmed && c_with.regime() == Regime::kGround && (with.flags.back() >> 4) == 1,
        "regime: TEST-039 GDN follows PX4: ground, hover, ground; re-armed on landing; the regime in the state flags");
    CHECK(z_after_with > 100 && z_after_without == 0 && z_air_with == 0,
          "regime: TEST-039 ZUPT resumes after landing on a 2 deg slope (none without the regime; none in the air)");
    // The altimeter's ground rule: not used before take-off with the regime.
    const int agl_ground_used =
        n_upd(with, S::kAgl, R::kApplied, 0.0, t_up + 0.5) + n_upd(with, S::kAgl, R::kInit, 0.0, t_up + 0.5);
    const int agl_ground_unused = n_upd(with, S::kAgl, R::kNotUsed, 0.0, t_up);
    const int agl_air = n_upd(with, S::kAgl, R::kApplied, t_up + 0.5, t_land);
    CHECK(agl_ground_used == 0 && agl_ground_unused > 0 && agl_air > 0,
          "regime: TEST-039 the altimeter is 'not used' on the ground, applied in the air (the profiles' rule)");

    // A gentle take-off the IMU reads as still: without the regime ZUPT holds the climb at
    // zero; with it, none in the air.
    TimedSink g_with, g_without;
    NavCore cg_with(def, map, TrnModel::kAgl, &g_with), cg_without(def, map, TrnModel::kAgl, &g_without);
    FeedLandingRun(&cg_with, true, true);
    FeedLandingRun(&cg_without, false, true);
    const int gz_with = n_upd(g_with, S::kZupt, R::kApplied, t_up + 0.5, t_up + 5.0);
    const int gz_without = n_upd(g_without, S::kZupt, R::kApplied, t_up + 0.5, t_up + 5.0);
    std::printf("      gentle climb (0.2 m/s^2): ZUPT applied while climbing %d with the regime, %d without\n", gz_with,
                gz_without);
    CHECK(gz_with == 0 && gz_without > 10,
          "regime: TEST-039 a climb the IMU reads as still gets no ZUPT with the regime (without it, ZUPT holds it)");

    // No PX4 input: the regime stays unknown, so the ground monitor alone decides, as before
    // R2.5b (its latch: ZUPT before take-off only; the R2.5a selftest checks that path is
    // unchanged, state for state).
    const int z_before_without = n_upd(without, S::kZupt, R::kApplied, 0.0, t_up);
    CHECK(c_without.regime() == Regime::kUnknown && z_before_without > 0 && z_after_without == 0 && t_end > t_land,
          "regime: TEST-039 without PX4 input the regime stays unknown: ZUPT before take-off, never again");
}

// TEST-040 (R2.6a): a scenario's start error. Parked until static alignment, then one
// magnetometer reading aligns the heading: the position moves by the start error and the
// filter is told sigma = max(distance, 10 m), as mc_campaign --start-error.
static void TestStartError() {
    using V3 = Eigen::Vector3d;
    const FilterConfig& def = DefaultConfig();
    const std::string mp = "/tmp/gdn_selftest_start_map.bin";
    WritePlaneMap(mp, 0.2, 500.0);
    MapDb map;
    map.Load(mp);
    const V3 m_ref(def.eskf.mag_ref_north, def.eskf.mag_ref_east, def.eskf.mag_ref_down);
    const auto run = [&](double n, double e, RecordingSink* sink) {
        auto c = std::make_unique<NavCore>(def, map, TrnModel::kAgl, sink);
        c->SetStartError(n, e);
        std::uint64_t t_us = 1000000;
        for (int i = 0; i < 800; ++i) {
            t_us += 10000;
            c->Imu(t_us, V3(0.0, 0.0, -Eskf::kG), V3::Zero(), 10000);
        }
        c->Mag(m_ref);
        return c;
    };
    RecordingSink with, without, small;
    const auto cw = run(100.0, 50.0, &with);
    const auto co = run(0.0, 0.0, &without);
    const auto cs = run(3.0, 4.0, &small);
    const double sig = std::hypot(100.0, 50.0);
    bool event = false;
    for (const std::string& ev : with.events)
        event = event || ev.rfind("start error: 100.00 m north, 50.00 m east", 0) == 0;
    bool none_event = true;
    for (const std::string& ev : without.events) none_event = none_event && ev.rfind("start error", 0) != 0;
    std::printf(
        "      start error: position (%.3f, %.3f) m, sigma %.2f m (asked 100, 50; %.2f); 5 m asked: sigma %.2f m\n",
        cw->eskf().pos().x(), cw->eskf().pos().y(), std::sqrt(cw->eskf().P()(0, 0)), sig,
        std::sqrt(cs->eskf().P()(0, 0)));
    CHECK(cw->eskf().yaw_aligned() && std::abs(cw->eskf().pos().x() - 100.0) < 1e-9 &&
              std::abs(cw->eskf().pos().y() - 50.0) < 1e-9 && std::abs(std::sqrt(cw->eskf().P()(0, 0)) - sig) < 1e-9 &&
              std::abs(std::sqrt(cw->eskf().P()(1, 1)) - sig) < 1e-9 && event,
          "scenario: TEST-040 a start error moves GDN's position once heading is aligned, sigma the distance");
    CHECK(std::abs(co->eskf().pos().x()) < 1e-9 && std::abs(co->eskf().pos().y()) < 1e-9 && none_event &&
              std::abs(std::sqrt(cs->eskf().P()(0, 0)) - 10.0) < 1e-9,
          "scenario: TEST-040 none asked: no move and no event; a 5 m error is told sigma 10 m (the floor)");
}

// TEST-050 (R3.2): odometry. The config and profile schemas that carry it, the update's
// measurement model against finite differences, the lever arm, and NavCore's use of
// consecutive poses: a synthetic flight with odometry as its only aiding in flight.
static VehicleSensor OdomTestSensor() {  // a lidar mounted upside down, turned 30 deg, off centre
    VehicleSensor s;
    s.id = "lidar";
    s.gdn_input = "odom";
    s.xyz[0] = 0.1;
    s.xyz[1] = 0.05;
    s.xyz[2] = -0.11;
    s.rpy_deg[0] = 180.0;
    s.rpy_deg[2] = 30.0;
    return s;
}

// Parked 8 s, then along the heading at up to 6 m/s, with two turns, until t_end (s from
// the start). Heading psi0 = 0.3 rad; the magnetometer, read while parked, says psi0 plus
// mag_off_deg, which is where the filter's heading starts. Odometry at 10 Hz (if
// with_odom): the pose of OdomTestSensor() in a frame turned by frame_yaw and moved by
// frame_t, its position walking off by sigma_v per axis per second (white velocity noise),
// stamped from 1.8e9 s as ROS time is. gap: no odometry from 30 to 31.5 s. accel_bias: an
// accelerometer bias the filter doesn't know (body, m/s^2). Returns the true position,
// velocity and heading at the end through the pointers. R3.3: slide, a LIO that slides:
// from slide.from to slide.to (s) the odometry's velocity error along its frame's x grows
// at slide.rate (m/s^2), then it's right again; scan_info, if set: a scan geometry at 10 Hz
// with that weakest direction at time t (NavCore::Scan).
struct OdomSlide {
    double from = 1e9, to = 1e9, rate = 0.0;
};
static void FeedOdomRun(NavCore* c, bool with_odom, double frame_yaw, const Eigen::Vector3d& frame_t, double sigma_v,
                        double mag_off_deg, bool gap, Eigen::Vector3d* p_end, Eigen::Vector3d* v_end, double* psi_end,
                        double t_end = 70.0, const Eigen::Vector3d& accel_bias = Eigen::Vector3d::Zero(),
                        const OdomSlide& slide = {}, const std::function<double(double)>& scan_info = nullptr) {
    using V3 = Eigen::Vector3d;
    using M3 = Eigen::Matrix3d;
    std::mt19937_64 rng(50), rng_odom(51);  // the odometry's noise from its own stream (and distribution:
    std::normal_distribution<double> n(0.0, 1.0), n_odom(0.0, 1.0);  // one keeps a cached draw)
    const FilterConfig& fc = DefaultConfig();
    const V3 m_ref(fc.eskf.mag_ref_north, fc.eskf.mag_ref_east, fc.eskf.mag_ref_down);
    M3 r_bs;
    V3 lever;
    OdomMountFrd(OdomTestSensor(), &r_bs, &lever);
    c->SetOdomMount(r_bs, lever);
    const M3 r_a = Eigen::AngleAxisd(frame_yaw, V3::UnitZ()).toRotationMatrix() *
                   Eigen::AngleAxisd(0.2, V3::UnitX()).toRotationMatrix();  // and tilted: any frame
    const double dt = 0.01, psi0 = 0.3;
    double psi = psi0, speed = 0.0;
    V3 p = V3::Zero(), walk = V3::Zero();
    for (int i = 0; i * dt < t_end; ++i) {
        const double tt = i * dt;
        const double sdot = (tt >= 8.0 && tt < 11.0) ? 2.0 : 0.0;
        const double psidot = (tt >= 15.0 && tt < 25.0) ? 0.15 : (tt >= 35.0 && tt < 45.0) ? -0.15 : 0.0;
        const V3 dir(std::cos(psi), std::sin(psi), 0.0), side(-std::sin(psi), std::cos(psi), 0.0);
        const V3 a_n = sdot * dir + speed * psidot * side;
        const M3 r_wb = Eigen::AngleAxisd(psi, V3::UnitZ()).toRotationMatrix();
        const V3 f_b = r_wb.transpose() * (a_n - V3(0.0, 0.0, Eskf::kG));
        const V3 w_b(0.0, 0.0, psidot);
        speed += sdot * dt;
        psi += psidot * dt;
        p += speed * V3(std::cos(psi), std::sin(psi), 0.0) * dt;
        const std::uint64_t t_us = 1000000 + static_cast<std::uint64_t>(i) * 10000;
        // The bias turns on after alignment (alignment would take it as tilt).
        const V3 ba = tt >= 7.0 ? accel_bias : V3::Zero();
        c->Imu(t_us, f_b + ba + 0.01 * V3(n(rng), n(rng), n(rng)), w_b + 1e-4 * V3(n(rng), n(rng), n(rng)), 10000);
        if (i % 10 == 5 && tt < 7.0) {
            const M3 r_mag = Eigen::AngleAxisd(psi + mag_off_deg * Eskf::kDeg, V3::UnitZ()).toRotationMatrix();
            c->Mag(r_mag.transpose() * m_ref);
        }
        if (scan_info && i % 10 == 1) {
            ScanGeometry g;
            g.points = 5000;
            g.planes = 100;
            g.info = {scan_info(tt), 20.0, 80.0};
            c->Scan(1.8e9 + tt, g);
        }
        if (with_odom && i % 10 == 3 && !(gap && tt >= 30.0 && tt < 31.5)) {
            const M3 r_wb2 = Eigen::AngleAxisd(psi, V3::UnitZ()).toRotationMatrix();
            walk += sigma_v * 0.1 * V3(n_odom(rng_odom), n_odom(rng_odom), n_odom(rng_odom));
            if (tt >= slide.from && tt < slide.to) walk += 0.1 * slide.rate * (tt - slide.from) * V3::UnitX();
            const V3 p_o = r_a.transpose() * (p + r_wb2 * lever - frame_t) + walk;
            const Eigen::Quaterniond q_o(r_a.transpose() * r_wb2 * r_bs);
            c->Odom(1.8e9 + tt, p_o, q_o);
        }
    }
    *p_end = p;
    *v_end = speed * V3(std::cos(psi), std::sin(psi), 0.0);
    *psi_end = psi;
}

static double YawOf(const Eigen::Quaterniond& q) {
    const Eigen::Vector3d f = q * Eigen::Vector3d::UnitX();
    return std::atan2(f.y(), f.x());
}

static void TestOdometry() {
    using V3 = Eigen::Vector3d;
    using M3 = Eigen::Matrix3d;
    std::string err;
    // --- The filter config: schema 2 adds odom_*; schema 1 (every run log before R3.2)
    // still reads, with the fingerprint it had.
    std::vector<std::string> lines;
    {
        std::ifstream f(DataPath(kDefaultFilterConfig));
        for (std::string l; std::getline(f, l);)
            if (l.rfind("odom_", 0) != 0) lines.push_back(l.rfind("schema:", 0) == 0 ? "schema: 1" : l);
    }
    const std::string tp = "/tmp/gdn_selftest_filter_v1.yaml";
    {
        std::ofstream f(tp);
        for (const auto& l : lines) f << l << "\n";
    }
    FilterConfig v1, back, bad;
    const bool v1_ok = LoadFilterConfig(tp, &v1, &err);
    { std::ofstream(tp + ".dump") << DumpFilterConfig(v1); }
    const bool dumped = LoadFilterConfig(tp + ".dump", &back, &err) && back.schema == 1 &&
                        FilterFingerprint(back) == FilterFingerprint(v1);
    { std::ofstream(tp + ".bad") << DumpFilterConfig(v1) << "odom_sigma_v: 0.15\n"; }
    const bool refused = !LoadFilterConfig(tp + ".bad", &bad, &err) && err.find("needs schema 2") != std::string::npos;
    std::printf("      schema 1 (no odom_*): fingerprint %s, the default's before R3.2 9025345f59ba; now %s\n",
                v1_ok ? FilterFingerprint(v1).c_str() : "-", FilterFingerprint(DefaultConfig()).c_str());
    CHECK(v1_ok && v1.schema == 1 && FilterFingerprint(v1) == "9025345f59ba" && dumped && refused &&
              DefaultConfig().schema == kFilterConfigSchema,
          "odom: TEST-050 config schema 1 reads without odom_* and fingerprints as before R3.2 (run logs replay); "
          "dumps back; an odom_ key in it is refused");

    // --- Profiles: schema 3's aiding.odom.
    std::string rules;
    for (const char* r : {"ground", "hover", "transition", "cruise"})
        for (const char* a : {"agl", "baro", "mag"})
            rules += std::string("regime.") + r + "." + a + ": " +
                     (std::string(r) == "ground" && std::string(a) == "agl" ? "false" : "true") + "\n";
    rules += "regime.ground.zupt: true\n";
    const std::string lidar =
        "sensor.lidar.kind: lidar\nsensor.lidar.topic: /livox/lidar\nsensor.lidar.frame_id: livox_frame\n"
        "sensor.lidar.mount_xyz_m: 0 0 -0.11\nsensor.lidar.mount_rpy_deg: 180 0 0\n"
        "sensor.lidar.mount_source: placeholder\nsensor.lidar.gdn_input: odom\n";
    const std::string good3 =
        ReplaceOnce(kProfileGood, "schema: 1", "schema: 3") + rules + "aiding.odom: true\n" + lidar;
    VehicleProfile p3, p1, pb;
    const bool r3 = ParseVehicleProfile(good3, "t", &p3, &err);
    const bool r1 = ParseVehicleProfile(kProfileGood, "t", &p1, &err);
    const auto refuses = [&](const std::string& text, const char* expect) {
        std::string e;
        const bool no = !ParseVehicleProfile(text, "t", &pb, &e) && e.find(expect) != std::string::npos;
        if (!no) std::printf("      expected '%s', got: %s\n", expect, e.empty() ? "read" : e.c_str());
        return no;
    };
    const bool missing = refuses(ReplaceOnce(good3, "aiding.odom: true\n", ""), "missing aiding.odom");
    const bool old = refuses(ReplaceOnce(good3, "schema: 3", "schema: 2"), "aiding.odom needs schema 3");
    const bool nosensor = refuses(ReplaceOnce(good3, "sensor.lidar.gdn_input: odom", "sensor.lidar.gdn_input: none"),
                                  "aiding.odom is true");
    CHECK(r3 && p3.aiding.odom && OdomSensor(p3) != nullptr && OdomSensor(p3)->id == "lidar" && r1 && !p1.aiding.odom &&
              OdomSensor(p1) == nullptr && missing && old && nosensor && !Aiding{}.odom,
          "odom: TEST-050 profile schema 3 reads aiding.odom and the odom sensor; missing, in schema 2, or with no "
          "sensor refused; schema 1 and no profile: off");
    // The x500's lidar: upside down in FLU is the body's FRD axes, 0.11 m below the IMU.
    VehicleProfile x500;
    M3 r_bs;
    V3 lever;
    const bool xl = LoadVehicleProfile(DataPath("config/vehicles/x500.yaml"), &x500, &err) && OdomSensor(x500);
    if (xl) OdomMountFrd(*OdomSensor(x500), &r_bs, &lever);
    CHECK(xl && !x500.aiding.odom && OdomSensor(x500)->id == "mid360s_lidar" &&
              (r_bs - M3::Identity()).norm() < 1e-12 && (lever - V3(0.0, 0.0, 0.11)).norm() < 1e-12,
          "odom: TEST-050 x500 profile: odometry from mid360s_lidar, off; its mount in FRD is the body's axes, "
          "0.11 m down");

    // --- The measurement model: innovation and its covariance against a finite-difference
    // Jacobian of v = R^T v_n + (w - b_g) x lever, in a general state (tilted, turning,
    // moving on all axes, gyro bias, correlated P). A gate of ~0 refuses the update, so
    // what was formed is recorded and nothing changes.
    {
        EskfConfig cfg = Cfg();
        cfg.odom_gate_chi2 = 1e-30;
        Eskf e(cfg);
        const M3 r0 =
            (Eigen::AngleAxisd(-3.0 * Eskf::kDeg, V3::UnitY()) * Eigen::AngleAxisd(5.0 * Eskf::kDeg, V3::UnitX()))
                .toRotationMatrix();
        const V3 w_static(0.001, -0.002, 0.0015);
        for (int i = 0; i < 2000 && !e.aligned(); ++i) e.FeedStatic(r0.transpose() * V3(0.0, 0.0, -Eskf::kG), w_static);
        e.TransferAlignYaw(0.7);
        for (int i = 0; i < 200; ++i)
            e.Propagate(e.RestSpecificForce() + V3(1.0, 0.5, -0.3), w_static + V3(0.05, 0.02, 0.1), 0.01);
        const V3 r_l(0.1, 0.05, 0.11), w_m(0.3, -0.2, 0.5), z(1.0, -2.0, 0.5);
        const V3 pos0 = e.pos();
        e.ApplyOdom(z, r_l, w_m);
        const Eskf::UpdateInfo u = e.last_update();
        const auto h = [&](const Eigen::Quaterniond& q, const V3& v, const V3& bg) {
            return V3(q.toRotationMatrix().transpose() * v + (w_m - bg).cross(r_l));
        };
        const V3 y_test = z - h(e.q(), e.vel(), e.gyro_bias());
        Eigen::Matrix<double, 3, 19> hn = Eigen::Matrix<double, 3, 19>::Zero();
        const double eps = 1e-6;
        for (int j = 0; j < 19; ++j) {
            V3 dv = V3::Zero(), dth = V3::Zero(), dbg = V3::Zero();
            if (j >= 3 && j < 6) dv(j - 3) = eps;
            if (j >= 6 && j < 9) dth(j - 6) = eps;
            if (j >= 12 && j < 15) dbg(j - 12) = eps;
            if (dv.isZero() && dth.isZero() && dbg.isZero()) continue;
            const auto qp = [&](double sgn) {
                return Eigen::Quaterniond(e.q() * Eigen::Quaterniond(Eigen::AngleAxisd(
                                                      eps, sgn * (dth.isZero() ? V3::UnitX() : dth.normalized()))));
            };
            const Eigen::Quaterniond q_plus = dth.isZero() ? e.q() : qp(1.0), q_minus = dth.isZero() ? e.q() : qp(-1.0);
            hn.col(j) = (h(q_plus, e.vel() + dv, e.gyro_bias() + dbg) - h(q_minus, e.vel() - dv, e.gyro_bias() - dbg)) /
                        (2.0 * eps);
        }
        const M3 s_num = hn * e.P() * hn.transpose() + cfg.odom_sigma_v * cfg.odom_sigma_v * M3::Identity();
        const double nis_num = y_test.dot(s_num.ldlt().solve(y_test));
        double ds = 0.0, dy = 0.0;
        for (int i = 0; i < 3; ++i) {
            ds = std::max(ds, std::abs(u.s[i] - s_num(i, i)) / s_num(i, i));
            dy = std::max(dy, std::abs(u.y[i] - y_test(i)));
        }
        std::printf("      innovation %.2e off, S diagonal %.1e relative, NIS %.6g vs %.6g by finite differences\n", dy,
                    ds, u.nis, nis_num);
        CHECK(u.sensor == Eskf::Sensor::kOdom && u.dim == 3 && u.reason == Eskf::Reason::kInnovGate && dy < 1e-12 &&
                  ds < 1e-6 && std::abs(u.nis - nis_num) / nis_num < 1e-6 && e.pos() == pos0,
              "odom: TEST-050 innovation and its covariance as a finite-difference Jacobian of "
              "R^T v + (w - b_g) x lever gives them (velocity, attitude, gyro bias); a refused update changes nothing");
    }

    // --- The lever arm: spinning in place at 1 rad/s, the lidar 0.5 m out moves at 0.5 m/s.
    {
        const auto spin = [&](const V3& lever_told, double* v_end, int* applied) {
            Eskf e(Cfg());
            for (int i = 0; i < 2000 && !e.aligned(); ++i) e.FeedStatic(V3(0.0, 0.0, -Eskf::kG), V3::Zero());
            e.TransferAlignYaw(0.0);
            const V3 w(0.0, 0.0, 1.0), r_l(0.5, 0.0, 0.11);
            *applied = 0;
            for (int i = 0; i < 1000; ++i) {
                e.Propagate(V3(0.0, 0.0, -Eskf::kG), w, 0.01);
                if (i % 10 == 9) *applied += e.ApplyOdom(w.cross(r_l), lever_told, w) == Eskf::UpdResult::kApplied;
            }
            *v_end = e.vel().norm();
        };
        double v_right = 0.0, v_wrong = 0.0;
        int n_right = 0, n_wrong = 0;
        spin(V3(0.5, 0.0, 0.11), &v_right, &n_right);
        spin(V3::Zero(), &v_wrong, &n_wrong);
        std::printf(
            "      spinning in place: lever known |v| %.3f m/s (%d of 100 applied); lever ignored |v| %.3f m/s "
            "(%d applied)\n",
            v_right, n_right, v_wrong, n_wrong);
        CHECK(v_right < 0.02 && n_right == 100 && (v_wrong > 0.2 || n_wrong < 50),
              "odom: TEST-050 lever arm: spinning in place, the lidar's 0.5 m/s is put down to the rotation, not to "
              "the vehicle moving");
    }

    // --- NavCore: a flight with odometry as the only aiding in flight (no altimeter, no
    // baro, the magnetometer for the initial heading only, 10 deg off).
    const std::string mp = "/tmp/gdn_selftest_odom_map.bin";
    WritePlaneMap(mp, 0.0, 500.0);
    MapDb map;
    map.Load(mp);
    Aiding aid = MakeAiding(false, false, false, true);
    aid.odom = true;
    // The mechanics, not the tuning: odometry as noisy as the filter is told (0.15 m/s,
    // FAST-LIO2's scatter over structure in TEST-049), white, so NIS can be checked.
    FilterConfig def = DefaultConfig();
    def.eskf.odom_sigma_v = 0.15;
    def.schema = 2;  // R3.2's mechanics, every sample used (R3.3's health: TestOdomHealth)
    struct NisSink : RecordingSink {
        std::vector<double> nis;
        int restarts = 0;
        void Update(std::uint64_t seq, double t, const Eskf::UpdateInfo& u) override {
            RecordingSink::Update(seq, t, u);
            if (u.sensor == Eskf::Sensor::kOdom && u.reason == Eskf::Reason::kApplied) nis.push_back(u.nis);
        }
    };
    const double sv = def.eskf.odom_sigma_v;
    V3 p_t, v_t;
    double psi_t = 0.0;
    // An accelerometer bias the filter doesn't know: odometry holds the velocity, so the
    // position; the IMU alone runs off quadratically.
    const V3 ba(0.05, -0.04, 0.0);
    NisSink with;
    NavCore cw(def, map, TrnModel::kAgl, &with, aid);
    FeedOdomRun(&cw, true, 1.2, V3(1000.0, -300.0, 50.0), sv, 0.0, true, &p_t, &v_t, &psi_t, 70.0, ba);
    NisSink without;
    Aiding no_odom = aid;
    no_odom.odom = false;
    NavCore co(def, map, TrnModel::kAgl, &without, no_odom);
    FeedOdomRun(&co, true, 1.2, V3(1000.0, -300.0, 50.0), sv, 0.0, true, &p_t, &v_t, &psi_t, 70.0, ba);
    const double ew = (cw.eskf().pos() - p_t).head<2>().norm(), eo = (co.eskf().pos() - p_t).head<2>().norm();
    const double vw = (cw.eskf().vel() - v_t).norm(), vo = (co.eskf().vel() - v_t).norm();
    double nis_mean = 0.0;
    for (double x : with.nis) nis_mean += x / static_cast<double>(std::max<size_t>(with.nis.size(), 1));
    bool restart_event = false;
    for (const std::string& ev : with.events)
        restart_event = restart_event || ev.find("restarted") != std::string::npos;
    std::printf(
        "      70 s, %.0f m flown, accel bias 0.05 m/s^2 unknown: with odometry %.2f m and %.3f m/s off, "
        "%zu updates, mean NIS %.2f (3 expected), accel bias found (%.3f, %.3f); without %.1f m and %.2f m/s off\n",
        p_t.norm(), ew, vw, with.nis.size(), nis_mean, cw.eskf().accel_bias().x(), cw.eskf().accel_bias().y(), eo, vo);
    CHECK(ew < 3.0 && vw < 0.15 && eo > 50.0 && vo > 2.0 &&
              (cw.eskf().accel_bias().head<2>() - ba.head<2>()).norm() < 0.02,
          "odom: TEST-050 odometry alone in flight holds velocity and position, and finds an unknown accel bias; "
          "the IMU alone runs off");
    CHECK(with.nis.size() > 500 && nis_mean > 2.0 && nis_mean < 4.5 && restart_event && cw.odom_restarts() == 1,
          "odom: TEST-050 NIS as the noise says (mean near 3 with noise at odom_sigma_v); a 1.5 s gap restarts the "
          "difference once");
    // Heading 10 deg off at the start: body velocity can't see it (turning the whole flight
    // about the vertical changes nothing the IMU or the odometry measure), and the update
    // mustn't move it either; the heading's sigma grows instead.
    NisSink hk;
    NavCore ch(def, map, TrnModel::kAgl, &hk, aid);
    FeedOdomRun(&ch, true, 1.2, V3::Zero(), sv, 10.0, false, &p_t, &v_t, &psi_t, 70.0);
    const double yh = std::remainder(YawOf(ch.eskf().q()) - psi_t, 2 * M_PI) / Eskf::kDeg;
    const double sig_yaw = std::sqrt(ch.eskf().P()(8, 8)) / Eskf::kDeg;
    std::printf(
        "      heading 10 deg off at the start: %.2f deg off after 70 s and the turns, sigma %.1f deg "
        "(5 after alignment)\n",
        yh, sig_yaw);
    CHECK(std::abs(yh - 10.0) < 0.5 && sig_yaw > 5.0,
          "odom: TEST-050 odometry neither corrects nor disturbs heading (unobservable from body velocity); its "
          "sigma grows");
    // Where the odometry's frame is doesn't matter (no noise, so the two can be compared).
    NisSink fa, fb;
    NavCore ca(def, map, TrnModel::kAgl, &fa, aid), cb(def, map, TrnModel::kAgl, &fb, aid);
    FeedOdomRun(&ca, true, 0.0, V3::Zero(), 0.0, 10.0, false, &p_t, &v_t, &psi_t, 40.0);
    FeedOdomRun(&cb, true, 2.5, V3(-5e4, 7e4, 300.0), 0.0, 10.0, false, &p_t, &v_t, &psi_t, 40.0);
    const double dframe = (ca.eskf().pos() - cb.eskf().pos()).norm() + (ca.eskf().vel() - cb.eskf().vel()).norm() +
                          ca.eskf().q().angularDistance(cb.eskf().q());
    std::printf("      odometry frame turned 143 deg and moved 86 km: states differ by %.1e\n", dframe);
    CHECK(fa.nis.size() > 300 && dframe < 1e-6,
          "odom: TEST-050 the odometry's own frame (turned, tilted, 86 km away) doesn't matter: only motion is used");
    // aiding.odom off: every pose 'not used', and the filter runs as with no odometry at all.
    NisSink off_with, off_without;
    Aiding off = aid;
    off.odom = false;
    NavCore c1(def, map, TrnModel::kAgl, &off_with, off), c2(def, map, TrnModel::kAgl, &off_without, off);
    FeedOdomRun(&c1, true, 1.2, V3::Zero(), sv, 10.0, false, &p_t, &v_t, &psi_t, 30.0);
    FeedOdomRun(&c2, false, 1.2, V3::Zero(), sv, 10.0, false, &p_t, &v_t, &psi_t, 30.0);
    int not_used = 0, other = 0;
    for (const auto& [seq, u] : off_with.updates)
        if (u.sensor == Eskf::Sensor::kOdom) (u.reason == Eskf::Reason::kNotUsed ? not_used : other)++;
    CHECK(not_used > 200 && other == 0 && off_with.states.back() == off_without.states.back(),
          "odom: TEST-050 aiding.odom off: every pose logged 'not used', and the state is the run's without odometry");
    // Gaps, stamps going backwards and bad poses only restart the difference.
    {
        NisSink k;
        NavCore c(def, map, TrnModel::kAgl, &k, aid);
        const Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
        const double nan = std::numeric_limits<double>::quiet_NaN();
        c.Odom(100.0, V3::Zero(), q);     // first: init
        c.Odom(100.1, V3(0.5, 0, 0), q);  // differenced (not aligned yet)
        c.Odom(100.9, V3(1.0, 0, 0), q);  // 0.8 s gap: restart
        c.Odom(100.8, V3(1.0, 0, 0), q);  // backwards: restart
        c.Odom(100.9, V3(nan, 0, 0), q);  // bad: refused, nothing kept
        c.Odom(101.0, V3(1.5, 0, 0), q);  // init again
        c.Odom(101.1, V3(2.0, 0, 0), q);  // differenced
        std::vector<Eskf::Reason> rs;
        for (const auto& [seq, u] : k.updates)
            if (u.sensor == Eskf::Sensor::kOdom) rs.push_back(u.reason);
        using R = Eskf::Reason;
        const std::vector<R> want = {R::kInit,     R::kNotAligned, R::kInit,      R::kInit,
                                     R::kBadInput, R::kInit,       R::kNotAligned};
        CHECK(rs == want && c.odom_restarts() == 3,
              "odom: TEST-050 first pose, a gap over odom_max_dt, a stamp going backwards and a NaN pose each start "
              "the difference again; nothing is differenced across them");
    }
}

// TEST-052 (R3.3): odometry health. The config schema that carries it, the scan geometry
// on made-up scenes, the health's decisions on made-up samples, the velocity reset, and
// NavCore with a LIO that slides and a scan geometry that goes weak.
static std::vector<Eigen::Vector3f> PlaneScan(double h, double extent, double step, std::mt19937_64* rng) {
    std::normal_distribution<double> n(0.0, 0.02);
    std::vector<Eigen::Vector3f> pts;
    const int k = static_cast<int>(std::lround(2.0 * extent / step));
    for (int i = 0; i <= k; ++i)
        for (int j = 0; j <= k; ++j) {
            const double x = -extent + i * step, y = -extent + j * step;
            pts.emplace_back(static_cast<float>(x + n(*rng)), static_cast<float>(y + n(*rng)),
                             static_cast<float>(-h + n(*rng)));
        }
    return pts;
}

// R3.3b: asking for a LIO restart (gdn/odom_health.hpp): out restart_s with good scans,
// the vehicle steady; again at most every restart_s.
static void TestLioRestart() {
    using V3 = Eigen::Vector3d;
    std::string err;
    // Config: schema 4 adds the restart keys; a schema 3 file (every run log of R3.3a) reads
    // without them, fingerprints as it did, and never asks.
    static const char* kRestartKeys[] = {"odom_restart_s",         "odom_restart_steady_s", "odom_restart_max_rate_dps",
                                         "odom_restart_max_accel", "odom_min_slam",          // and R3.5b's (schema 5),
                                         "odom_cross_mps",         "odom_cross_speed_mps"};  // R3.6b's (6)
    std::vector<std::string> lines;
    {
        std::ifstream f(DataPath(kDefaultFilterConfig));
        for (std::string l; std::getline(f, l);) {
            bool rk = false;
            for (const char* k : kRestartKeys) rk = rk || l.rfind(std::string(k) + ":", 0) == 0;
            if (!rk) lines.push_back(l.rfind("schema:", 0) == 0 ? "schema: 3" : l);
        }
    }
    const std::string tp = "/tmp/gdn_selftest_filter_v3.yaml";
    {
        std::ofstream f(tp);
        for (const auto& l : lines) f << l << "\n";
    }
    FilterConfig v3, bad;
    const bool v3_ok = LoadFilterConfig(tp, &v3, &err);
    if (!v3_ok) std::printf("      %s\n", err.c_str());
    { std::ofstream(tp + ".bad") << DumpFilterConfig(v3) << "odom_restart_s: 10\n"; }
    const bool refused = !LoadFilterConfig(tp + ".bad", &bad, &err) && err.find("needs schema 4") != std::string::npos;
    std::printf("      schema 3 (no restart keys): fingerprint %s, the default's before R3.3b (R3.3a) fde0d33d98aa\n",
                v3_ok ? FilterFingerprint(v3).c_str() : "-");
    CHECK(v3_ok && v3.schema == 3 && FilterFingerprint(v3) == "fde0d33d98aa" && refused &&
              DefaultConfig().odom_restart_s == 10.0,
          "odom health: TEST-053 config schema 3 reads without the restart keys and fingerprints as before R3.3b (run "
          "logs replay); a restart key in it is refused; the default asks after 10 s");

    OdomHealthConfig hc;
    hc.min_info = 0.5;
    hc.scan_max_age_s = 0.5;
    hc.check_s = 5.0;
    hc.check_mps = 0.75;
    hc.out_rejects = 10;
    hc.readmit_s = 2.0;
    hc.restart_s = 10.0;
    hc.steady_s = 1.0;
    hc.steady_rate = 15.0 * Eskf::kDeg;
    hc.steady_accel = 1.5;
    ScanGeometry good_g, weak_g;
    good_g.info = {3.0, 10.0, 50.0};
    weak_g.info = {0.3, 0.4, 200.0};
    // A run at 10 Hz: odometry that disagrees with the IMU throughout (a lost LIO: never let
    // in), scans weak until weak_until, the vehicle turning (0.5 rad/s) until turn_until.
    // Returns the scan times at which restarts were asked.
    const auto run = [&](const OdomHealthConfig& c, double weak_until, double turn_until, double end,
                         bool lost = true) {
        OdomHealth h(c);
        std::vector<double> asked;
        for (int i = 0; i * 0.1 < end; ++i) {
            const double t = i * 0.1;
            for (int k = 0; k < 10; ++k) h.Imu(t < turn_until ? 0.5 : 0.05, t < turn_until ? 2.0 : 0.2, 0.01);
            if (h.Scan(t - 0.05, t < weak_until ? weak_g : good_g)) asked.push_back(t - 0.05);
            h.Sample(t, lost ? V3(0.4 * t, 0.0, 0.0) : V3(1.0, 2.0, 0.0));
        }
        return std::pair<std::vector<double>, OdomHealth>(asked, h);
    };
    const auto [a_lost, h_lost] = run(hc, 0.0, 0.0, 35.0);
    const auto [a_weak, h_weak] = run(hc, 12.0, 0.0, 35.0);
    const auto [a_turn, h_turn] = run(hc, 0.0, 20.0, 35.0);
    const auto [a_good, h_good] = run(hc, 0.0, 0.0, 35.0, false);
    OdomHealthConfig off = hc;
    off.restart_s = 0.0;
    const auto [a_off, h_off] = run(off, 0.0, 0.0, 35.0);
    const auto first = [](const std::vector<double>& v) { return v.empty() ? -1.0 : v.front(); };
    std::printf(
        "      lost from the start, scans good, steady: restarts asked at %.2f, %.2f, %.2f s (%zu);\n"
        "      scans weak to 12 s: first at %.2f s; turning to 20 s: first at %.2f s; odometry good (in): %zu; "
        "restart_s 0: %zu\n",
        first(a_lost), a_lost.size() > 1 ? a_lost[1] : -1.0, a_lost.size() > 2 ? a_lost[2] : -1.0, a_lost.size(),
        first(a_weak), first(a_turn), a_good.size(), a_off.size());
    CHECK(
        a_lost.size() == 3 && std::abs(a_lost[0] - 10.05) < 0.11 && std::abs(a_lost[1] - a_lost[0] - 10.0) < 0.11 &&
            std::abs(a_lost[2] - a_lost[1] - 10.0) < 0.11 && h_lost.restarts() == 3,
        "odom health: TEST-053 a LIO lost with the scans good and the vehicle steady: a restart asked after 10 s out, "
        "then every 10 s while it stays out");
    CHECK(std::abs(first(a_weak) - 21.95) < 0.11 && std::abs(first(a_turn) - 20.95) < 0.11 && a_good.empty() &&
              a_off.empty(),
          "odom health: TEST-053 no restart asked over weak scans (10 s of good ones first), in a turn (steady 1 s "
          "first), while the odometry is in, or with odom_restart_s 0");
}

// R3.5b: a VIO's health (gdn/odom_health.hpp): its status's SLAM features in place of a
// lidar scan's geometry; no restart asked.
// The default's fingerprint at schema 4 (R3.3b to R3.7d, main c2deb6a: mc_campaign
// --dump-config built from it).
static constexpr const char* kFingerprintR33b = "a48ef1cc6e9e";
static void TestVioHealth() {
    using V3 = Eigen::Vector3d;
    std::string err;
    // Config: schema 5 adds odom_min_slam; a schema 4 file (every run log of R3.3b to R3.7)
    // reads without it, fingerprints as it did, and doesn't check the features.
    std::vector<std::string> lines;
    {
        std::ifstream f(DataPath(kDefaultFilterConfig));
        for (std::string l; std::getline(f, l);)
            if (l.rfind("odom_min_slam:", 0) != 0 && l.rfind("odom_cross_", 0) != 0)  // and R3.6b's (schema 6)
                lines.push_back(l.rfind("schema:", 0) == 0 ? "schema: 4" : l);
    }
    const std::string tp = "/tmp/gdn_selftest_filter_v4.yaml";
    {
        std::ofstream f(tp);
        for (const auto& l : lines) f << l << "\n";
    }
    FilterConfig v4, bad;
    const bool v4_ok = LoadFilterConfig(tp, &v4, &err);
    if (!v4_ok) std::printf("      %s\n", err.c_str());
    { std::ofstream(tp + ".bad") << DumpFilterConfig(v4) << "odom_min_slam: 1\n"; }
    const bool refused = !LoadFilterConfig(tp + ".bad", &bad, &err) && err.find("needs schema 5") != std::string::npos;
    std::printf("      schema 4 (no odom_min_slam): fingerprint %s, the default's before R3.5b (R3.3b) %s\n",
                v4_ok ? FilterFingerprint(v4).c_str() : "-", kFingerprintR33b);
    CHECK(
        v4_ok && v4.schema == 4 && FilterFingerprint(v4) == kFingerprintR33b && refused &&
            DefaultConfig().odom_min_slam == 1,
        "odom health: TEST-061 config schema 4 reads without odom_min_slam and fingerprints as before R3.5b (run logs "
        "replay); odom_min_slam in it is refused; the default holds a VIO out with no SLAM features");

    OdomHealthConfig hc;
    hc.min_info = 0.5;
    hc.scan_max_age_s = 0.5;
    hc.check_s = 5.0;
    hc.check_mps = 0.75;
    hc.out_rejects = 10;
    hc.readmit_s = 2.0;
    hc.restart_s = 10.0;
    hc.steady_s = 1.0;
    hc.steady_rate = 15.0 * Eskf::kDeg;
    hc.steady_accel = 1.5;
    hc.min_slam = 1;
    const V3 c0(1.0, 2.0, 0.0);
    // 10 Hz, each status just before its pose (tools/vio_bridge.py), the vehicle steady.
    OdomHealth h(hc);
    double t_in = -1.0;
    for (int i = 0; i < 100; ++i) {
        h.Imu(0.01, 0.1, 0.1);
        h.Vio(i * 0.1, 30);
        if (h.Sample(i * 0.1, c0).readmitted) t_in = i * 0.1;
    }
    // No SLAM features: out at once; 2 s with some again: back in.
    h.Vio(10.0, 0);
    const OdomHealth::Verdict v0 = h.Sample(10.0, c0);
    double t_back = -1.0;
    for (int i = 101; i < 400 && t_back < 0; ++i) {
        h.Imu(0.01, 0.1, 0.1);
        h.Vio(i * 0.1, i < 150 ? 0 : 25);
        if (h.Sample(i * 0.1, c0).readmitted) t_back = i * 0.1;
    }
    // Statuses stop: out after 0.5 s.
    double t_stale = -1.0;
    for (int i = 0; i < 20 && t_stale < 0; ++i)
        if (h.Sample(t_back + 0.1 * (i + 1), c0).went_out) t_stale = 0.1 * (i + 1);
    const OdomWhy why_stale = h.why();
    // Out 30 s with no SLAM features, steady: no restart asked (a VIO starts only when still).
    OdomHealth hr(hc);
    for (int i = 0; i < 300; ++i) {
        hr.Imu(0.01, 0.1, 0.1);
        hr.Vio(i * 0.1, i < 50 ? 30 : 0);
        hr.Sample(i * 0.1, c0);
    }
    // odom_min_slam 0, or no status at all: the features aren't checked.
    OdomHealthConfig off = hc;
    off.min_slam = 0;
    OdomHealth h0(off), hn(hc);
    for (int i = 0; i < 100; ++i) {
        h0.Vio(i * 0.1, 0);
        h0.Sample(i * 0.1, c0);
        hn.Sample(i * 0.1, c0);
    }
    std::printf(
        "      in after %.1f s, no SLAM features out (%s, %.0f), back in %.1f s after they return, statuses stopped: "
        "out "
        "after %.1f s (%s); 25 s out: %d restarts; min 0: %s, no statuses: %s (slam %d)\n",
        t_in, OdomWhyName(v0.why), v0.value, t_back - 15.0, t_stale, OdomWhyName(why_stale), hr.restarts(),
        h0.in() ? "in" : "out", hn.in() ? "in" : "out", hn.slam());
    CHECK(std::abs(t_in - 5.0) < 0.05 && v0.went_out && !v0.use && v0.why == OdomWhy::kNoSlam &&
              std::abs(t_back - 17.0) < 0.15 && t_stale > 0.45 && t_stale < 0.75 && why_stale == OdomWhy::kNoVio,
          "odom health: TEST-061 a VIO is out at once with no SLAM features, back in 2 s after they return (and the "
          "IMU agrees); statuses stopping take it out after 0.5 s");
    CHECK(!hr.in() && hr.why() == OdomWhy::kNoSlam && hr.restarts() == 0 && h0.in() && hn.in() && hn.slam() == -1,
          "odom health: TEST-061 no restart asked for a VIO; odom_min_slam 0 or no status at all leaves the features "
          "unchecked");
}

static void TestOdomHealth() {
    using V3 = Eigen::Vector3d;
    std::string err;
    // --- Config: schema 3 adds the health keys; a schema 2 file (every run log of R3.2)
    // reads without them, fingerprints as it did, and NavCore then uses every sample.
    static const char* kHealthKeys[] = {"odom_min_info",          "odom_scan_max_age_s",   "odom_check_s",
                                        "odom_check_mps",         "odom_out_rejects",      "odom_readmit_s",
                                        "odom_restart_s",         "odom_restart_steady_s", "odom_restart_max_rate_dps",
                                        "odom_restart_max_accel", "odom_min_slam",         "odom_cross_mps",
                                        "odom_cross_speed_mps"};  // and R3.3b's, R3.5b's, R3.6b's
    std::vector<std::string> lines;
    {
        std::ifstream f(DataPath(kDefaultFilterConfig));
        for (std::string l; std::getline(f, l);) {
            bool health = false;
            for (const char* k : kHealthKeys) health = health || l.rfind(std::string(k) + ":", 0) == 0;
            if (!health) lines.push_back(l.rfind("schema:", 0) == 0 ? "schema: 2" : l);
        }
    }
    const std::string tp = "/tmp/gdn_selftest_filter_v2.yaml";
    {
        std::ofstream f(tp);
        for (const auto& l : lines) f << l << "\n";
    }
    FilterConfig v2, bad;
    const bool v2_ok = LoadFilterConfig(tp, &v2, &err);
    { std::ofstream(tp + ".bad") << DumpFilterConfig(v2) << "odom_min_info: 0.5\n"; }
    const bool refused = !LoadFilterConfig(tp + ".bad", &bad, &err) && err.find("needs schema 3") != std::string::npos;
    std::printf("      schema 2 (no health keys): fingerprint %s, the default's before R3.3 (R3.2) 9c9c7d3933ee\n",
                v2_ok ? FilterFingerprint(v2).c_str() : "-");
    CHECK(v2_ok && v2.schema == 2 && FilterFingerprint(v2) == "9c9c7d3933ee" && refused &&
              DefaultConfig().schema == 6 && DefaultConfig().odom_min_info == 0.5,
          "odom health: TEST-052 config schema 2 reads without the health keys and fingerprints as before R3.3 (run "
          "logs replay); a health key in it is refused; the default is schema 6");

    // --- The scan geometry (gdn/scan_geometry.hpp).
    std::mt19937_64 rng(52);
    const std::vector<Eigen::Vector3f> flat = PlaneScan(20.0, 30.0, 0.5, &rng);
    const ScanGeometry gf = MeasureScan(flat);
    // Flat ground plus walls facing north and east (a building's corner): all three directions held.
    std::vector<Eigen::Vector3f> box = flat;
    std::normal_distribution<double> nz(0.0, 0.02);
    for (int ia = 0; ia <= 80; ++ia)
        for (int iz = 0; iz <= 24; ++iz) {
            const double a = -20.0 + 0.5 * ia, z = -20.0 + 0.5 * iz;
            box.emplace_back(static_cast<float>(15.0 + nz(rng)), static_cast<float>(a), static_cast<float>(z));
            box.emplace_back(static_cast<float>(a), static_cast<float>(-12.0 + nz(rng)), static_cast<float>(z));
        }
    const ScanGeometry gb = MeasureScan(box);
    // Near returns (the sensor's own "no return" points) and NaNs don't count; the order doesn't matter.
    std::vector<Eigen::Vector3f> junk = box;
    for (int i = 0; i < 500; ++i) junk.emplace_back(0.1f, 0.1f, 0.1f);
    junk.emplace_back(std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f);
    std::shuffle(junk.begin(), junk.end(), rng);
    const ScanGeometry gj = MeasureScan(junk);
    const ScanGeometry g0 = MeasureScan({});
    std::printf(
        "      flat ground at 20 m: %u points, %u planes, info %.3f %.3f %.1f; with two walls: %u planes, info "
        "%.1f %.1f %.1f; shuffled with near points and a NaN: %u points\n",
        gf.points, gf.planes, gf.info[0], gf.info[1], gf.info[2], gb.planes, gb.info[0], gb.info[1], gb.info[2],
        gj.points);
    CHECK(gf.planes > 100 && gf.info[0] < 0.2 && gf.info[1] < 0.2 && std::abs(gf.info[2] - gf.planes) < 1.0 &&
              gb.info[0] > 10.0 && gj.points == gb.points && gj.planes == gb.planes && gj.info == gb.info &&
              g0.points == 0 && g0.info[2] == 0.0,
          "odom health: TEST-052 scan geometry: flat ground holds only the vertical (weakest ~0), a corner holds all "
          "three; near points and NaNs skipped, point order doesn't matter, an empty scan is all zero");

    // --- The health's decisions (gdn/odom_health.hpp), 10 Hz samples.
    OdomHealthConfig hc;
    hc.min_info = 0.5;
    hc.scan_max_age_s = 0.5;
    hc.check_s = 5.0;
    hc.check_mps = 0.75;
    hc.out_rejects = 10;
    hc.readmit_s = 2.0;
    ScanGeometry good_g, weak_g;
    good_g.info = {3.0, 10.0, 50.0};
    weak_g.info = {0.3, 0.4, 200.0};
    {
        OdomHealth h(hc);
        const V3 c0(1.0, 2.0, 0.0);
        double t_in = -1.0;
        for (int i = 0; i < 100; ++i) {
            h.Scan(i * 0.1 - 0.05, good_g);
            if (h.Sample(i * 0.1, c0).readmitted) t_in = i * 0.1;
        }
        // A weak scan: out at once.
        h.Scan(9.95, weak_g);
        const OdomHealth::Verdict vw = h.Sample(10.0, c0);
        // Good scans again: back in once the geometry has been good for 2 s.
        double t_back = -1.0;
        for (int i = 101; i < 200 && t_back < 0; ++i) {
            h.Scan(i * 0.1 - 0.05, good_g);
            if (h.Sample(i * 0.1, c0).readmitted) t_back = i * 0.1;
        }
        // Scans stop: out after 0.5 s.
        double t_stale = -1.0;
        for (int i = 0; i < 20 && t_stale < 0; ++i) {
            const OdomHealth::Verdict v = h.Sample(t_back + 0.1 * (i + 1), c0);
            if (v.went_out) t_stale = 0.1 * (i + 1);
        }
        std::printf(
            "      in after %.1f s (once the IMU check can judge), weak scan out (%s, %.2f), back in %.1f s later, "
            "scans stopped: out after %.1f s (%s)\n",
            t_in, OdomWhyName(vw.why), vw.value, t_back - 10.0, t_stale, OdomWhyName(h.why()));
        CHECK(std::abs(t_in - 5.0) < 0.05 && vw.went_out && !vw.use && vw.why == OdomWhy::kGeometry &&
                  std::abs(t_back - 12.0) < 0.15 && t_stale > 0.45 && t_stale < 0.75 && h.why() == OdomWhy::kNoScans,
              "odom health: TEST-052 out at the start, in once the IMU check can judge; a weak scan takes it out at "
              "once, 2 s of good scans let it back; scans stopping take it out after 0.5 s");
    }
    {
        // The IMU check decides only while out. No scans here (the geometry isn't checked).
        // In: a 0.3 m/s^2 slide against the IMU from 10 s doesn't take it out (GDN's own tilt
        // moves it the same way, TEST-052). Out (at the start): a LIO sliding until 15 s isn't
        // let in; the check passes from about 17.5 s, so in 2 s later.
        OdomHealth h(hc);
        double t_in = -1.0;
        bool went_out = false;
        for (int i = 0; i < 300; ++i) {
            const double t = i * 0.1;
            const V3 c = V3(0.5, 0.0, 0.0) + (t > 10.0 ? V3(0.3 * (t - 10.0), 0.0, 0.0) : V3::Zero());
            const OdomHealth::Verdict v = h.Sample(t, c);
            if (v.readmitted) t_in = t;
            went_out = went_out || v.went_out;
        }
        const double dis_in = h.disagree();
        OdomHealth s(hc);
        double s_in = -1.0;
        OdomWhy why_kept = OdomWhy::kNone;
        for (int i = 0; i < 300 && s_in < 0; ++i) {
            const double t = i * 0.1;
            const OdomHealth::Verdict v = s.Sample(t, V3(0.3 * std::min(t, 15.0), 0.0, 0.0));
            if (v.readmitted) s_in = t;
            if (i == 120) why_kept = v.why;
        }
        OdomHealth g(hc);
        int took_out = -1;
        for (int i = 0; i < 100; ++i) g.Sample(i * 0.1, V3::Zero());
        const bool in_before = g.in();
        for (int k = 1; k <= 15 && took_out < 0; ++k) {
            g.Sample(10.0 + 0.1 * k, V3::Zero());
            if (k == 3)
                g.Gated(false);  // one passing update resets the count
            else if (g.Gated(true))
                took_out = k;
        }
        std::printf(
            "      no scans: in at %.1f s; a 0.3 m/s^2 slide from 10 s: %s at 30 s (IMU %.2f m/s); sliding from the "
            "start to 15 s: in at %.1f s (at 12 s: %s); refused by the gate: out at the %dth in a row\n",
            t_in, h.in() && !went_out ? "still in" : "out", dis_in, s_in, OdomWhyName(why_kept), took_out - 3);
        CHECK(std::abs(t_in - 5.0) < 0.05 && !went_out && h.in() && dis_in > 0.75 && s_in > 19.0 && s_in < 20.5 &&
                  why_kept == OdomWhy::kImu && in_before && took_out == 13 && g.why() == OdomWhy::kRejects && !g.in(),
              "odom health: TEST-052 the IMU check decides only while out: a slide while in doesn't take it out, a LIO "
              "that slides while out isn't let in until it agrees for 2 s; 10 refusals in a row take it out");
    }

    // --- The velocity reset on re-admission (Eskf::OdomMode::kReset).
    {
        Eskf e(Cfg());
        for (int i = 0; i < 2000 && !e.aligned(); ++i) e.FeedStatic(V3(0.0, 0.0, -Eskf::kG), V3::Zero());
        e.TransferAlignYaw(0.0);
        for (int i = 0; i < 100; ++i) e.Propagate(V3(0.0, 0.0, -Eskf::kG), V3::Zero(), 0.01);
        // GDN thinks it's still; the odometry says 6 m/s forward (GDN drifted while it was out).
        const V3 z(6.0, 0.0, 0.0);
        Eskf a = e, b = e, h = e;
        const Eskf::UpdResult ra = a.ApplyOdom(z, V3::Zero(), V3::Zero());
        const Eskf::UpdResult rb = b.ApplyOdom(z, V3::Zero(), V3::Zero(), Eskf::OdomMode::kReset);
        const Eskf::UpdResult rh = h.ApplyOdom(z, V3::Zero(), V3::Zero(), Eskf::OdomMode::kHold);
        const Eskf::UpdateInfo uh = h.last_update();
        // The gain limit (clamp_dv, 0.5 m/s an update) spreads the pull over the next updates,
        // which pass the gate: the reset left the velocity's covariance wide.
        const double v_first = b.vel().x();
        int refused_after = 0;
        for (int i = 0; i < 20; ++i) {
            for (int j = 0; j < 10; ++j) b.Propagate(V3(0.0, 0.0, -Eskf::kG), V3::Zero(), 0.01);
            refused_after += b.ApplyOdom(z, V3::Zero(), V3::Zero()) != Eskf::UpdResult::kApplied;
        }
        // A reset with an innovation the gate passes changes nothing about the covariance first.
        Eskf c1 = e, c2 = e;
        c1.ApplyOdom(V3(0.3, 0.0, 0.0), V3::Zero(), V3::Zero());
        c2.ApplyOdom(V3(0.3, 0.0, 0.0), V3::Zero(), V3::Zero(), Eskf::OdomMode::kReset);
        std::printf(
            "      odometry 6 m/s, GDN still: applied normally %s; as the re-admission's first %s (GDN "
            "%.2f m/s, the gain limit), 2 s later %.2f m/s (%d refused, resets %d); held: logged (NIS %.0f), "
            "state unchanged\n",
            ra == Eskf::UpdResult::kApplied ? "applied" : "refused",
            rb == Eskf::UpdResult::kApplied ? "applied" : "refused", v_first, b.vel().x(), refused_after,
            b.odom_resets(), uh.nis);
        CHECK(ra == Eskf::UpdResult::kInnovGate && rb == Eskf::UpdResult::kApplied && v_first > 0.4 &&
                  b.vel().x() > 5.5 && refused_after == 0 && b.odom_resets() == 1 && rh != Eskf::UpdResult::kApplied &&
                  uh.reason == Eskf::Reason::kHeld && uh.dim == 3 && uh.nis > 16.3 && h.vel() == e.vel() &&
                  h.P() == e.P() && h.odom_held() == 1 && c1.vel() == c2.vel() && c1.P() == c2.P() &&
                  c2.odom_resets() == 0,
              "odom health: TEST-052 re-admission: an innovation the gate would refuse resets GDN's velocity to the "
              "odometry; one it passes is applied as usual; a held sample is logged and changes nothing");
    }

    // --- NavCore: a LIO that slides (0.25 m/s^2 for 30 s from 25 s, then right again),
    // odometry the only aiding in flight, as TEST-050's flight. Its scans go weak as it starts
    // (TEST-051: the geometry flagged every onset) and are good again from 35 s while it
    // still slides: the IMU check keeps it out until it's right again.
    const std::string mp = "/tmp/gdn_selftest_health_map.bin";
    WritePlaneMap(mp, 0.0, 500.0);
    MapDb map;
    map.Load(mp);
    Aiding aid = MakeAiding(false, false, false, true);
    aid.odom = true;
    const FilterConfig& on = DefaultConfig();  // odom_sigma_v 1.0, as flown
    FilterConfig old = on;
    old.schema = 2;  // R3.2: every sample used
    struct Counts : RecordingSink {
        std::map<Eskf::Reason, int> odom;
        std::vector<double> vel_err;
    };
    const OdomSlide slide{25.0, 55.0, 0.25};
    const auto weak_at_onset = [](double t) { return t >= 25.0 && t < 35.0 ? 0.3 : 4.0; };
    V3 p_t, v_t;
    double psi_t = 0.0;
    // Velocity error at the end of the slide: run to 55 s.
    Counts k_old, k_on;
    NavCore c_old(old, map, TrnModel::kAgl, &k_old, aid), c_on(on, map, TrnModel::kAgl, &k_on, aid);
    FeedOdomRun(&c_old, true, 1.2, V3::Zero(), 0.05, 0.0, false, &p_t, &v_t, &psi_t, 55.0, V3::Zero(), slide,
                weak_at_onset);
    FeedOdomRun(&c_on, true, 1.2, V3::Zero(), 0.05, 0.0, false, &p_t, &v_t, &psi_t, 55.0, V3::Zero(), slide,
                weak_at_onset);
    const double ve_old = (c_old.eskf().vel() - v_t).norm(), ve_on = (c_on.eskf().vel() - v_t).norm();
    const bool kept_by_imu = c_on.odom_health().why() == OdomWhy::kImu;
    // And on to 75 s: the odometry is right again from 55 s.
    Counts k_end;
    NavCore c_end(on, map, TrnModel::kAgl, &k_end, aid);
    FeedOdomRun(&c_end, true, 1.2, V3::Zero(), 0.05, 0.0, false, &p_t, &v_t, &psi_t, 75.0, V3::Zero(), slide,
                weak_at_onset);
    const double ve_end = (c_end.eskf().vel() - v_t).norm();
    int n_old_applied = 0, n_on_held = 0, n_out = 0, n_back = 0, applied_slide = 0;
    for (const auto& [seq, u] : k_old.updates)
        n_old_applied += u.sensor == Eskf::Sensor::kOdom && u.reason == Eskf::Reason::kApplied;
    for (const auto& [seq, u] : k_end.updates) {
        if (u.sensor != Eskf::Sensor::kOdom) continue;
        n_on_held += u.reason == Eskf::Reason::kHeld;
        const double t = k_end.states[seq][0] - 1.0;  // IMU time from 1 s
        applied_slide += t >= 25.2 && t < 55.0 && u.reason == Eskf::Reason::kApplied;
    }
    std::string out_text, back_text, restart_text;
    for (const std::string& ev : k_end.events) {
        if (ev.find("LIO restart asked") != std::string::npos && restart_text.empty()) restart_text = ev;
        if (ev.find("odometry out") != std::string::npos) {
            ++n_out;
            if (out_text.empty()) out_text = ev;
        }
        if (ev.find("odometry back in") != std::string::npos) {
            ++n_back;
            back_text = ev;
        }
    }
    std::printf(
        "      LIO sliding to 7.5 m/s off (scans weak 25 to 35 s): GDN without health %.2f m/s off (%d applied), with "
        "%.2f m/s off (%d applied in the slide, kept out by %s); right again from 55 s: %.2f m/s off at 75 s (%d "
        "held, out %d, in %d: '%s', then '%s')\n",
        ve_old, n_old_applied, ve_on, applied_slide, kept_by_imu ? "the IMU check" : "?", ve_end, n_on_held, n_out,
        n_back, out_text.c_str(), back_text.c_str());
    // R3.3b: out with good scans from 35 s (the IMU check keeps it out), steady (an 8.6
    // deg/s turn): a restart asked 10 s later.
    double t_restart = -1.0;
    if (!restart_text.empty()) t_restart = std::atof(restart_text.c_str() + restart_text.find("t=") + 2) - 1.0;
    std::printf("      R3.3b: %d LIO restarts asked; the first: '%s'\n", c_end.odom_restarts_asked(),
                restart_text.c_str());
    CHECK(c_end.odom_restarts_asked() >= 1 && t_restart >= 44.9 && t_restart < 46.0,
          "odom health: TEST-053 the LIO sliding on in good geometry, kept out by the IMU check: a restart asked "
          "once it's been out 10 s with good scans (from 35 s), steady");
    CHECK(ve_old > 5.0 && ve_on < 1.5 && ve_end < 0.3 && applied_slide == 0 && kept_by_imu && n_out >= 1 &&
              n_back >= 2 && out_text.find("weak geometry") != std::string::npos,
          "odom health: TEST-052 a LIO that slides: without health GDN follows it (TEST-051); with it the weak "
          "geometry takes it out, the IMU check keeps it out while it slides on in good geometry, and once right "
          "again it's let back in");

    // --- NavCore with a scan geometry that goes weak from 30 to 40 s.
    Counts k_geo;
    NavCore c_geo(on, map, TrnModel::kAgl, &k_geo, aid);
    FeedOdomRun(&c_geo, true, 1.2, V3::Zero(), 0.05, 0.0, false, &p_t, &v_t, &psi_t, 60.0, V3::Zero(), {},
                [](double t) { return t >= 30.0 && t < 40.0 ? 0.3 : 4.0; });
    // Held seconds by when.
    int held_weak = 0, applied_weak = 0, applied_after = 0;
    for (const auto& [seq, u] : k_geo.updates) {
        if (u.sensor != Eskf::Sensor::kOdom) continue;
        const double t = k_geo.states[seq][0] - 1.0;  // IMU time from 1 s
        if (t >= 30.2 && t < 40.0) (u.reason == Eskf::Reason::kHeld ? held_weak : applied_weak)++;
        if (t >= 42.5 && u.reason == Eskf::Reason::kApplied) ++applied_after;
    }
    bool geo_event = false;
    for (const std::string& ev : k_geo.events)
        geo_event = geo_event || ev.find("weak geometry (info 0.30)") != std::string::npos;
    std::printf("      scans weak 30 to 40 s: %d held and %d applied in it, %d applied from 42.5 s\n", held_weak,
                applied_weak, applied_after);
    CHECK(held_weak >= 95 && applied_weak == 0 && applied_after >= 170 && geo_event,
          "odom health: TEST-052 weak scan geometry holds the odometry out for as long as it lasts; 2 s of good "
          "scans let it back");

    TestLioRestart();
    TestVioHealth();
}

// TEST-062 (R3.6b): the cross-check between a LIO and a VIO (gdn/odom_cross.hpp), on its
// own and in NavCore with both as its odometries, and the profile and config that carry it.
static constexpr const char* kFingerprintR35b = "115b1eeea6a2";  // the default's before R3.6b (R3.5b)

// Both odometries at 10 Hz, the VIO 0.04 s after the LIO, decided by the cross-check alone:
// err(k, t) each one's velocity error along x (m/s, on a true 6 m/s), sign(k, t) its own
// sign, publishing(k, t). Returns, per sample, (t, k, cross, in).
struct CrossStep {
    double t;
    int k;
    bool cross, in;
};
static std::vector<CrossStep> PlayCross(const OdomCrossConfig& cc, const std::function<double(int, double)>& err,
                                        const std::function<bool(int, double)>& sign,
                                        const std::function<bool(int, double)>& publishing, double t_end) {
    OdomCross x(cc);
    bool in[2] = {true, true};
    std::vector<CrossStep> out;
    for (int i = 0; i * 0.1 < t_end; ++i)
        for (int k = 0; k < 2; ++k) {
            const double t = i * 0.1 + 0.04 * k;
            if (!publishing(k, t)) continue;
            const Eigen::Vector3d v(6.0 + err(k, t), 0.0, 0.0);
            const OdomCross::Verdict cv = x.Sample(k, t, v, v.norm(), sign(k, t), in[k]);
            if (cv.cross) in[k] = cv.in;
            out.push_back({t, k, cv.cross, in[k]});
        }
    return out;
}
// Whether k was in at its last sample before t, and whether the cross-check decided it.
static std::pair<bool, bool> CrossAt(const std::vector<CrossStep>& r, int k, double t) {
    std::pair<bool, bool> last{false, false};
    for (const CrossStep& s : r)
        if (s.k == k && s.t < t) last = {s.in, s.cross};
    return last;
}

// R3.6b: a flight as FeedOdomRun's (parked 8 s, then up to 6 m/s with two turns) with two
// odometries, NavCore's first a LIO (OdomTestSensor, scans at 10 Hz) and its second a VIO
// (a camera IMU forward and down, a status just before each pose), each in its own frame.
// lio_err / vio_err: each one's velocity error along its frame's x at t (m/s); lio_info:
// the scans' weakest direction; vio_slam: the VIO's SLAM features; vio_until: its poses
// and statuses stop then. Returns the true velocity at the end.
struct TwoOdom {
    std::function<double(double)> lio_err = [](double) { return 0.0; };
    std::function<double(double)> vio_err = [](double) { return 0.0; };
    std::function<double(double)> lio_info = [](double) { return 4.0; };
    std::function<int(double)> vio_slam = [](double) { return 30; };
    double vio_until = 1e9;
};
static VehicleSensor VioTestSensor() {  // the OAK-D Lite's IMU, as the x500's: forward, low, pitched 30 deg
    VehicleSensor s;
    s.id = "oakd_imu";
    s.kind = "imu";
    s.gdn_input = "odom";
    s.xyz[0] = 0.08;
    s.xyz[2] = -0.08;
    s.rpy_deg[1] = 30.0;
    return s;
}
static Eigen::Vector3d FeedTwoOdomRun(NavCore* c, const TwoOdom& o, double t_end) {
    using V3 = Eigen::Vector3d;
    using M3 = Eigen::Matrix3d;
    std::mt19937_64 rng(62), rng_odom(63);
    std::normal_distribution<double> n(0.0, 1.0), n_odom(0.0, 1.0);
    const FilterConfig& fc = DefaultConfig();
    const V3 m_ref(fc.eskf.mag_ref_north, fc.eskf.mag_ref_east, fc.eskf.mag_ref_down);
    M3 r_bs[2];
    V3 lever[2];
    OdomMountFrd(OdomTestSensor(), &r_bs[0], &lever[0]);
    OdomMountFrd(VioTestSensor(), &r_bs[1], &lever[1]);
    c->SetOdomMount(NavCore::kOdomFirst, r_bs[0], lever[0], "LIO");
    c->SetOdomMount(NavCore::kOdomSecond, r_bs[1], lever[1], "VIO");
    const M3 r_a[2] = {
        Eigen::AngleAxisd(1.2, V3::UnitZ()).toRotationMatrix() * Eigen::AngleAxisd(0.2, V3::UnitX()).toRotationMatrix(),
        Eigen::AngleAxisd(-0.7, V3::UnitZ()).toRotationMatrix()};  // each its own frame
    const double dt = 0.01, psi0 = 0.3;
    double psi = psi0, speed = 0.0;
    V3 p = V3::Zero(), walk[2] = {V3::Zero(), V3::Zero()};
    for (int i = 0; i * dt < t_end; ++i) {
        const double tt = i * dt;
        const double sdot = (tt >= 8.0 && tt < 11.0) ? 2.0 : 0.0;
        const double psidot = (tt >= 15.0 && tt < 25.0) ? 0.15 : (tt >= 35.0 && tt < 45.0) ? -0.15 : 0.0;
        const V3 dir(std::cos(psi), std::sin(psi), 0.0), side(-std::sin(psi), std::cos(psi), 0.0);
        const V3 a_n = sdot * dir + speed * psidot * side;
        const M3 r_wb = Eigen::AngleAxisd(psi, V3::UnitZ()).toRotationMatrix();
        const V3 f_b = r_wb.transpose() * (a_n - V3(0.0, 0.0, Eskf::kG));
        const V3 w_b(0.0, 0.0, psidot);
        speed += sdot * dt;
        psi += psidot * dt;
        p += speed * V3(std::cos(psi), std::sin(psi), 0.0) * dt;
        const std::uint64_t t_us = 1000000 + static_cast<std::uint64_t>(i) * 10000;
        c->Imu(t_us, f_b + 0.01 * V3(n(rng), n(rng), n(rng)), w_b + 1e-4 * V3(n(rng), n(rng), n(rng)), 10000);
        if (i % 10 == 5 && tt < 7.0) {
            const M3 r_mag = Eigen::AngleAxisd(psi + 0.0, V3::UnitZ()).toRotationMatrix();
            c->Mag(r_mag.transpose() * m_ref);
        }
        if (i % 10 == 1) {
            ScanGeometry g;
            g.points = 5000;
            g.planes = 100;
            g.info = {o.lio_info(tt), 20.0, 80.0};
            c->Scan(1.8e9 + tt, g);
        }
        const bool vio_on = tt < o.vio_until;
        if (vio_on && i % 10 == 7) c->Vio(1.8e9 + tt, o.vio_slam(tt));
        for (int k = 0; k < 2; ++k) {
            if (i % 10 != (k == 0 ? 3 : 7) || (k == 1 && !vio_on)) continue;
            const M3 r_wb2 = Eigen::AngleAxisd(psi, V3::UnitZ()).toRotationMatrix();
            walk[k] += 0.05 * 0.1 * V3(n_odom(rng_odom), n_odom(rng_odom), n_odom(rng_odom));
            walk[k] += 0.1 * (k == 0 ? o.lio_err(tt) : o.vio_err(tt)) * V3::UnitX();
            const V3 p_o = r_a[k].transpose() * (p + r_wb2 * lever[k]) + walk[k];
            const Eigen::Quaterniond q_o(r_a[k].transpose() * r_wb2 * r_bs[k]);
            c->Odom(k, 1.8e9 + tt, p_o, q_o);
        }
    }
    return speed * V3(std::cos(psi), std::sin(psi), 0.0);
}

static void TestOdomCross() {
    using V3 = Eigen::Vector3d;
    std::string err;
    // --- Config: schema 6 adds odom_cross_*; a schema 5 file (every run log of R3.5b to
    // R3.6a) reads without them, fingerprints as it did, and has no cross-check.
    std::vector<std::string> lines;
    {
        std::ifstream f(DataPath(kDefaultFilterConfig));
        for (std::string l; std::getline(f, l);)
            if (l.rfind("odom_cross_", 0) != 0) lines.push_back(l.rfind("schema:", 0) == 0 ? "schema: 5" : l);
    }
    const std::string tp = "/tmp/gdn_selftest_filter_v5.yaml";
    {
        std::ofstream f(tp);
        for (const auto& l : lines) f << l << "\n";
    }
    FilterConfig v5, bad;
    const bool v5_ok = LoadFilterConfig(tp, &v5, &err);
    if (!v5_ok) std::printf("      %s\n", err.c_str());
    { std::ofstream(tp + ".bad") << DumpFilterConfig(v5) << "odom_cross_mps: 1\n"; }
    const bool refused = !LoadFilterConfig(tp + ".bad", &bad, &err) && err.find("needs schema 6") != std::string::npos;
    std::printf("      schema 5 (no odom_cross_*): fingerprint %s, the default's before R3.6b (R3.5b) %s\n",
                v5_ok ? FilterFingerprint(v5).c_str() : "-", kFingerprintR35b);
    CHECK(v5_ok && v5.schema == 5 && FilterFingerprint(v5) == kFingerprintR35b && refused &&
              DefaultConfig().odom_cross_mps == 1.0 && DefaultConfig().odom_cross_speed_mps == 0.0,
          "odom cross: TEST-062 config schema 5 reads without odom_cross_* and fingerprints as before R3.6b (run logs "
          "replay); odom_cross_mps in it is refused; the default's limit is 1 m/s, its speed line the profile's");

    // --- Profile: odometry from a lidar and an imu (a LIO and a VIO); not from two others.
    VehicleProfile x500, two, bad_two;
    std::string text;
    {
        std::ifstream f(DataPath("config/vehicles/x500.yaml"));
        std::stringstream ss;
        ss << f.rdbuf();
        text = ss.str();
    }
    const auto with = [&text](const std::string& a, const std::string& b) {
        std::string t = text;
        const auto at = t.find(a);
        if (at != std::string::npos) t.replace(at, a.size(), b);
        return t;
    };
    const std::string t_two = with("sensor.oakd_imu.gdn_input: none", "sensor.oakd_imu.gdn_input: odom");
    const bool x_ok = ParseVehicleProfile(text, "x500", &x500, &err);
    const bool two_ok = ParseVehicleProfile(t_two, "two", &two, &err);
    const std::vector<const VehicleSensor*> os = OdomSensors(two);
    std::string err_bad;
    text = t_two;
    const bool bad_ok = ParseVehicleProfile(with("sensor.tfmini.gdn_input: none", "sensor.tfmini.gdn_input: odom"),
                                            "three", &bad_two, &err_bad);
    FilterConfig x500_fc = DefaultConfig();
    const bool fc_ok = x_ok && ApplyProfileFilter(x500, &x500_fc, &err);
    std::printf(
        "      x500 with its oakd_imu as odometry too: %s (%zu: %s then %s); with the tfmini too: %s; x500's "
        "speed line %.1f m/s\n",
        two_ok ? "read" : err.c_str(), os.size(), os.empty() ? "-" : os[0]->id.c_str(),
        os.size() < 2 ? "-" : os[1]->id.c_str(), bad_ok ? "read" : err_bad.c_str(), x500_fc.odom_cross_speed_mps);
    CHECK(x_ok && OdomSensors(x500).size() == 1 && two_ok && os.size() == 2 && os[0]->kind == "lidar" &&
              os[1]->kind == "imu" && OdomSensor(two) == os[0] && !bad_ok &&
              err_bad.find("more than one sensor") != std::string::npos && fc_ok &&
              x500_fc.odom_cross_speed_mps == 15.0,
          "odom cross: TEST-062 a profile's odometry from a lidar and an imu is a LIO (first) and a VIO (second); "
          "from three, refused; the x500 sets the speed line, 15 m/s");

    // --- The rule on its own.
    OdomCrossConfig cc;
    cc.limit_mps = 1.0;
    cc.speed_mps = 15.0;
    cc.fresh_s = 0.5;
    const auto none = [](int, double) { return false; };
    const auto always = [](int, double) { return true; };
    // Both right, 0.3 m/s apart: both in, the cross-check deciding once both publish.
    const auto agree = PlayCross(cc, [](int k, double) { return k == 0 ? 0.3 : 0.0; }, none, always, 10.0);
    bool all_in = true, all_cross = true;
    for (const CrossStep& st : agree) {
        all_in = all_in && st.in;
        if (st.t > 0.05) all_cross = all_cross && st.cross;
    }
    // The LIO lost from 5 s (40 m/s off: an impossible speed), the VIO right: the LIO out, the VIO in.
    const auto lost =
        PlayCross(cc, [](int k, double t) { return k == 0 && t >= 5.0 ? 40.0 : 0.0; }, none, always, 10.0);
    // The VIO sliding 3 m/s off from 5 s with no SLAM features (a sign), the LIO right: the VIO out.
    const auto slide = PlayCross(
        cc, [](int k, double t) { return k == 1 && t >= 5.0 && t < 8.0 ? 3.0 : 0.0; },
        [](int k, double t) { return k == 1 && t >= 5.0 && t < 8.0; }, always, 12.0);
    // No sign either side, 3 m/s apart from 5 to 8 s: both out; right again: both back by 9.5 s.
    const auto blind =
        PlayCross(cc, [](int k, double t) { return k == 1 && t >= 5.0 && t < 8.0 ? 3.0 : 0.0; }, none, always, 12.0);
    // Equal signs (both weak) and 3 m/s apart: both out.
    const auto weak =
        PlayCross(cc, [](int k, double t) { return k == 1 && t >= 5.0 ? 3.0 : 0.0; }, always, always, 10.0);
    // The LIO stops at 5 s: the VIO alone, the cross-check not deciding from 5.5 s.
    const auto alone =
        PlayCross(cc, [](int, double) { return 0.0; }, none, [](int k, double t) { return k == 1 || t < 5.0; }, 10.0);
    // And the speed line off: the lost LIO's sign as weak as the VIO's (none): both out.
    OdomCrossConfig nospeed = cc;
    nospeed.speed_mps = 0.0;
    const auto lost_ns =
        PlayCross(nospeed, [](int k, double t) { return k == 0 && t >= 5.0 ? 40.0 : 0.0; }, none, always, 10.0);
    const auto in_at = [](const std::vector<CrossStep>& r, int k, double t) { return CrossAt(r, k, t).first; };
    std::printf(
        "      agree: all in %d; lost LIO at 6 s: LIO %d VIO %d; VIO sliding with no SLAM at 6 s: LIO %d VIO %d, "
        "at 9.5 s VIO %d; 3 m/s apart, no signs, at 6 s: %d %d, at 9.5 s: %d %d; both weak: %d %d; LIO "
        "stopped, at 6 s: VIO cross %d; no speed line, lost LIO: %d %d\n",
        all_in, in_at(lost, 0, 6.0), in_at(lost, 1, 6.0), in_at(slide, 0, 6.0), in_at(slide, 1, 6.0),
        in_at(slide, 1, 9.5), in_at(blind, 0, 6.0), in_at(blind, 1, 6.0), in_at(blind, 0, 9.5), in_at(blind, 1, 9.5),
        in_at(weak, 0, 7.0), in_at(weak, 1, 7.0), CrossAt(alone, 1, 6.0).second, in_at(lost_ns, 0, 6.0),
        in_at(lost_ns, 1, 6.0));
    CHECK(all_in && all_cross && !in_at(lost, 0, 6.0) && in_at(lost, 1, 6.0) && !in_at(lost, 0, 10.0) &&
              in_at(slide, 0, 6.0) && !in_at(slide, 1, 6.0) && in_at(slide, 1, 9.5) && !in_at(blind, 0, 6.0) &&
              !in_at(blind, 1, 6.0) && in_at(blind, 0, 9.5) && in_at(blind, 1, 9.5) && !in_at(weak, 0, 7.0) &&
              !in_at(weak, 1, 7.0) && CrossAt(alone, 1, 4.9).second && !CrossAt(alone, 1, 6.0).second &&
              !in_at(lost_ns, 0, 6.0) && !in_at(lost_ns, 1, 6.0),
          "odom cross: TEST-062 within 1 m/s both in; past it the stronger sign goes (an impossible speed over no "
          "SLAM over none), both if equal; both back once within it again; one alone isn't decided here");

    // --- NavCore with both as its odometries, the only aiding in flight.
    const std::string mp = "/tmp/gdn_selftest_cross_map.bin";
    WritePlaneMap(mp, 0.0, 500.0);
    MapDb map;
    map.Load(mp);
    Aiding aid = MakeAiding(false, false, false, true);
    aid.odom = true;
    FilterConfig fc = DefaultConfig();
    fc.odom_cross_speed_mps = 15.0;  // the x500's
    FilterConfig own = fc;
    own.odom_cross_mps = 0.0;  // each by its own health
    struct Counts : RecordingSink {
        int applied[2] = {0, 0}, held[2] = {0, 0};
        int applied_in[2] = {0, 0};  // in the window asked
        double from = 0.0, to = 0.0;
        void Update(std::uint64_t seq, double t, const Eskf::UpdateInfo& u) override {
            RecordingSink::Update(seq, t, u);
            const int k = u.sensor == Eskf::Sensor::kOdom ? 0 : u.sensor == Eskf::Sensor::kOdom2 ? 1 : -1;
            if (k < 0) return;
            const double tt = t - 1.0;  // IMU time from 1 s
            if (u.reason == Eskf::Reason::kApplied) {
                ++applied[k];
                if (tt >= from && tt < to) ++applied_in[k];
            }
            held[k] += u.reason == Eskf::Reason::kHeld;
        }
    };
    // The first event with what in it at t >= from (s from the start: IMU time less 1 s).
    const auto first_event = [](const Counts& k, const std::string& what, double from = -1e9) {
        for (const std::string& ev : k.events) {
            const auto at = ev.find("t=");
            if (ev.find(what) != std::string::npos && at != std::string::npos &&
                std::atof(ev.c_str() + at + 2) - 1.0 >= from)
                return ev;
        }
        return std::string();
    };
    // The LIO lost from 30 s (40 m/s off), the VIO right: GDN stays on the VIO.
    TwoOdom lost_lio;
    lost_lio.lio_err = [](double t) { return t >= 30.0 ? 40.0 : 0.0; };
    Counts k_lost;
    k_lost.from = 30.5;
    k_lost.to = 60.0;
    NavCore c_lost(fc, map, TrnModel::kAgl, &k_lost, aid);
    const V3 v_lost = FeedTwoOdomRun(&c_lost, lost_lio, 60.0);
    const double ve_lost = (c_lost.eskf().vel() - v_lost).norm();
    const std::string ev_lost = first_event(k_lost, "LIO odometry out at");
    std::printf("      LIO lost from 30 s: GDN %.2f m/s off at 60 s, LIO applied %d after 30.5 s, VIO %d; '%s'\n",
                ve_lost, k_lost.applied_in[0], k_lost.applied_in[1], ev_lost.c_str());
    CHECK(c_lost.odom_two() && ve_lost < 0.5 && k_lost.applied_in[0] == 0 && k_lost.applied_in[1] >= 280 &&
              ev_lost.find("disagrees with the other odometry") != std::string::npos &&
              ev_lost.find("its sign impossible speed, the VIO's none") != std::string::npos,
          "odom cross: TEST-062 a LIO lost (40 m/s off) beside a right VIO: out for its impossible speed, GDN on the "
          "VIO alone (its updates as the second odometry)");
    // The VIO without SLAM features from 20 to 40 s but right, the LIO right: the cross-check
    // keeps it in; each by its own health, its health holds it out (TEST-062: 1119 good seconds).
    TwoOdom false_alarm;
    false_alarm.vio_slam = [](double t) { return t >= 20.0 && t < 40.0 ? 0 : 30; };
    Counts k_fa, k_fa_own;
    k_fa.from = k_fa_own.from = 20.5;
    k_fa.to = k_fa_own.to = 40.0;
    NavCore c_fa(fc, map, TrnModel::kAgl, &k_fa, aid), c_fa_own(own, map, TrnModel::kAgl, &k_fa_own, aid);
    FeedTwoOdomRun(&c_fa, false_alarm, 45.0);
    FeedTwoOdomRun(&c_fa_own, false_alarm, 45.0);
    std::printf(
        "      VIO without SLAM features 20 to 40 s but right: VIO applied in it %d cross-checked, %d by its "
        "own health\n",
        k_fa.applied_in[1], k_fa_own.applied_in[1]);
    CHECK(k_fa.applied_in[1] >= 190 && k_fa_own.applied_in[1] == 0 && k_fa.applied_in[0] >= 190,
          "odom cross: TEST-062 a right VIO with no SLAM features, agreeing with the LIO: kept in (its own health "
          "alone would hold it out)");
    // The VIO sliding 3 m/s off from 20 to 30 s with no SLAM features, the LIO right: the VIO out.
    TwoOdom slide_vio;
    slide_vio.vio_err = [](double t) { return t >= 20.0 && t < 30.0 ? 3.0 : 0.0; };
    slide_vio.vio_slam = [](double t) { return t >= 20.0 && t < 30.0 ? 0 : 30; };
    Counts k_sl;
    k_sl.from = 21.0;
    k_sl.to = 30.0;
    NavCore c_sl(fc, map, TrnModel::kAgl, &k_sl, aid);
    const V3 v_sl = FeedTwoOdomRun(&c_sl, slide_vio, 50.0);
    const double ve_sl = (c_sl.eskf().vel() - v_sl).norm();
    const std::string back_sl = first_event(k_sl, "VIO odometry back in", 25.0);
    std::printf(
        "      VIO sliding 3 m/s off 20 to 30 s with no SLAM: VIO applied in it %d, LIO %d; GDN %.2f m/s off "
        "at 50 s; '%s'\n",
        k_sl.applied_in[1], k_sl.applied_in[0], ve_sl, back_sl.c_str());
    const double t_back_sl = back_sl.empty() ? -1.0 : std::atof(back_sl.c_str() + back_sl.find("t=") + 2) - 1.0;
    CHECK(k_sl.applied_in[1] <= 3 && k_sl.applied_in[0] >= 85 && ve_sl < 0.5 && t_back_sl >= 30.0 && t_back_sl < 31.5 &&
              back_sl.find("agreeing with the other odometry") != std::string::npos,
          "odom cross: TEST-062 a VIO sliding with no SLAM features beside a right LIO: out, the LIO in; back in "
          "once they agree");
    // TEST-063 (Zurich run 1): the VIO out (sliding, no SLAM features) from 20 s; from 25 s
    // it is right but still without SLAM, and the LIO is lost (40 m/s off). The LIO's
    // impossible speed outranks the missing SLAM: the VIO back in on rank, not agreement.
    TwoOdom rank_vio;
    rank_vio.vio_err = [](double t) { return t >= 20.0 && t < 25.0 ? 3.0 : 0.0; };
    rank_vio.vio_slam = [](double t) { return t >= 20.0 && t < 40.0 ? 0 : 30; };
    rank_vio.lio_err = [](double t) { return t >= 25.0 ? 40.0 : 0.0; };
    Counts k_rk;
    k_rk.from = 27.0;
    k_rk.to = 40.0;
    NavCore c_rk(fc, map, TrnModel::kAgl, &k_rk, aid);
    FeedTwoOdomRun(&c_rk, rank_vio, 40.0);
    const std::string back_rk = first_event(k_rk, "VIO odometry back in", 24.0);
    std::printf("      VIO out 20 s, LIO lost from 25 s: VIO applied 27 to 40 s %d, LIO %d; '%s'\n", k_rk.applied_in[1],
                k_rk.applied_in[0], back_rk.c_str());
    CHECK(k_rk.applied_in[1] >= 125 && k_rk.applied_in[0] == 0 &&
              back_rk.find("the other's sign stronger") != std::string::npos &&
              back_rk.find("agreeing") == std::string::npos,
          "odom cross: TEST-063 a VIO held out, then the LIO lost with an impossible speed: the VIO back in on rank "
          "(its event says so, not 'agreeing')");
    // The VIO stopping at 40 s, the LIO right: alone, the LIO goes on by its own health.
    TwoOdom stop_vio;
    stop_vio.vio_until = 40.0;
    Counts k_st;
    k_st.from = 41.0;
    k_st.to = 60.0;
    NavCore c_st(fc, map, TrnModel::kAgl, &k_st, aid);
    FeedTwoOdomRun(&c_st, stop_vio, 60.0);
    std::printf("      VIO stopped at 40 s: LIO applied %d after 41 s, VIO's health '%s'\n", k_st.applied_in[0],
                OdomWhyName(c_st.odom_health(NavCore::kOdomSecond).why()));
    CHECK(k_st.applied_in[0] >= 185 && first_event(k_st, "LIO odometry out").empty(),
          "odom cross: TEST-062 with the VIO stopped the LIO goes on alone, by its own health");
}

int main() {
    using V3 = Eigen::Vector3d;
    try {
        TestFilterConfig();
    } catch (const std::exception& e) {
        std::printf("FAIL  config: TEST-028 threw: %s\n", e.what());
        g_fail++;
    }
    const std::string mp = "/tmp/gdn_selftest_map.bin";
    WritePlaneMap(mp, 0.2, 500.0);

    MapDb map;
    CHECK(map.Load(mp), "map_db: loads binary grid");
    const MapQuery q0 = map.Query(0.0, 0.0);
    CHECK(q0.ok && std::abs(q0.dn - 0.2) < 1e-3 && std::abs(q0.de) < 1e-6,
          "map_db: planar gradient exact");
    CHECK(std::abs(q0.h - 500.0) < 1e-3, "map_db: planar altitude exact");
    CHECK(!map.Query(1e6, 0.0).ok, "map_db: out-of-bounds rejected");

    // East scaling must use cos(latitude of THIS map), not a hard-coded site.
    {
        const std::string mp_e = "/tmp/gdn_selftest_map_east.bin";
        WritePlaneMap(mp_e, 0.0, 300.0, 0.1, 60.0, 10.0);   // 60 N: cos differs a lot from 46 N
        MapDb me;
        const bool ok = me.Load(mp_e);
        const MapQuery qe = me.Query(0.0, 1000.0);
        CHECK(ok && qe.ok && std::abs(qe.h - 400.0) < 0.05 && std::abs(qe.de - 0.1) < 1e-3,
              "map_db: east axis scaled by map latitude");
        // A truncated file must be rejected, not read as garbage.
        std::ifstream src(mp_e, std::ios::binary);
        std::vector<char> bytes((std::istreambuf_iterator<char>(src)), {});
        std::ofstream(mp_e, std::ios::binary).write(bytes.data(), static_cast<std::streamsize>(bytes.size() - 100));
        MapDb mt;
        CHECK(!mt.Load(mp_e), "map_db: truncated file rejected");
    }

    const V3 b_a(0.05, -0.03, 0.08), b_g(0.0004, -0.0002, 0.0003);
    const Eigen::Quaterniond q_true(
        Eigen::AngleAxisd(0.05, V3::UnitY()) * Eigen::AngleAxisd(-0.03, V3::UnitX()));
    const V3 a_static = q_true.conjugate() * V3(0, 0, -Eskf::kG) + b_a;
    Eskf eskf(Cfg());
    bool aligned = false;
    for (int i = 0; i < 700 && !aligned; ++i) aligned = eskf.FeedStatic(a_static, b_g);
    CHECK(aligned, "eskf: static alignment converges");
    CHECK((eskf.accel_bias() - b_a).norm() < 0.1, "eskf: accel bias recovered (attitude-coupled)");
    CHECK((eskf.gyro_bias() - b_g).norm() < 1e-4, "eskf: gyro bias recovered");
    const double att_err = 2.0 * std::acos(std::min(1.0, std::abs(
        (eskf.q() * q_true.conjugate()).w()))) / Eskf::kDeg;
    CHECK(att_err < 0.5, "eskf: attitude recovered");

    for (int i = 0; i < 600; ++i) eskf.Propagate(a_static, b_g, 0.01);
    CHECK(eskf.vel().norm() < 0.1 && eskf.pos().norm() < 1.0,
          "eskf: static propagation stays put");

    EskfConfig test_cfg = Cfg();
    test_cfg.r_trn = 1.0;
    Eskf nav(test_cfg);
    const V3 a0(0, 0, -Eskf::kG), w0 = V3::Zero();
    bool al = false;
    for (int i = 0; i < 700 && !al; ++i) al = nav.FeedStatic(a0, w0);
    nav.TransferAlignYaw(0.0);
    const double meas = 500.0 + 0.2 * 30.0;
    int applied = 0;
    for (int k = 0; k < 60; ++k) {
        nav.Propagate(a0, w0, 0.5);
        const MapQuery mq = map.Query(nav.pos().x(), nav.pos().y());
        if (nav.ApplyTrn(meas, mq) == Eskf::UpdResult::kApplied) applied++;
    }
    CHECK(applied > 40, "eskf: updates accepted on observable slope");
    CHECK(std::abs(nav.pos().x() - 30.0) < 5.0, "eskf: position converges along gradient");
    CHECK(std::abs(nav.pos().y()) < 5.0, "eskf: unobservable axis not pumped");

    // TEST-013: Barometer update (OI-002) - vertical observability
    EskfConfig baro_cfg = Cfg();
    baro_cfg.r_trn = 1.0;
    baro_cfg.r_baro = 1.0;
    baro_cfg.p0_baro_bias = 100.0;
    baro_cfg.gate_baro_sigma = 50.0;
    Eskf baro_test(baro_cfg);
    al = false;
    for (int i = 0; i < 700 && !al; ++i) al = baro_test.FeedStatic(a0, w0);
    baro_test.TransferAlignYaw(0.0);
    
    const double true_z = 500.0;
    const double true_baro_bias = 5.0;
    const double baro_meas = true_z + true_baro_bias;
    
    int baro_applied = 0;
    for (int k = 0; k < 100; ++k) {
        baro_test.Propagate(a0, w0, 0.1);
        if (baro_test.ApplyBaro(baro_meas) == Eskf::UpdResult::kApplied) baro_applied++;
    }
    
    // The baro measurement only observes the SUM (pos.z + baro_bias).
    // Without independent pos.z observation (e.g. GNSS init), the filter
    // splits the innovation based on relative uncertainties.
    const double sum_final = baro_test.pos().z() + baro_test.baro_bias();
    CHECK(baro_applied > 80, "eskf: baro updates accepted");
    CHECK(std::abs(sum_final - baro_meas) < 2.0, "eskf: baro observable (z + bias) converges");


    // TEST-014: Magnetometer observability (OI-003), two decoupled checks.
    {
        const Eigen::Vector3d m_ref(25.0, 0.0, 45.0);
        // Phase 1: yaw convergence, bias known zero, gateable 20-deg yaw error
        EskfConfig mc1 = Cfg();
        mc1.p0_mag_bias = 0.0;        // bias known: isolates yaw observability
        mc1.clamp_dtheta_deg = 5.0;   // unit-test convergence clamp
        mc1.mag_ref_north = 25.0; mc1.mag_ref_east = 0.0; mc1.mag_ref_down = 45.0; // Match test sim
        Eskf m1(mc1);
        al = false;
        for (int i = 0; i < 700 && !al; ++i) al = m1.FeedStatic(a0, w0);
        const Eigen::Quaterniond q_true(Eigen::AngleAxisd(20.0 * Eskf::kDeg, V3::UnitZ()));
        const Eigen::Matrix3d R_true = q_true.toRotationMatrix();
        int ap1 = 0;
        for (int k = 0; k < 300; ++k) {
            m1.Propagate(a0, w0, 0.1);
            if (m1.ApplyMag(R_true.transpose() * m_ref) == Eskf::UpdResult::kApplied) ap1++;
        }
        const double yaw_err = 2.0 * std::acos(std::min(1.0, std::abs(
            (m1.q() * q_true.conjugate()).w()))) / Eskf::kDeg;
        std::printf("  [DIAG] Phase 1 final yaw_err=%.2f deg, applied=%d, rejects=%d\n",
                    yaw_err, ap1, m1.rejects());
        CHECK(ap1 > 200, "eskf: mag updates accepted");
        CHECK(yaw_err < 5.0, "eskf: mag yaw converges");

        // Phase 2: hard-iron bias estimation.
        // Use a fresh filter with standard p0_mag_bias (100.0).
        // Keep truth_bias small (norm < 5.0) to avoid triggering clamp_dvm=5.0 on the first step.
        EskfConfig mc2 = Cfg();
        mc2.clamp_dtheta_deg = 15.0;
        mc2.mag_ref_north = 25.0; mc2.mag_ref_east = 0.0; mc2.mag_ref_down = 45.0; // Match test sim
        Eskf m2(mc2);
        al = false;
        for (int i = 0; i < 700 && !al; ++i) al = m2.FeedStatic(a0, w0);
        const Eigen::Vector3d truth_bias(2.0, -1.0, 1.0);
        const Eigen::Matrix3d R_m2 = Eigen::Matrix3d::Identity();
        int ap2 = 0;
        for (int k = 0; k < 300; ++k) {
            m2.Propagate(a0, w0, 0.1);
            if (m2.ApplyMag(R_m2.transpose() * m_ref + truth_bias) == Eskf::UpdResult::kApplied) ap2++;
        }
        std::printf("  [DIAG] Phase 2 mag_bias=(%.2f, %.2f, %.2f) truth=(2.00, -1.00, 1.00) applied=%d rejects=%d\n",
                    m2.mag_bias().x(), m2.mag_bias().y(), m2.mag_bias().z(), ap2, m2.rejects());
        CHECK((m2.mag_bias() - truth_bias).norm() < 1.0, "eskf: mag bias estimated");
    }

    // IMU hole: the filter believes it's level, the vehicle is really pitched 15 deg
    // (the attitude change during lost IMU samples). Without inflation the mag gate
    // rejects the large innovation forever; with InflateForGap the mag pulls it back.
    {
        const V3 m_ref(25.0, 0.0, 45.0);
        const Eigen::Quaterniond q_true(Eigen::AngleAxisd(15.0 * Eskf::kDeg, V3::UnitY()));
        const Eigen::Matrix3d R_true = q_true.toRotationMatrix();
        const V3 a_true = R_true.transpose() * V3(0.0, 0.0, -9.80665);
        auto run = [&](bool inflate, int* applied) {
            EskfConfig c = Cfg();
            c.mag_ref_north = 25.0;
            c.mag_ref_east = 0.0;
            c.mag_ref_down = 45.0;
            Eskf f(c);
            bool ok = false;
            for (int i = 0; i < 700 && !ok; ++i) ok = f.FeedStatic(V3(0.0, 0.0, -9.80665), V3::Zero());
            for (int k = 0; k < 60; ++k) {                 // settle the covariance, level and still
                f.Propagate(V3(0.0, 0.0, -9.80665), V3::Zero(), 0.1);
                f.ApplyMag(m_ref);
            }
            if (inflate) f.InflateForGap(30.0 * Eskf::kDeg, 1.0);
            *applied = 0;
            for (int k = 0; k < 100; ++k) {                 // 10 s at the true (pitched) attitude
                for (int j = 0; j < 10; ++j) f.Propagate(a_true, V3::Zero(), 0.01);
                if (f.ApplyMag(R_true.transpose() * m_ref) == Eskf::UpdResult::kApplied) (*applied)++;
            }
            return 2.0 * std::acos(std::min(1.0, std::abs((f.q() * q_true.conjugate()).w()))) / Eskf::kDeg;
        };
        int ap_no = 0, ap_yes = 0;
        const double e_no = run(false, &ap_no), e_yes = run(true, &ap_yes);
        std::printf("  [DIAG] IMU hole: no inflation err %.1f deg (mag applied %d); inflated err %.1f deg (applied %d)\n",
                    e_no, ap_no, e_yes, ap_yes);
        CHECK(e_no > 10.0, "eskf: imu hole without inflation stays wrong (test is meaningful)");
        CHECK(e_yes < 3.0 && ap_yes > 50, "eskf: imu hole inflation lets the mag recover attitude");
    }

        // TEST-015: ZUPT pins horizontal states while static
    {
        EskfConfig zc = Cfg();
        zc.mag_ref_north = 25.0; zc.mag_ref_east = 0.0; zc.mag_ref_down = 45.0;
        Eskf zt(zc);
        bool al = false;
        for (int i = 0; i < 700 && !al; ++i) al = zt.FeedStatic(a0, w0);
        CHECK(al, "eskf: TEST-015 static alignment");
        const Eigen::Vector3d a_bias = a0 + Eigen::Vector3d(0.05, 0.0, 0.0);
        int zap = 0;
        for (int k = 0; k < 300; ++k) {
            zt.Propagate(a_bias, w0, 0.1);
            if (k % 10 == 9 && zt.ApplyZupt() == Eskf::UpdResult::kApplied) zap++;
        }
        CHECK(zap > 20, "eskf: zupt updates applied");
        CHECK(zt.vel().norm() < 0.2, "eskf: zupt pins velocity");
        CHECK(zt.pos().head<2>().norm() < 1.0, "eskf: zupt pins horizontal position");
        Eskf zn(zc);
        al = false;
        for (int i = 0; i < 700 && !al; ++i) al = zn.FeedStatic(a0, w0);
        for (int k = 0; k < 300; ++k) zn.Propagate(a_bias, w0, 0.1);
        CHECK(zn.pos().head<2>().norm() > 5.0, "eskf: control drifts without zupt");
    }

    // R1.1: real altimeter model. AGL = (h0 - p_z) - h_map(n, e). Altitude error
    // now enters the measurement, so z and the baro bias are estimated with it.
    {
        const std::string mp_flat = "/tmp/gdn_selftest_map_flat.bin";
        WritePlaneMap(mp_flat, 0.0, 500.0);
        MapDb flat; flat.Load(mp_flat);
        EskfConfig fc = Cfg();
        fc.r_agl = 4.0;            // 2 m sensor noise; the flat map is exact
        Eskf a(fc);
        bool ok = false;
        for (int i = 0; i < 700 && !ok; ++i) ok = a.FeedStatic(a0, w0);
        a.TransferAlignYaw(0.0);
        // Without a datum the update must refuse to run.
        CHECK(a.ApplyAgl(500.0, flat.Query(0, 0)) != Eskf::UpdResult::kApplied,
              "eskf: agl refused without altitude datum");
        a.SetAltitudeDatum(1000.0);              // AMSL height of p_z = 0
        // The vehicle holds z = 0 (500 m above the flat map). The barometer then reads
        // 15 m off (NED +15 = reads 15 m too low), as after a pressure change. AGL must
        // hold the altitude while the filter learns the bias (REQ-NAV-010).
        const double z_true = 0.0, b_true = 15.0;
        const double agl_true = (1000.0 - z_true) - 500.0;
        int acc = 0;
        for (int k = 0; k < 400; ++k) {
            a.Propagate(a0, w0, 0.1);
            if (a.ApplyAgl(agl_true, flat.Query(a.pos().x(), a.pos().y())) == Eskf::UpdResult::kApplied) acc++;
            a.ApplyBaro(z_true + b_true);
        }
        CHECK(acc > 300, "eskf: agl updates accepted");
        CHECK(std::abs(a.pos().z() - z_true) < 1.0, "eskf: agl holds altitude against a 15 m baro bias");
        CHECK(std::abs(a.baro_bias() - b_true) < 1.5, "eskf: agl + baro estimate baro bias");

        // Warm start: the datum and baro bias are taken together at start-up, so a
        // 15 m bias doesn't need to be learned from AGL at all.
        Eskf w(Cfg());
        ok = false;
        for (int i = 0; i < 700 && !ok; ++i) ok = w.FeedStatic(a0, w0);
        w.TransferAlignYaw(0.0);
        w.SetAltitudeDatum(500.0 + 0.5);          // map height + AGL on the ground
        w.InitBaroBias(0.0 + b_true);             // baro reading on the ground
        CHECK(std::abs(w.baro_bias() - b_true) < 1e-9, "eskf: baro bias initialised at datum");
        w.SetAltitudeDatum(500.5, 2.0);
        w.InitBaroBias(b_true, 1.5);
        CHECK(std::abs(w.sigma_pos_z() - 2.0) < 1e-9 && std::abs(w.sigma_baro_bias() - 2.5) < 1e-9 &&
              w.p_mineig() > -1e-9, "eskf: datum and baro calibration set a consistent covariance");

        // Sign of the horizontal Jacobian: on a north slope, a vehicle that is really
        // 30 m north reads less AGL, and the update must move the estimate north.
        EskfConfig sc = Cfg();
        sc.r_agl = 1.0;
        Eskf g(sc);
        ok = false;
        for (int i = 0; i < 700 && !ok; ++i) ok = g.FeedStatic(a0, w0);
        g.TransferAlignYaw(0.0);
        g.SetAltitudeDatum(1000.0);
        const double agl_n30 = 1000.0 - (500.0 + 0.2 * 30.0);   // z = 0, 30 m north
        double first = 0.0, last = 0.0;
        for (int k = 0; k < 20; ++k) {
            g.Propagate(a0, w0, 0.1);
            double in = 0.0;
            g.ApplyAgl(agl_n30, map.Query(g.pos().x(), g.pos().y()), &in);
            if (k == 0) first = in;
            last = in;
        }
        CHECK(g.pos().x() > 1.0 && std::abs(last) < std::abs(first),
              "eskf: agl moves position along the gradient");
    }

    // TEST-018 (R1.2): on-ground detection from the IMU alone. Before R1.2 the node
    // ran ZUPT until GNSS speed passed 2 m/s, so without GNSS it never ran ZUPT, and
    // with GNSS it kept pinning velocity to zero for the first 2 m/s of the take-off roll.
    {
        std::mt19937 rng(18);
        std::normal_distribution<double> na(0.0, 0.15), nw(0.0, 0.002);
        const V3 ba_true(0.05, -0.03, 0.04), bg_true(0.002, -0.001, 0.0015);
        // Noisy IMU sample for a level vehicle: specific force -g plus body accel acc_b.
        auto imu = [&](const V3& acc_b, const V3& rate_b, V3& a, V3& w) {
            a = a0 + acc_b + ba_true + V3(na(rng), na(rng), na(rng));
            w = rate_b + bg_true + V3(nw(rng), nw(rng), nw(rng));
        };
        const double dt = 0.01;
        // Align on noisy data, then start the monitor from the aligned rest state.
        auto make = [&](Eskf& e, GroundMonitor& g) {
            V3 a, w; bool ok = false;
            for (int i = 0; i < 2000 && !ok; ++i) { imu(V3::Zero(), V3::Zero(), a, w); ok = e.FeedStatic(a, w); }
            g.Start(e.RestSpecificForce(), e.gyro_bias());
            return ok;
        };
        // (a) Parked for 60 s: ZUPT about every 0.1 s, never airborne. Heading is not
        // observable while parked, so ZUPT must leave it alone: with noisy accel samples
        // in the linearisation, a full-gain ZUPT random-walks yaw by degrees.
        auto heading = [](const Eskf& e) {
            const V3 f = e.q() * V3::UnitX(); return std::atan2(f.y(), f.x()); };
        {
            Eskf e(Cfg());
            GroundMonitor g(GCfg());
            CHECK(make(e, g), "ground: TEST-018 aligned on noisy IMU");
            int z = 0; V3 a, w;
            const double yaw0 = heading(e);
            for (int i = 0; i < 6000; ++i) {
                imu(V3::Zero(), V3::Zero(), a, w);
                e.Propagate(a, w, dt);
                if (g.Update(a, w, dt)) { e.ApplyZupt(); z++; }
            }
            CHECK(z > 500 && z < 620 && !g.airborne(), "ground: parked 60 s gives ~10 Hz ZUPT, no latch");
            const double dyaw = std::abs(std::remainder(heading(e) - yaw0, 2 * M_PI)) / Eskf::kDeg;
            std::printf("      heading change over 60 s of ZUPT: %.2f deg\n", dyaw);
            CHECK(dyaw < 0.5, "eskf: zupt leaves heading alone");
        }
        // (b) Hard take-off roll, 2 m/s^2: ZUPT stops within 0.05 s, latch within 0.6 s.
        // (c) Gentle roll, 0.5 m/s^2: ZUPT stops within 0.15 s, latch within 1.0 s.
        struct Roll { double acc, stop_s, latch_s; const char* name; };
        for (const Roll& r : {Roll{2.0, 0.05, 0.6, "ground: 2 m/s^2 roll stops ZUPT at once and latches"},
                              Roll{0.5, 0.15, 1.0, "ground: 0.5 m/s^2 roll stops ZUPT and latches"}}) {
            Eskf e(Cfg());
            GroundMonitor g(GCfg());
            make(e, g);
            V3 a, w; int late = 0;
            for (int i = 0; i < 1000; ++i) { imu(V3::Zero(), V3::Zero(), a, w); g.Update(a, w, dt); }
            const double t_on = 10.0;
            for (int i = 0; i < 300; ++i) {
                imu(V3(r.acc, 0, 0), V3::Zero(), a, w);
                if (g.Update(a, w, dt) && i * dt > r.stop_s) late++;
            }
            CHECK(late == 0 && g.airborne() && g.latch_time() > t_on && g.latch_time() < t_on + r.latch_s, r.name);
        }
        // (d) A 0.2 s bump (someone touches the vehicle) must not latch, and ZUPT resumes.
        {
            Eskf e(Cfg());
            GroundMonitor g(GCfg());
            make(e, g);
            V3 a, w; int after = 0;
            for (int i = 0; i < 500; ++i) { imu(V3::Zero(), V3::Zero(), a, w); g.Update(a, w, dt); }
            for (int i = 0; i < 20; ++i) { imu(V3(1.5, 0, 0), V3::Zero(), a, w); g.Update(a, w, dt); }
            for (int i = 0; i < 200; ++i) { imu(V3::Zero(), V3::Zero(), a, w); after += g.Update(a, w, dt); }
            CHECK(!g.airborne() && after > 10, "ground: short bump does not latch, ZUPT resumes");
        }
        // (e) Turning on the spot (0.1 rad/s, no acceleration) counts as motion.
        {
            Eskf e(Cfg());
            GroundMonitor g(GCfg());
            make(e, g);
            V3 a, w; int z = 0;
            for (int i = 0; i < 500; ++i) { imu(V3::Zero(), V3::Zero(), a, w); g.Update(a, w, dt); }
            for (int i = 0; i < 100; ++i) { imu(V3::Zero(), V3(0, 0, 0.1), a, w); if (g.Update(a, w, dt) && i > 5) z++; }
            CHECK(z == 0 && g.airborne(), "ground: turning on the spot stops ZUPT and latches");
        }
        // (f) End to end: 10 s parked, then 5 s at 2 m/s^2 (truth 10 m/s at the end).
        // With the IMU monitor the velocity comes out right. Control: the old rule
        // (ZUPT until GNSS speed > 2 m/s) holds velocity at zero for the first second.
        auto takeoff = [&](bool gnss_rule) {
            Eskf e(Cfg());
            GroundMonitor g(GCfg());
            make(e, g);
            V3 a, w;
            double v_true = 0.0, t_z = 0.0;
            for (int i = 0; i < 1500; ++i) {
                const double acc = i >= 1000 ? 2.0 : 0.0;
                imu(V3(acc, 0, 0), V3::Zero(), a, w);
                e.Propagate(a, w, dt);
                v_true += acc * dt;
                t_z += dt;
                if (gnss_rule) {
                    if (v_true <= 2.0 && t_z >= 0.1) {
                        e.ApplyZupt();
                        t_z = 0.0;
                    }
                } else if (g.Update(a, w, dt))
                    e.ApplyZupt();
            }
            return std::abs(e.vel().x() - v_true);
        };
        const double err_imu = takeoff(false), err_gnss = takeoff(true);
        std::printf("      take-off velocity error: IMU monitor %.2f m/s, GNSS-speed rule %.2f m/s\n",
                    err_imu, err_gnss);
        CHECK(err_imu < 0.3, "ground: take-off velocity right with IMU-driven ZUPT");
        CHECK(err_gnss > 0.5, "ground: control - GNSS-speed rule corrupts take-off velocity");
    }

    // TEST-019 (R1.5): consistency statistics against known distributions. Errors
    // drawn from the covariance the "filter" reports must give the chi-square values;
    // errors twice the reported sigma (overconfident by 2x) must be caught.
    {
        std::mt19937 rng(19);
        std::normal_distribution<double> n01(0.0, 1.0);
        Eigen::Matrix2d P; P << 25.0, 6.0, 6.0, 9.0;           // correlated, not round
        const Eigen::Matrix2d L = P.llt().matrixL();
        const double sig = std::sqrt(P.trace());
        ConsistencyStats ok, over;
        for (int i = 0; i < 200000; ++i) {
            const Eigen::Vector2d z(n01(rng), n01(rng));
            ok.AddPosition(L * z, P, sig);
            over.AddPosition(2.0 * L * z, P, sig);
            const double S = 4.0, in = std::sqrt(S) * n01(rng);
            ok.AddInnovation(in, S); over.AddInnovation(2.0 * in, S);
        }
        std::printf("      consistent: NEES mean %.3f median %.3f >9 %.2f%%, over 3 sigma %.3f%%, NIS mean %.3f >9 %.2f%%\n",
                    ok.nees_mean(), ok.nees_median(), ok.nees_over9_pct(), ok.over3sigma_pct(),
                    ok.nis_mean(), ok.nis_over9_pct());
        std::printf("      2x overconfident: NEES mean %.2f >9 %.1f%%, over 3 sigma %.2f%%, NIS mean %.2f\n",
                    over.nees_mean(), over.nees_over9_pct(), over.over3sigma_pct(), over.nis_mean());
        CHECK(std::abs(ok.nees_mean() - 2.0) < 0.03 && std::abs(ok.nees_median() - 1.386) < 0.03,
              "consistency: TEST-019 NEES matches chi-square(2)");
        CHECK(std::abs(ok.nees_over9_pct() - 1.11) < 0.1, "consistency: 1.1% outside the 3-sigma ellipse");
        CHECK(ok.over3sigma_pct() < 0.1, "consistency: published-sigma check passes REQ-INT-001 when consistent");
        CHECK(std::abs(ok.nis_mean() - 1.0) < 0.02 && std::abs(ok.nis_over9_pct() - 0.27) < 0.05,
              "consistency: NIS matches chi-square(1)");
        CHECK(over.nees_mean() > 7.5 && over.over3sigma_pct() > 1.0 && over.nis_mean() > 3.8,
              "consistency: 2x overconfidence fails NEES, NIS and REQ-INT-001");
        ConsistencyStats m; m.Merge(ok); m.Merge(over);
        CHECK(m.positions() == 400000 && std::abs(m.nees_mean() - 0.5 * (ok.nees_mean() + over.nees_mean())) < 1e-9,
              "consistency: merge pools samples");
        ConsistencyStats z; z.AddPosition(Eigen::Vector2d(1.0, 0.0), Eigen::Matrix2d::Zero(), 0.0);
        CHECK(z.nees_mean() > 1e9 && z.over3sigma_pct() == 100.0, "consistency: collapsed covariance flagged");
    }

    // TEST-020 (R1.3): a truth world map and an onboard map with different grid centres
    // must share one local frame. Same ground, centres 0.004 deg N and 0.003 deg E apart
    // (about 450 m and 230 m). Control: each map's own centre as origin gives the same
    // local coordinate two different places on Earth.
    {
        const std::string pw = "/tmp/gdn_selftest_geo_world.bin", pd = "/tmp/gdn_selftest_geo_db.bin";
        WriteGeoMap(pw, 45.9632, 7.6440);
        WriteGeoMap(pd, 45.96757, 7.64731);   // not a whole number of cells
        MapDb world, db, db_own;
        const bool ok = world.Load(pw) && db.Load(pd) && db_own.Load(pd);
        db.SetOrigin(world.lat_c(), world.lon_c());
        double worst = 0.0, worst_own = 0.0, worst_g = 0.0;
        for (int in = -1200; in <= 1200; in += 97)  // integer steps: R1.9 (no float loop counters)
            for (int ie = -900; ie <= 900; ie += 83) {
                const double n = in, e = ie;
                const MapQuery qw = world.Query(n, e), qd = db.Query(n, e), qo = db_own.Query(n, e);
                if (!(qw.ok && qd.ok && qo.ok)) continue;
                worst = std::max(worst, std::abs(qw.h - qd.h));
                worst_own = std::max(worst_own, std::abs(qw.h - qo.h));
                worst_g = std::max(worst_g, std::hypot(qw.dn - qd.dn, qw.de - qd.de));
            }
        std::printf("      same ground, different centres: max height mismatch %.2f m with a shared origin, "
                    "%.1f m with each map's own centre\n", worst, worst_own);
        CHECK(ok && worst < 2.0 && worst_g < 0.05, "map_db: TEST-020 shared origin puts two maps in one frame");
        CHECK(worst_own > 50.0, "map_db: control - own centres give the same coordinate different ground");
        CHECK(std::abs(db.grid_centre_lat() - 45.96757) < 1e-9 && std::abs(db.lat_c() - world.lat_c()) < 1e-12,
              "map_db: grid centre kept, origin moved");
    }

    // TEST-021 (R1.4): covariance consistency. Each check states what an honest filter
    // must do; each failed before the fix.
    {
        auto aligned = [&](Eskf& e) {
            bool ok = false;
            for (int i = 0; i < 700 && !ok; ++i) ok = e.FeedStatic(a0, w0);
            return ok;
        };
        // (a) Map gradient = slope of the surface the map actually returns (bilinear).
        // Central differences at the cell corner disagree with the interpolated height,
        // so the filter's H doesn't match its own prediction.
        {
            const std::string pg = "/tmp/gdn_selftest_geo_grad.bin";
            WriteGeoMap(pg, 45.9632, 7.6440);
            MapDb g; g.Load(pg);
            double worst = 0.0, scale = 0.0;
            for (int i = 8; i < 56; i += 3)
                for (int j = 8; j < 56; j += 3) {
                    const double n = g.NorthOf(i) + 0.37 * (g.NorthOf(i + 1) - g.NorthOf(i));
                    const double e = g.EastOf(j) + 0.61 * (g.EastOf(j + 1) - g.EastOf(j));
                    const MapQuery q = g.Query(n, e);
                    const double fdn = (g.Query(n + 0.05, e).h - g.Query(n - 0.05, e).h) / 0.1;
                    const double fde = (g.Query(n, e + 0.05).h - g.Query(n, e - 0.05).h) / 0.1;
                    worst = std::max(worst, std::hypot(q.dn - fdn, q.de - fde));
                    scale = std::max(scale, std::hypot(fdn, fde));
                }
            std::printf("      map gradient vs slope of the interpolated height: worst mismatch %.4f (slopes up to %.2f)\n",
                        worst, scale);
            CHECK(worst < 1e-3, "map_db: TEST-021 gradient matches the bilinear surface");
        }
        // (b) An update must not shrink the variance of a state whose correction it
        // throws away. ApplyTrn discards baro and mag-bias corrections; ApplyBaro
        // discards mag bias.
        {
            const std::string ps = "/tmp/gdn_selftest_map_slope.bin";
            WritePlaneMap(ps, 0.2, 500.0, 0.1);
            MapDb sm; sm.Load(ps);
            EskfConfig c = Cfg();
            c.r_agl = 4.0;
            Eskf e(c); aligned(e); e.TransferAlignYaw(0.0);
            e.SetAltitudeDatum(1000.0, 5.0); e.InitBaroBias(2.0, 1.5);
            for (int k = 0; k < 20; ++k) {        // AGL couples position, altitude and baro bias
                e.Propagate(a0, w0, 0.1);
                e.ApplyAgl(1000.0 - 500.0 + 1.0, sm.Query(e.pos().x(), e.pos().y()));
                e.ApplyBaro(2.0);
            }
            const Eskf::M19 P0 = e.P();
            e.ApplyTrn(500.0 + 3.0, sm.Query(e.pos().x(), e.pos().y()));
            const Eskf::M19 P1 = e.P();
            const double d_trn = std::abs(P1(15, 15) - P0(15, 15)) + (P1.block<3,3>(16,16) - P0.block<3,3>(16,16)).norm();
            e.ApplyBaro(2.5);
            const Eskf::M19 P2 = e.P();
            const double d_baro = (P2.block<3,3>(16,16) - P1.block<3,3>(16,16)).norm();
            std::printf("      variance change of uncorrected states: TRN on baro/mag bias %.2e, baro on mag bias %.2e\n",
                        d_trn, d_baro);
            CHECK(std::abs(P0(15, 0)) + std::abs(P0(15, 1)) > 1e-6, "eskf: (test is meaningful) baro bias correlated with position");
            CHECK(d_trn < 1e-12 && d_baro < 1e-12, "eskf: updates leave the variance of states they don't correct");
        }
        // (c) A clamped correction must leave a covariance that knows the rest of the
        // error. 5 m/s of velocity error, one ZUPT, 0.5 m/s velocity clamp.
        {
            Eskf e(Cfg());
            aligned(e);
            e.TransferAlignYaw(0.0);  // heading known: P_vel is just the inflation
            for (int k = 0; k < 50; ++k) e.Propagate(a0 + V3(1.0, 0, 0), w0, 0.1);   // 5 m/s of drift
            e.InflateForGap(0.0, 5.0);
            e.ApplyZupt();
            const double v = e.vel().norm(), sv = std::sqrt(e.P()(3, 3) + e.P()(4, 4) + e.P()(5, 5));
            std::printf("      after one clamped ZUPT: velocity error %.2f m/s, claimed sigma %.3f m/s (%.0f sigma)\n",
                        v, sv, v / sv);
            CHECK(v > 1.0, "eskf: (test is meaningful) the clamp left most of the error");
            CHECK(v < 3.0 * sv, "eskf: clamped update keeps the covariance honest");
        }
        // (d) Magnetometer, heading only (OI-012). A body-fixed disturbance on the
        // vertical axis (motor current on a multirotor) must not tilt the attitude. Level
        // and still; 60 s of clean field, then 6 uT on body z for 60 s. These run with the
        // pre-R1.6-hardware gyro-bias random walk (0.01 deg/s/sqrt(s)): the looser attitude
        // makes the 3-axis tilt large enough to show (2.5 deg; 0.12 deg at the TEST-024
        // default), and heading-only must hold even then.
        const double loose_bg = 0.01 * Eskf::kDeg;
        auto tilt_after = [&](bool heading_only) {
            EskfConfig c = Cfg();
            c.mag_ref_north = 21.5;
            c.mag_ref_east = 1.3;
            c.mag_ref_down = 42.3;
            c.q_gyro_bias_rw = loose_bg;
            Eskf e(c);
            aligned(e);
            e.TransferAlignYaw(0.0);
            const V3 m(21.5, 1.3, 42.3);
            for (int k = 0; k < 1200; ++k) {
                e.Propagate(a0, w0, 0.1);
                const V3 z = m + (k >= 600 ? V3(0, 0, 6.0) : V3::Zero());
                if (heading_only)
                    e.ApplyMagHeading(z);
                else
                    e.ApplyMag(z);
            }
            const V3 down_b = e.q().conjugate() * V3::UnitZ();       // body view of "down"
            return std::acos(std::clamp(down_b.z(), -1.0, 1.0)) / Eskf::kDeg;
        };
        int auto_false = -1;
        auto tilt_auto = [&]() {
            EskfConfig c = Cfg();
            c.mag_ref_north = 21.5;
            c.mag_ref_east = 1.3;
            c.mag_ref_down = 42.3;
            c.q_gyro_bias_rw = loose_bg;
            Eskf e(c);
            aligned(e);
            e.TransferAlignYaw(0.0);
            std::mt19937 rng(23);
            std::normal_distribution<double> nm(0.0, 2.0);
            const V3 m(21.5, 1.3, 42.3);
            for (int k = 0; k < 1200; ++k) {
                e.Propagate(a0, w0, 0.1);
                e.ApplyMagAuto(m + (k >= 600 ? V3(0, 0, 6.0) : V3::Zero()) + V3(nm(rng), nm(rng), nm(rng)));
                if (k == 599) auto_false = e.mag_heading_updates();   // switches on a clean field
            }
            const V3 down_b = e.q().conjugate() * V3::UnitZ();
            std::printf("      auto: %d 3-axis and %d heading-only updates\n", e.mag_full_updates(), e.mag_heading_updates());
            return std::acos(std::clamp(down_b.z(), -1.0, 1.0)) / Eskf::kDeg;
        };
        const double tilt_full = tilt_after(false), tilt_head = tilt_after(true), tilt_au = tilt_auto();
        std::printf("      tilt after a 6 uT vertical disturbance: 3-axis %.2f deg, heading-only %.2f deg\n",
                    tilt_full, tilt_head);
        CHECK(tilt_full > 1.0, "eskf: (control) 3-axis mag update tilts the attitude");
        CHECK(tilt_head < 0.2, "eskf: heading-only mag leaves the tilt alone");
        // Auto needs about 1 s of averaging to see a 6 uT step (the per-sample noise is
        // 2 uT), and the 3-axis updates in that window tilt the attitude. So it cuts the
        // disturbance tilt rather than removing it: the check asks for at least 30% less
        // than 3-axis, and no switching on a clean field.
        std::printf("      auto (3-axis while the field looks clean): tilt %.2f deg, %d switches on the clean field\n",
                    tilt_au, auto_false);
        CHECK(tilt_au < 0.7 * tilt_full && auto_false == 0,
              "eskf: auto mag cuts disturbance tilt, keeps 3-axis on a clean field");
        // (e) Heading-only still finds heading: 10 deg initial error, a calibrated compass
        // (0.3 uT residual hard iron, unknown to the filter), turning 360 deg in 60 s,
        // 2 uT noise. Heading-only fusion assumes calibration (see ApplyMagHeading).
        {
            EskfConfig c = Cfg();
            c.mag_ref_north = 21.5;
            c.mag_ref_east = 1.3;
            c.mag_ref_down = 42.3;
            Eskf e(c); aligned(e); e.TransferAlignYaw(10.0 * Eskf::kDeg);
            std::mt19937 rng(21); std::normal_distribution<double> nm(0.0, 2.0);
            const double rate = 2.0 * M_PI / 60.0;
            const V3 m(21.5, 1.3, 42.3), b(0.2, -0.2, 0.1);
            double err = 0.0;
            for (int k = 0; k < 1200; ++k) {
                e.Propagate(a0, V3(0, 0, rate), 0.1);
                const double psi = rate * 0.1 * (k + 1);
                const Eigen::Matrix3d Rz = Eigen::AngleAxisd(psi, V3::UnitZ()).toRotationMatrix();
                e.ApplyMagHeading(Rz.transpose() * m + b + V3(nm(rng), nm(rng), nm(rng)));
                const V3 f = e.q() * V3::UnitX();
                err = std::abs(std::remainder(std::atan2(f.y(), f.x()) - psi, 2 * M_PI)) / Eskf::kDeg;
            }
            std::printf("      heading-only, turning, calibrated compass: final heading error %.2f deg\n", err);
            CHECK(err < 2.0, "eskf: heading-only mag converges heading");
        }
        // (f) Heading only sees the field's direction, never its strength, so it can't
        // estimate the hard-iron bias: a bias as large as the field "explains" any
        // reading. Zero true bias, straight then turning, 120 s: the bias estimate must
        // stay put and the heading must stay honest.
        {
            EskfConfig c = Cfg();
            c.mag_ref_north = 21.5;
            c.mag_ref_east = 1.3;
            c.mag_ref_down = 42.3;
            Eskf e(c); aligned(e); e.TransferAlignYaw(0.0);
            std::mt19937 rng(22); std::normal_distribution<double> nm(0.0, 2.0);
            const V3 m(21.5, 1.3, 42.3);
            double psi = 0.0, worst_z = 0.0;
            for (int k = 0; k < 1200; ++k) {
                const double rate = (k > 600 && k < 900) ? 0.1 : 0.0;
                e.Propagate(a0, V3(0, 0, rate), 0.1);
                psi += rate * 0.1;
                const Eigen::Matrix3d Rz = Eigen::AngleAxisd(psi, V3::UnitZ()).toRotationMatrix();
                e.ApplyMagHeading(Rz.transpose() * m + V3(nm(rng), nm(rng), nm(rng)));
                const V3 f = e.q() * V3::UnitX();
                const double err = std::remainder(std::atan2(f.y(), f.x()) - psi, 2 * M_PI);
                worst_z = std::max(worst_z, std::abs(err) / std::sqrt(e.P()(8, 8)));
            }
            std::printf("      heading-only, no bias: mag bias estimate |b| = %.2f uT, worst heading error %.1f sigma\n",
                        e.mag_bias().norm(), worst_z);
            CHECK(e.mag_bias().norm() < 0.5 && worst_z < 4.0, "eskf: heading-only mag doesn't invent a hard-iron bias");
        }
    }

    // TEST-022 (R1.6): the simulated IMU. Before R1.6 the Monte Carlo added one constant
    // offset per flight to a recorded IMU, so its error had no white noise or drift of
    // its own and no stated source. The placeholder model must produce the statistics it
    // claims, because the Allan fit of the real IMUs will be checked the same way.
    {
        using V3 = Eigen::Vector3d;
        // (a) White noise density, placeholder, 100 Hz, 200 s.
        {
            const ImuNoiseModel m = ImuPlaceholder();
            ImuErrorSim sim(m, 1);
            sim.SetTurnOn(V3::Zero(), V3::Zero());
            const double dt = 0.01; const int n = 20000;
            V3 sa = V3::Zero(), sa2 = V3::Zero(), sg = V3::Zero(), sg2 = V3::Zero();
            for (int k = 0; k < n; ++k) {
                V3 a = V3::Zero(), w = V3::Zero();
                sim.Corrupt(&a, &w, dt);
                sa += a; sa2 += a.cwiseAbs2(); sg += w; sg2 += w.cwiseAbs2();
            }
            double worst = 0.0;
            for (int i = 0; i < 3; ++i) {
                const double na = std::sqrt((sa2[i] - sa[i] * sa[i] / n) / (n - 1) * dt);
                const double ng = std::sqrt((sg2[i] - sg[i] * sg[i] / n) / (n - 1) * dt);
                worst = std::max({worst, std::abs(na / m.accel_noise_density[i] - 1.0),
                                  std::abs(ng / m.gyro_noise_density[i] - 1.0)});
            }
            std::printf("      white noise density, worst axis off by %.1f%%\n", 100.0 * worst);
            CHECK(worst < 0.03, "imu: TEST-022 white noise density matches the model");
        }
        // (b) Bias drift: spread of the drift after 600 s over 300 power-ups against the
        // Gauss-Markov variance K^2 tau/2 (1 - exp(-2T/tau)).
        ImuNoiseModel sens;
        std::string err;
        const bool loaded = LoadImuModel(DataPath("config/imu/sensitivity_bias_drift.yaml"), &sens, &err);
        if (!loaded) std::printf("      %s\n", err.c_str());
        CHECK(loaded, "imu: TEST-022 sensitivity model file loads");
        if (loaded) {
            const double T = 600.0, dt = 0.1;
            double va = 0.0, vg = 0.0; int nn = 0;
            for (int r = 0; r < 300; ++r) {
                ImuErrorSim sim(sens, 100 + r);
                sim.SetTurnOn(V3::Zero(), V3::Zero());
                for (int k = 0; k < static_cast<int>(T / dt); ++k) {
                    V3 a = V3::Zero(), w = V3::Zero(); sim.Corrupt(&a, &w, dt);
                }
                va += sim.accel_bias().squaredNorm(); vg += sim.gyro_bias().squaredNorm(); nn += 3;
            }
            auto gm = [&](double K, double tau) { return K * K * tau / 2.0 * (1.0 - std::exp(-2.0 * T / tau)); };
            const double ra = std::sqrt(va / nn / gm(sens.accel_bias_rw, sens.accel_bias_tau));
            const double rg = std::sqrt(vg / nn / gm(sens.gyro_bias_rw, sens.gyro_bias_tau));
            std::printf("      drift after %.0f s: accel %.2f x model, gyro %.2f x model\n", T, ra, rg);
            CHECK(std::abs(ra - 1.0) < 0.08 && std::abs(rg - 1.0) < 0.08, "imu: TEST-022 bias drift matches Gauss-Markov");
        }
        // (c) Turn-on bias spread over 3000 power-ups.
        {
            const ImuNoiseModel m = ImuPlaceholder();
            double sa = 0.0, sg = 0.0; const int n = 3000;
            for (int r = 0; r < n; ++r) {
                ImuErrorSim sim(m, 5000 + r);
                sa += sim.accel_bias().squaredNorm(); sg += sim.gyro_bias().squaredNorm();
            }
            const double ra = std::sqrt(sa / (3 * n)) / m.accel_turn_on_sigma;
            const double rg = std::sqrt(sg / (3 * n)) / m.gyro_turn_on_sigma;
            CHECK(std::abs(ra - 1.0) < 0.05 && std::abs(rg - 1.0) < 0.05, "imu: TEST-022 turn-on bias spread matches");
        }
        // (d) The placeholder file says what ImuPlaceholder() says; a missing or misspelt
        // key is an error, not a zero.
        {
            ImuNoiseModel f;
            const bool ok = LoadImuModel(DataPath("config/imu/placeholder_px4_default.yaml"), &f, &err);
            const ImuNoiseModel b = ImuPlaceholder();
            auto rel = [](double x, double y) { return std::abs(x - y) <= 1e-4 * std::max(std::abs(y), 1e-12); };
            bool same = ok && f.name == b.name && rel(f.accel_turn_on_sigma, b.accel_turn_on_sigma) &&
                        rel(f.gyro_turn_on_sigma, b.gyro_turn_on_sigma) && f.accel_bias_rw == b.accel_bias_rw &&
                        f.gyro_bias_rw == b.gyro_bias_rw;
            for (int i = 0; i < 3; ++i)
                same = same && rel(f.accel_noise_density[i], b.accel_noise_density[i]) &&
                       rel(f.gyro_noise_density[i], b.gyro_noise_density[i]);
            CHECK(same, "imu: TEST-022 placeholder file matches ImuPlaceholder()");
            const std::string bad = "/tmp/gdn_imu_bad.yaml";
            { std::ofstream o(bad); o << "name: x\naccel_noise_density: 1e-4\ngyro_noise_density: 1e-5\n"
                                         "accel_bias_rw: 0\naccel_bias_tau: 300\ngyro_bias_rw: 0\n"
                                         "accel_turn_on_sigma: 0\ngyro_turn_on_sigma: 0\n"; }
            const bool missing = !LoadImuModel(bad, &f, &err);
            { std::ofstream o(bad, std::ios::app); o << "gyro_bias_tau: 1000\ngyro_bias_rw_typo: 1\n"; }
            const bool unknown = !LoadImuModel(bad, &f, &err);
            std::remove(bad.c_str());
            CHECK(missing && unknown, "imu: TEST-022 model file rejects missing and unknown keys");
        }
        // (e) Allan deviation of a simulated 2 h static log (100 Hz) against the model's
        // curve at 1 s, 10 s, 100 s and 600 s: the check tools/allan_fit.py relies on.
        if (loaded) {
            ImuErrorSim sim(sens, 77);
            sim.SetTurnOn(V3::Zero(), V3::Zero());
            const double dt = 0.01; const int n = 720000;
            std::vector<double> cg(n + 1, 0.0), ca(n + 1, 0.0);   // cumulative sums, x axis
            for (int k = 0; k < n; ++k) {
                V3 a = V3::Zero(), w = V3::Zero(); sim.Corrupt(&a, &w, dt);
                ca[k + 1] = ca[k] + a.x(); cg[k + 1] = cg[k] + w.x();
            }
            auto adev = [&](const std::vector<double>& c, int mm) {   // overlapping
                double s = 0.0; int cnt = 0;
                for (int k = 0; k + 2 * mm <= n; ++k) {
                    const double d = (c[k + 2 * mm] - 2.0 * c[k + mm] + c[k]) / mm;
                    s += d * d; ++cnt;
                }
                return std::sqrt(s / (2.0 * cnt));
            };
            double worst = 0.0;
            for (const int mm : {100, 1000, 10000, 60000}) {
                const double t = mm * dt;
                const double ea = ImuNoiseModel::Adev(sens.accel_noise_density.x(), sens.accel_bias_rw, sens.accel_bias_tau, t);
                const double eg = ImuNoiseModel::Adev(sens.gyro_noise_density.x(), sens.gyro_bias_rw, sens.gyro_bias_tau, t);
                const double fa = adev(ca, mm) / ea, fg = adev(cg, mm) / eg;
                std::printf("      Allan deviation at %5.0f s: accel %.2f x model, gyro %.2f x model\n", t, fa, fg);
                // One 2 h log: few independent clusters at long t, so the tolerance widens.
                const double tol = t < 50 ? 0.10 : 0.45;
                worst = std::max(worst, std::max(std::abs(fa - 1.0), std::abs(fg - 1.0)) / tol);
            }
            CHECK(worst < 1.0, "imu: TEST-022 Allan deviation of a simulated log matches the model");
        }
    }

    // TEST-023 (R1.7): GNSS loss with a covariance handover, and a stated start error.
    // The requirements score "time since GNSS was lost, starting from a converged
    // filter that keeps the covariance it had" (docs/requirements.md). So the filter
    // must fuse GNSS honestly while it has it, and its covariance at the moment of loss
    // must still describe its error afterwards. Before R1.7 the core had no GNSS update
    // and no way to start away from the truth with a stated uncertainty.
    {
        using V3 = Eigen::Vector3d;
        const V3 a0(0, 0, -Eskf::kG);
        auto aligned = [&]() {
            Eskf e(Cfg());
            for (int k = 0; k < 600 && !e.aligned(); ++k) e.FeedStatic(a0, V3::Zero());
            e.TransferAlignYaw(0.0);
            return e;
        };
        // 100 flights at rest with a perfect IMU: 30 s of 5 Hz GNSS (1.5 m, 0.1 m/s),
        // then 30 s without. Truth is the origin, so the filter's position is its error.
        const int runs = 100;
        const double sp = 1.5, sv = 0.1;
        std::mt19937_64 rng(0x523137);
        std::normal_distribution<double> n01(0, 1);
        double nees_on = 0, nees_off = 0, sig_on = 0, sig_off = 0;
        bool biases_untouched = true;
        for (int r = 0; r < runs; ++r) {
            Eskf e = aligned();
            const double bb0 = e.baro_bias();
            for (int k = 1; k <= 600; ++k) {                  // 60 s at 10 Hz
                e.Propagate(a0, V3::Zero(), 0.1);
                if (k <= 300 && k % 2 == 0)
                    e.ApplyGnss(Eigen::Vector2d(sp * n01(rng), sp * n01(rng)),
                                Eigen::Vector2d(sv * n01(rng), sv * n01(rng)), sp, sv);
                if (k == 300 || k == 600) {
                    const Eigen::Vector2d ev = e.pos().head<2>();
                    const double nees = ev.dot(e.P_horiz().ldlt().solve(ev));
                    (k == 300 ? nees_on : nees_off) += nees / runs;
                    (k == 300 ? sig_on : sig_off) += e.sigma_pos() / runs;
                }
            }
            biases_untouched = biases_untouched && e.baro_bias() == bb0 && e.mag_bias().norm() == 0.0;
        }
        std::printf("      GNSS on 30 s: NEES mean %.2f (honest: 2), sigma %.2f m | 30 s after loss: NEES mean %.2f, sigma %.2f m\n",
                    nees_on, sig_on, nees_off, sig_off);
        // NEES of 100 independent 2-D errors: mean 2, standard error 0.2.
        CHECK(std::abs(nees_on - 2.0) < 0.6 && sig_on < 1.5,
              "eskf: TEST-023 GNSS update converges and is honest (NEES ~2)");
        // After the loss: the filter starts from the converged covariance (no reset), it
        // grows, and it must not be overconfident (REQ-INT-001 is one-sided). At rest with
        // a perfect IMU the true error hardly grows (tilt and accel bias cancel when
        // nothing accelerates), so NEES falls well below 2 here; the MC with the IMU model
        // is where honesty after the loss is measured (TEST-023 report).
        CHECK(sig_on < 1.5 && sig_off > sig_on && nees_off < 2.6,
              "eskf: TEST-023 covariance handed over at GNSS loss grows and is not overconfident");
        CHECK(biases_untouched, "eskf: TEST-023 GNSS update leaves the baro and mag biases alone");

        // Start error: the filter is told where it is (wrongly) and how sure it is.
        Eskf e = aligned();
        const Eigen::MatrixXd P0 = e.P();
        e.SetHorizontalPosition(Eigen::Vector2d(300.0, -400.0), 500.0);
        double cross = 0.0;
        for (int i = 0; i < 2; ++i)
            for (int k = 0; k < P0.rows(); ++k)
                if (k != i) cross = std::max(cross, std::abs(e.P()(i, k)));
        const double rest = (e.P().bottomRightCorner(17, 17) - P0.bottomRightCorner(17, 17)).norm();
        std::printf("      start error: pos (%.0f, %.0f), sigma %.0f/%.0f m, largest cross term %.3g, other states moved %.3g\n",
                    e.pos().x(), e.pos().y(), std::sqrt(e.P()(0, 0)), std::sqrt(e.P()(1, 1)), cross, rest);
        CHECK(std::abs(e.pos().x() - 300.0) < 1e-9 && std::abs(e.pos().y() + 400.0) < 1e-9 &&
              std::abs(e.P()(0, 0) - 250000.0) < 1e-6 && std::abs(e.P()(1, 1) - 250000.0) < 1e-6 &&
              cross == 0.0 && rest == 0.0 && e.p_mineig() > 0.0,
              "eskf: TEST-023 start error sets position and its stated uncertainty only");
    }

    // TEST-024 (R1.6, hardware): the H30WP model from a 2 h static log, and the filter's
    // default process noise against it. The filter must not assume a better IMU than the
    // fit (that is overconfidence), and its bias random walks must not be so loose that
    // attitude wanders: with the gyro one 44x the H30WP's, Zermatt lost 7 of 100 flights
    // to false locks 10 minutes after GNSS loss; within 10x, none (TEST-024 report).
    {
        ImuNoiseModel h;
        std::string err;
        const bool loaded = LoadImuModel(DataPath("config/imu/h30wp.yaml"), &h, &err);
        if (!loaded) std::printf("      %s\n", err.c_str());
        CHECK(loaded && h.name == "h30wp" && h.accel_noise_density.minCoeff() > 1e-4 &&
              h.accel_noise_density.maxCoeff() < 5e-3 && h.gyro_noise_density.minCoeff() > 1e-5 &&
              h.gyro_noise_density.maxCoeff() < 1e-3 && h.accel_bias_rw > 0.0 && h.gyro_bias_rw > 0.0,
              "imu: TEST-024 H30WP model loads, with white noise and drift from the fit");
        const EskfConfig c = Cfg();
        const double ra = c.q_accel_bias_rw / h.accel_bias_rw, rg = c.q_gyro_bias_rw / h.gyro_bias_rw;
        std::printf("      filter / H30WP: accel white %.1fx, gyro white %.1fx, accel bias rw %.1fx, gyro bias rw %.1fx\n",
                    c.q_accel_nd / h.accel_noise_density.maxCoeff(), c.q_gyro_nd / h.gyro_noise_density.maxCoeff(),
                    ra, rg);
        CHECK(loaded && c.q_accel_nd >= h.accel_noise_density.maxCoeff() &&
              c.q_gyro_nd >= h.gyro_noise_density.maxCoeff() && ra >= 1.0 && rg >= 1.0,
              "eskf: TEST-024 default process noise is not below the H30WP's (not overconfident)");
        CHECK(loaded && ra <= 10.0 && rg <= 10.0,
              "eskf: TEST-024 default bias random walks are within 10x of the H30WP's");
    }

    // TEST-025 (R1.6, hardware): the Mid-360S and OAK-D Lite IMU models, from 2 h static
    // logs (tools/allan_fit.py, with uneven sample times and breaks handled). They are not
    // the navigation IMU; they feed LIO and VIO and the Gazebo sensor models (R2.4). Check
    // that the strict loader takes them (every key, no typos) and the numbers are those of
    // a MEMS IMU with resolved drift, so a broken fit can't slip in.
    for (const char* name : {"mid360s", "oakd_lite"}) {
        ImuNoiseModel m;
        std::string err;
        const bool loaded = LoadImuModel(DataPath(std::string("config/imu/") + name + ".yaml"), &m, &err);
        if (!loaded) std::printf("      %s\n", err.c_str());
        std::printf("      %s: accel N %.2e to %.2e m/s^2/sqrt(Hz), gyro N %.2e to %.2e rad/s/sqrt(Hz), "
                    "bias rw %.2e / %.2e\n", name, m.accel_noise_density.minCoeff(), m.accel_noise_density.maxCoeff(),
                    m.gyro_noise_density.minCoeff(), m.gyro_noise_density.maxCoeff(), m.accel_bias_rw, m.gyro_bias_rw);
        CHECK(loaded && m.name == name && m.accel_noise_density.minCoeff() > 1e-4 &&
              m.accel_noise_density.maxCoeff() < 5e-3 && m.gyro_noise_density.minCoeff() > 1e-5 &&
              m.gyro_noise_density.maxCoeff() < 1e-3 && m.accel_bias_rw > 0.0 && m.gyro_bias_rw > 0.0,
              (std::string("imu: TEST-025 ") + name + " model loads, with white noise and drift from the fit").c_str());
        // Which IMU LIO feeds the filter with is open (R6.4): the defaults must not be
        // overconfident for these two either (TEST-025: 1.4x to 16x above them).
        const EskfConfig c = Cfg();
        const double r[4] = {c.q_accel_nd / m.accel_noise_density.maxCoeff(), c.q_gyro_nd / m.gyro_noise_density.maxCoeff(),
                             c.q_accel_bias_rw / m.accel_bias_rw, c.q_gyro_bias_rw / m.gyro_bias_rw};
        std::printf("      filter / %s: accel white %.1fx, gyro white %.1fx, accel bias rw %.1fx, gyro bias rw %.1fx\n",
                    name, r[0], r[1], r[2], r[3]);
        CHECK(loaded && r[0] >= 1.0 && r[1] >= 1.0 && r[2] >= 1.0 && r[3] >= 1.0,
              (std::string("eskf: TEST-025 default process noise is not below the ") + name + "'s").c_str());
    }

    // TEST-035 (R2.4a): the simulated sensors' resampling, timing and range reading
    // (gdn/sim_sensors.hpp), which tools/sim_sensors applies to the payload's Gazebo sensors.
    {
        using simsens::V3;
        // An even 200 Hz clock from 250 Hz raw samples: exact on a linear signal, 5 ms apart.
        simsens::Resampler even(200.0, 0.0, 0.0, 1);
        std::vector<double> ts;
        double worst = 0.0;
        for (int k = 0; k <= 2500; ++k) {
            const double t = 0.004 * k;
            even.Add(t, V3(t, 2 * t, -t), V3(3 * t, 0, 1), [&](double s, const V3& a, const V3& w) {
                ts.push_back(s);
                worst = std::max({worst, (a - V3(s, 2 * s, -s)).norm(), (w - V3(3 * s, 0, 1)).norm()});
            });
        }
        double dt_err = 0.0;
        for (size_t i = 1; i < ts.size(); ++i) dt_err = std::max(dt_err, std::abs(ts[i] - ts[i - 1] - 0.005));
        CHECK(ts.size() == 2001 && worst < 1e-9 && dt_err < 1e-9,
              "sim: TEST-035 IMU resampled onto an even 200 Hz clock, exactly, from 250 Hz");
        // The OAK-D Lite's BMI270: 394.5 Hz ticks, 65% of the steps skip one: 239 Hz.
        simsens::Resampler tick(0.0, 394.5, 0.65, 2);
        std::vector<double> tt;
        for (int k = 0; k <= 25000; ++k)
            tick.Add(0.004 * k, V3::Zero(), V3::Zero(), [&](double s, const V3&, const V3&) { tt.push_back(s); });
        bool steps_ok = true;
        for (size_t i = 1; i < tt.size(); ++i) {
            const double n = (tt[i] - tt[i - 1]) * 394.5;
            steps_ok &= std::abs(n - 1.0) < 1e-6 || std::abs(n - 2.0) < 1e-6;
        }
        const double rate = static_cast<double>(tt.size() - 1) / (tt.back() - tt.front());
        std::printf("      OAK-D tick clock: %.1f Hz\n", rate);
        CHECK(steps_ok && std::abs(rate - 239.1) < 3.0, "sim: TEST-035 OAK-D tick clock skips ticks, 239 Hz");
        // Timing: arrival stamps carry the latency; sensor stamps carry the jitter; in order; losses.
        simsens::Timing ta;
        ta.arrival_stamp = true;
        ta.latency = 0.003;
        ta.latency_jitter = 0.0005;
        ta.drop_prob = 0.02;
        simsens::TimingModel tma(ta, 3);
        simsens::Timing tsn;
        tsn.latency = 0.001;
        tsn.stamp_jitter = 0.00053;
        simsens::TimingModel tms(tsn, 4);
        double lat_sum = 0.0, prev_arr = -1.0, sj2 = 0.0;
        int lost = 0, n = 20000;
        bool same = true, ordered = true;
        for (int k = 0; k < n; ++k) {
            const double s = 0.005 * k;
            const simsens::Message a = tma.Apply(s), b = tms.Apply(s);
            lost += a.lost;
            same &= a.stamp == a.arrival;
            ordered &= a.arrival >= prev_arr;
            prev_arr = a.arrival;
            lat_sum += a.arrival - s;
            sj2 += (b.stamp - s) * (b.stamp - s);
        }
        std::printf("      timing: latency %.2f ms, sensor stamp sigma %.3f ms, lost %.2f%%\n", 1e3 * lat_sum / n,
                    1e3 * std::sqrt(sj2 / n), 100.0 * lost / n);
        CHECK(same && ordered && std::abs(lat_sum / n - 0.003) < 1e-4 &&
                  std::abs(std::sqrt(sj2 / n) - 0.00053) < 3e-5 &&
                  std::abs(lost / static_cast<double>(n) - 0.02) < 0.004,
              "sim: TEST-035 timing: latency, stamp jitter, order and losses as set");
        // The TFmini-S: limits, noise by range, 1 cm steps.
        simsens::RangeSpec rs;
        std::mt19937_64 rng(5);
        const double inf = std::numeric_limits<double>::infinity();
        bool limits = simsens::RangeReading(rs, 12.5, rng) == inf && simsens::RangeReading(rs, inf, rng) == inf &&
                      simsens::RangeReading(rs, 0.05, rng) == -inf;
        double s1 = 0.0, s2 = 0.0;
        bool steps = true;
        for (int k = 0; k < 20000; ++k) {
            const double r1 = simsens::RangeReading(rs, 2.0, rng), r2 = simsens::RangeReading(rs, 10.0, rng);
            s1 += (r1 - 2.0) * (r1 - 2.0);
            s2 += (r2 - 10.0) * (r2 - 10.0);
            steps &= std::abs(r1 * 100.0 - std::round(r1 * 100.0)) < 1e-6;
        }
        std::printf("      TFmini-S sigma: %.4f m at 2 m, %.4f m at 10 m\n", std::sqrt(s1 / 20000),
                    std::sqrt(s2 / 20000));
        CHECK(limits && steps && std::abs(std::sqrt(s1 / 20000) - 0.0301) < 0.002 &&
                  std::abs(std::sqrt(s2 / 20000) - 0.0501) < 0.002,
              "sim: TEST-035 TFmini-S range: limits, noise by range, 1 cm steps");
        // Gazebo's clock (R2.4b): a simulation at 0.92 of real time, raw messages 0.5 ms
        // plus a random delay late. Stamps keep Gazebo's seconds (5 ms apart stays 5 ms);
        // its time now is the latest seen plus the wall time since, up to one 4 ms step.
        simsens::SimClock clk;
        std::mt19937_64 r2(6);
        std::exponential_distribution<double> delay(1.0 / 0.002);
        for (int k = 0; k < 2000; ++k) {
            const double sim = 0.004 * k;
            clk.Observe(sim, 1000.0 + sim / 0.92 + 0.0005 + delay(r2));
        }
        const double first_off = clk.Offset();
        const double spacing = clk.ToStamp(7.005) - clk.ToStamp(7.0);
        const double last_wall = 1000.0 + 7.996 / 0.92;  // about when the last one came in
        std::printf("      clock: offset %.4f s, 5 ms of simulation is %.6f ms of stamps\n", first_off - 1000.0,
                    1e3 * spacing);
        CHECK(std::abs(spacing - 0.005) < 1e-9 && first_off > 1000.0 && first_off < 1000.02 && clk.Now(-1.0) == 7.996 &&
                  std::abs(clk.Now(1e9) - 8.0) < 1e-12 && clk.Now(last_wall + 1.0) <= 8.0 + 1e-12,
              "sim: TEST-035 clock: stamps keep Gazebo's seconds at 0.92 real time; now within one step");
    }

    // TEST-036 (R2.4b): the OAK-D Lite cameras' intrinsics and read noise (gdn/sim_sensors.hpp).
    {
        // 640 by 480 at 73 degrees: a ray at half the field of view lands on the outer
        // edge of the outermost pixel (-0.5 and 639.5), and square pixels give 58 degrees
        // vertically (the OV7251's datasheet: 72.9 by 57.7).
        const double hfov = 73.0 * M_PI / 180.0;
        const simsens::Pinhole p = simsens::PinholeFromHfov(640, 480, hfov);
        const double u_edge = p.cx + p.fx * std::tan(0.5 * hfov);
        const double vfov = 2.0 * std::atan(240.0 / p.fy) * 180.0 / M_PI;
        std::printf("      pinhole: fx %.2f, cx %.1f, cy %.1f, vertical FOV %.2f deg\n", p.fx, p.cx, p.cy, vfov);
        CHECK(std::abs(u_edge - 639.5) < 1e-9 && std::abs(p.cx - 319.5) < 1e-12 && std::abs(p.cy - 239.5) < 1e-12 &&
                  p.fx == p.fy && std::abs(vfov - 58.0) < 0.1,
              "sim: TEST-036 camera intrinsics from the field of view (edges at -0.5 and 639.5, 58 deg vertical)");
        // Read noise of 2 grey levels: sigma 2 (plus rounding, sqrt(4 + 1/12)), zero mean,
        // clipped at 0 and 255, a different pattern every image, and no repeat inside one.
        simsens::ImageNoise noise(2.0, 7);
        const size_t n = size_t{640} * 480;
        std::vector<uint8_t> a(n, 128), b(n, 128), lo(n, 0), hi(n, 255);
        noise.Apply(a.data(), n);
        noise.Apply(b.data(), n);
        noise.Apply(lo.data(), n);
        noise.Apply(hi.data(), n);
        double s = 0.0, s2 = 0.0, ab = 0.0;
        for (size_t i = 0; i < n; ++i) {
            const double x = a[i] - 128.0;
            s += x;
            s2 += x * x;
            ab += x * (b[i] - 128.0);
        }
        const double mean = s / n, sig = std::sqrt(s2 / n - mean * mean), corr = ab / s2;
        // The same pixels one table period (2^20 draws) apart would repeat; a 640 by 480
        // image is 0.29 of that, so check the first and last 1000 pixels differ.
        bool repeats = true;
        for (size_t i = 0; i < 1000; ++i) repeats &= a[i] == a[n - 1000 + i];
        bool clipped = true;
        for (size_t i = 0; i < n; ++i) clipped &= lo[i] <= 12 && hi[i] >= 243;
        std::printf("      image noise: sigma %.3f, mean %.4f, image-to-image correlation %.4f\n", sig, mean, corr);
        CHECK(std::abs(sig - std::sqrt(4.0 + 1.0 / 12.0)) < 0.02 && std::abs(mean) < 0.02 && std::abs(corr) < 0.01 &&
                  !repeats && clipped,
              "sim: TEST-036 camera read noise: sigma as set, zero mean, new every image, clipped to 0..255");
        // Auto-exposure: settled at once on the first image; after a scene twice as dark
        // the gain doubles with the time constant (63% of the way in log gain after one
        // tau); kept within its range.
        simsens::AutoExposure ae(0.18, 0.2, 0.25, 16.0);
        const double g0 = ae.Update(0.09, 0.0);
        double g = g0;
        for (int k = 0; k < 6; ++k) g = ae.Update(0.045, 1.0 / 30.0);  // 0.2 s
        const double frac = std::log(g / g0) / std::log(2.0);
        double g_dark = 0.0;
        for (int k = 0; k < 300; ++k) g_dark = ae.Update(1e-4, 1.0 / 30.0);
        std::printf("      auto-exposure: gain %.2f, after 0.2 s twice as dark %.2f (%.0f%% of the way)\n", g0, g,
                    100 * frac);
        CHECK(std::abs(g0 - 2.0) < 1e-12 && std::abs(frac - (1.0 - std::exp(-1.0))) < 0.01 &&
                  std::abs(g_dark - 16.0) < 1e-6,
              "sim: TEST-036 auto-exposure: settled at start, time constant, gain range");
        // Tone map: sRGB of the linear value times the gain; mid-grey 0.18 is 118; full
        // scale clips at 255.
        simsens::ToneMap tm;
        tm.SetGain(2.0);
        const uint16_t lin[4] = {0, static_cast<uint16_t>(std::lround(0.09 * 65535)), 32768, 65535};
        uint8_t out8[4];
        tm.Apply(lin, out8, 4);
        std::printf("      tone map at gain 2: %u %u %u %u\n", out8[0], out8[1], out8[2], out8[3]);
        CHECK(out8[0] == 0 && out8[1] == 118 && out8[2] == 255 && out8[3] == 255 &&
                  std::abs(simsens::SrgbEncode(0.0031308) - 0.0404) < 1e-4,
              "sim: TEST-036 tone map: linear times gain, sRGB-encoded to 8 bits, clipped");
    }

    // TEST-037 (R2.4c): the Mid-360S lidar's pattern, grid, point clock, range at a point's
    // time and returns (gdn/sim_sensors.hpp).
    {
        constexpr double kDeg = M_PI / 180.0;
        // The pattern file: Livox's columns (index, azimuth, zenith), mirrored azimuth.
        const std::string pat = (std::filesystem::temp_directory_path() / "gdn_selftest_mid360.csv").string();
        {
            std::ofstream f(pat);
            f << "Time/s,Azimuth/deg,Zenith/deg\n1,268.99,37.838\n2,269,40.825\n3,269,43.581\n4,269,46.152\n";
        }
        simsens::LivoxPattern lp;
        std::string err;
        const bool loaded = simsens::LoadLivoxPattern(pat, true, &lp, &err);
        {
            std::ofstream f(pat, std::ios::app);
            f << "5,1.0,40.0\n";  // five rows: not whole groups of four lines
        }
        simsens::LivoxPattern bad;
        std::string err5;
        const bool refused = !simsens::LoadLivoxPattern(pat, true, &bad, &err5);
        std::filesystem::remove(pat);
        CHECK(loaded && lp.az.size() == 4 && std::abs(lp.az[0] - 91.01 * kDeg) < 1e-6 &&
                  std::abs(lp.el[0] - 52.162 * kDeg) < 1e-6 && refused,
              "sim: TEST-037 Livox pattern read: azimuth mirrored, elevation = 90 - zenith, whole groups of 4 lines");
        // The grid: every ray is its own nearest; azimuth wraps; outside the field is none.
        simsens::LidarGrid g;
        bool own = true;
        for (int j = 0; j < g.nv; j += 7)
            for (int i = 0; i < g.nh; i += 13) own &= g.Nearest(g.Az(i), g.El(j)) == j * g.nh + i;
        const bool wraps = g.Nearest(179.9 * kDeg, 0.0) % g.nh == 0 && g.Nearest(-179.9 * kDeg, 0.0) % g.nh == 0;
        const bool outside = g.Nearest(0.0, -8.0 * kDeg) < 0 && g.Nearest(0.0, 53.0 * kDeg) < 0;
        CHECK(own && wraps && outside && std::abs(g.Az(1) - g.Az(0) - 0.5 * kDeg) < 1e-12,
              "sim: TEST-037 lidar grid: nearest ray, azimuth wraps, none outside -7.2 to 52.2 deg");
        // Between rays: the four around a direction, bilinear on a smooth surface (a plane's
        // range is linear enough over 0.5 deg), the nearest ray's at an edge or a miss.
        int idx[4];
        double w[4];
        const double dv = g.El(1) - g.El(0);
        const bool around = g.Around(g.Az(10) + 0.25 * kDeg, g.El(20) + 0.2 * dv, idx, w) && idx[0] == 20 * g.nh + 10 &&
                            idx[3] == 21 * g.nh + 11 && std::abs(w[0] + w[1] + w[2] + w[3] - 1.0) < 1e-12 &&
                            std::abs(w[1] - 0.5 * 0.8) < 1e-9;
        int iw[4];
        double ww[4];
        const bool wrap_ok = g.Around(179.75 * kDeg, 0.0, iw, ww) && iw[0] % g.nh == g.nh - 1 && iw[1] % g.nh == 0;
        const double smooth[4] = {10.0, 10.2, 10.1, 10.3}, edge[4] = {10.0, 30.0, 10.0, 30.0},
                     miss[4] = {10.0, std::numeric_limits<double>::infinity(), 10.0, 10.0};
        const double wq[4] = {0.4, 0.1, 0.4, 0.1};
        CHECK(around && wrap_ok && std::abs(simsens::GridRange(smooth, wq) - 10.09) < 1e-9 &&
                  simsens::GridRange(edge, wq) == 10.0 && simsens::GridRange(miss, wq) == 10.0,
              "sim: TEST-037 lidar between rays: bilinear on a smooth surface, the nearest ray at an edge or a miss");
        // The point clock: 96 points 4.947 us apart per packet, 208 packets per 100 ms.
        simsens::LivoxTiming lt;
        const int64_t per_frame = lt.FirstPointAtOrAfter(0.0, 0.1);
        const double spacing = lt.PointTime(0.0, 1) - lt.PointTime(0.0, 0);
        const double packet = lt.PointTime(0.0, 96) - lt.PointTime(0.0, 0);
        std::printf("      lidar clock: %lld points a frame, %.3f us apart, packets %.2f us\n",
                    static_cast<long long>(per_frame), spacing * 1e6, packet * 1e6);
        CHECK(per_frame == 19968 && std::abs(spacing - 4.947e-6) < 1e-12 && std::abs(packet - 0.1 / 208) < 1e-12 &&
                  lt.FirstPointAtOrAfter(0.0, 0.1 + 1e-7) == 19968 + 96,
              "sim: TEST-037 lidar point clock: 19968 points (208 packets of 96) per 100 ms frame");
        // A ray's range at a point's time, between two renders.
        const double inf = std::numeric_limits<double>::infinity();
        CHECK(std::abs(simsens::InterpRange(0.0125, 0.0, 10.0, 0.05, 12.0) - 10.5) < 1e-12 &&
                  simsens::InterpRange(0.01, 0.0, inf, 0.05, 12.0) == inf &&
                  simsens::InterpRange(0.04, 0.0, inf, 0.05, 12.0) == 12.0 &&
                  std::abs(simsens::InterpRange(0.075, 0.0, 10.0, 0.05, 12.0) - 13.0) < 1e-12 &&
                  std::abs(simsens::InterpRange(0.5, 0.0, 10.0, 0.05, 12.0) - 14.0) < 1e-12,
              "sim: TEST-037 lidar range between renders: linear between hits, on for one period past the "
              "latest, the nearer render's at a miss");
        // Returns: none beyond 40 m or under 0.1 m; range noise 2 cm; along the ray.
        simsens::LivoxSpec ls;
        std::mt19937_64 lr(9);
        bool none = !simsens::LivoxReturn(ls, 0.0, 0.0, 40.5, lr).hit &&
                    !simsens::LivoxReturn(ls, 0.0, 0.0, 0.05, lr).hit &&
                    !simsens::LivoxReturn(ls, 0.0, 0.0, inf, lr).hit;
        for (int k = 0; k < 2000; ++k) {  // at the limit, the noise never takes a return under it
            const simsens::LivoxPointOut q = simsens::LivoxReturn(ls, 0.0, 0.0, 0.1, lr);
            none &= !q.hit || std::sqrt(double{q.x} * q.x + double{q.y} * q.y + double{q.z} * q.z) >= 0.1 - 1e-6;
        }
        double s1 = 0.0, s2 = 0.0, off = 0.0;
        const int nr = 20000;
        for (int k = 0; k < nr; ++k) {
            const simsens::LivoxPointOut q = simsens::LivoxReturn(ls, 30.0 * kDeg, 20.0 * kDeg, 10.0, lr);
            const double r = std::sqrt(double{q.x} * q.x + double{q.y} * q.y + double{q.z} * q.z);
            s1 += r - 10.0;
            s2 += (r - 10.0) * (r - 10.0);
            off += std::abs(std::asin(q.z / r) - 20.0 * kDeg);
        }
        const double rs = std::sqrt(s2 / nr - (s1 / nr) * (s1 / nr));
        std::printf("      lidar return: range sigma %.4f m, mean elevation error %.3f deg\n", rs, off / nr / kDeg);
        CHECK(none && std::abs(rs - 0.02) < 0.001 && std::abs(s1 / nr) < 0.001 && off / nr / kDeg < 0.15,
              "sim: TEST-037 lidar return: none beyond 40 m or under 0.1 m, 2 cm range noise, along the ray");
    }

    try {
        TestRunLog();
    } catch (const std::exception& e) {
        std::printf("FAIL  nav: TEST-029 threw: %s\n", e.what());
        g_fail++;
    }
    try {
        TestVehicleProfiles();
    } catch (const std::exception& e) {
        std::printf("FAIL  profile: TEST-038 threw: %s\n", e.what());
        g_fail++;
    }
    try {
        TestFlightRegime();
    } catch (const std::exception& e) {
        std::printf("FAIL  regime: TEST-039 threw: %s\n", e.what());
        g_fail++;
    }
    try {
        TestStartError();
    } catch (const std::exception& e) {
        std::printf("FAIL  scenario: TEST-040 threw: %s\n", e.what());
        g_fail++;
    }
    try {
        TestOdometry();
    } catch (const std::exception& e) {
        std::printf("FAIL  odom: TEST-050 threw: %s\n", e.what());
        g_fail++;
    }
    try {
        TestOdomHealth();
    } catch (const std::exception& e) {
        std::printf("FAIL  odom health: TEST-052 threw: %s\n", e.what());
        g_fail++;
    }
    try {
        TestOdomCross();
    } catch (const std::exception& e) {
        std::printf("FAIL  odom cross: TEST-062 threw: %s\n", e.what());
        g_fail++;
    }
std::printf(g_fail == 0 ? "ALL TESTS PASSED\n" : "%d TEST(S) FAILED\n", g_fail);
    return g_fail == 0 ? 0 : 1;
}
// Note: The main function needs to be modified to include this test.
// For now, just verifying the build compiles.
