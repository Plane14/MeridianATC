#pragma once

#include "json.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace Meridian {
using Json = nlohmann::json;
constexpr double Pi = 3.14159265358979323846;

inline double Wrap(double angle) { return angle - 360.0 * std::floor(angle / 360.0); }
inline double Delta(double from, double to) { return Wrap(to - from + 180.0) - 180.0; }

struct AircraftState {
    std::string id, type, op, livery, reg, squawk, phase;
    double lat = 0, lon = 0, alt = 0, hdg = 0, pitch = 0, roll = 0, gs = 0, vs = 0;
    double track = 0;
    bool hasTrack = false;
    double gear = 1, flaps = 0, spoilers = -1;
    bool ground = false, taxi = false, land = false, beacon = true, strobe = false, nav = true;
    bool rollout = false, hasRollout = false;
    bool reversers = false, hasReversers = false;
};

struct RotationRates {
    double engineRpm = 0, propRpm = 0;
};

// CSL models animate through XPMP2's engine/prop rotation datarefs; the
// traffic feed carries no engine telemetry, so the rendered speed is the
// plausible type-dependent state the lights and motion already publish.
// ``classification`` is the Doc8643 code XPMP2 matched, like L1P or H1T.
inline RotationRates RotationFor(const AircraftState& s,
                                 const std::string& classification) {
    RotationRates rates;
    if (s.type == "GLID") return rates;
    // Airborne engines windmill even when a beacon update is absent. On
    // the ground the beacon is the engine-running cue; a moving aircraft
    // is plainly not parked either.
    const bool running = !s.ground || s.beacon || s.gs > 2.0;
    if (!running) return rates;
    const double motion = std::clamp(s.gs / (s.ground ? 40.0 : 250.0), 0.0, 1.0);
    const bool rotor = !classification.empty() && classification.front() == 'H';
    const char engine = classification.size() >= 3 ? classification[2] : '?';
    if (rotor) {
        rates.propRpm = s.ground ? 280.0 + 120.0 * motion : 450.0;
        rates.engineRpm = 5000.0;
    } else {
        if (engine == 'T')
            rates.propRpm = s.ground ? 900.0 + 600.0 * motion : 1600.0;
        else if (engine == 'P' || engine == 'E')
            rates.propRpm = s.ground ? 650.0 + 1250.0 * motion : 2400.0;
        if (engine == 'T')
            rates.engineRpm = 10000.0;
        else if (engine == 'P' || engine == 'E')
            rates.engineRpm = rates.propRpm;
        else
            rates.engineRpm = s.ground ? 2500.0 + 3500.0 * motion : 6500.0;
    }
    return rates;
}

inline std::string Text(const Json& j, const char* key, size_t max, bool required = false) {
    if (!j.contains(key) && !required) return {};
    auto s = j.at(key).get<std::string>();
    if ((required && s.empty()) || s.size() > max ||
        std::any_of(s.begin(), s.end(), [](unsigned char c) { return c < 32 || c == 127; }))
        throw std::invalid_argument(std::string("invalid ") + key);
    return s;
}

// Like Text(), but permits newlines/tabs inside bounded payload slices/FMS plans.
inline std::string MultiLineText(const Json& j, const char* key, size_t max, bool required = false) {
    if (!j.contains(key) && !required) return {};
    auto s = j.at(key).get<std::string>();
    if ((required && s.empty()) || s.size() > max ||
        std::any_of(s.begin(), s.end(), [](unsigned char c) {
            return (c < 32 && c != '\n' && c != '\r' && c != '\t') || c == 127;
        }))
        throw std::invalid_argument(std::string("invalid ") + key);
    return s;
}

inline double Number(const Json& j, const char* key, double min, double max) {
    if (!j.at(key).is_number()) throw std::invalid_argument(key);
    double d = j.at(key).get<double>();
    if (!std::isfinite(d) || d < min || d > max) throw std::invalid_argument(key);
    return d;
}

inline bool Light(const Json& j, const char* key) {
    if (j.at(key).is_boolean()) return j.at(key).get<bool>();
    double value = Number(j, key, 0, 1);
    if (value != 0 && value != 1) throw std::invalid_argument(key);
    return value == 1;
}

struct FollowMe {
    bool on = false;
    double lat = 0, lon = 0, hdg = 0;
};

struct NativeAssign {
    std::string id, type, op;
    int slot = 0;
    bool pos = false;
    double lat = 0, lon = 0, ele = 0;
    double hdg = 0, gs = 0, vs = 0;
    double track = 0;
    bool hasTrack = false;
    bool ground = true;
};

struct DrefWrite {
    std::string path, kind;
    double value = 0.0;
    bool hasScalar = false;
    std::vector<double> values;
    std::string bytes;
    int index = 0;
};

struct CommandOp {
    std::string path;
    std::string action = "once"; // once, begin, end
};

struct FmsLoad {
    int device = 0;
    std::string fms;
};

struct WeatherQuery {
    uint64_t id = 0;
    double lat = 0, lon = 0, alt_m = 0;
};

struct GroundOp {
    std::string op;        // pushback_plan, pushback_start, pushback_stop, jetway_toggle
    std::string direction; // "", straight, nose_left, nose_right
    double heading = -1.0; // optional aircraft heading the push is briefed to finish on
    uint64_t id = 0;       // request/reply correlation; zero is a legacy unconfirmed op
};

inline std::pair<std::string, int> SplitDrefIndex(const std::string& raw, int explicitIndex = 0) {
    if (raw.size() >= 4 && raw.back() == ']') {
        const auto pos = raw.rfind('[');
        if (pos != std::string::npos && pos > 0 && pos + 1 < raw.size() - 1) {
            const std::string digits = raw.substr(pos + 1, raw.size() - pos - 2);
            bool allDigits = !digits.empty();
            for (unsigned char c : digits) {
                if (!std::isdigit(c)) {
                    allDigits = false;
                    break;
                }
            }
            if (allDigits) {
                int parsed = 0;
                try {
                    parsed = std::stoi(digits);
                } catch (...) {
                    parsed = explicitIndex;
                }
                const int effective = explicitIndex > 0 ? explicitIndex : std::max(0, parsed);
                return {raw.substr(0, pos), effective};
            }
        }
    }
    return {raw, std::max(0, explicitIndex)};
}

struct OverlayState {
    bool hasShow = false;
    bool show = true;
    std::string title, freq, station, status;
    std::vector<std::string> lines;
    std::vector<std::string> actions;
};

struct TelemetryCfg {
    bool enabled = true;
    int hz = 10;
};

struct ChunkPiece {
    uint64_t id = 0;
    size_t index = 0;
    size_t total = 0;
    std::string data;
};

struct Packet {
    int version = 1;
    std::string kind;
    uint64_t seq = 0;
    std::map<std::string, AircraftState> aircraft;
    std::vector<NativeAssign> native;
    bool exclusive = false;
    FollowMe followme;
    std::vector<std::pair<double, double>> route;
    bool routeOn = false;
    bool probe = false;
    std::string icao;
    std::string type, op, livery, cs;
    uint64_t q = 0;
    // v2 payloads
    DrefWrite dref;
    CommandOp cmd;
    FmsLoad fmsLoad;
    WeatherQuery weatherAt;
    GroundOp groundOp;
    OverlayState overlay;
    TelemetryCfg telemetryCfg;
    ChunkPiece chunk;
};

inline std::string StripControlChars(const std::string& raw) {
    std::string out;
    out.reserve(raw.size());
    for (unsigned char c : raw) {
        if (c >= 0x20 && c != 0x7F) out.push_back(static_cast<char>(c));
    }
    return out;
}

inline Packet Parse(const std::string& wire, bool reassembled = false) {
    const size_t limit = reassembled ? (512 * 1024) : 65507;
    if (wire.empty() || wire.size() > limit) throw std::invalid_argument("datagram size");
    // Reject deeply nested JSON before parsing to keep flight-loop work bounded.
    int depth = 0;
    auto j = Json::parse(wire, [&depth](int, Json::parse_event_t event, Json&) {
        if (event == Json::parse_event_t::object_start || event == Json::parse_event_t::array_start) {
            if (++depth > 12) throw std::invalid_argument("JSON nesting");
        } else if (event == Json::parse_event_t::object_end || event == Json::parse_event_t::array_end) --depth;
        return true;
    });
    if (!j.is_object() || !j.at("v").is_number_integer())
        throw std::invalid_argument("protocol version");
    const int version = j.at("v").get<int>();
    if (version != 1 && version != 2)
        throw std::invalid_argument("protocol version");
    Packet p;
    p.version = version;
    p.kind = Text(j, "t", 24, true);
    if (p.kind == "clear" || p.kind == "hello") {
        if (p.kind == "hello" && j.contains("probe") && j.at("probe").is_boolean())
            p.probe = j.at("probe").get<bool>();
        return p;
    }
    if (p.kind == "followme") {
        p.followme.on = Light(j, "on");
        p.followme.lat = Number(j, "lat", -90, 90);
        p.followme.lon = Number(j, "lon", -180, 180);
        p.followme.hdg = Wrap(Number(j, "hdg", -360, 360));
        return p;
    }
    if (p.kind == "route") {
        p.routeOn = Light(j, "on");
        const auto& pts = j.at("pts");
        if (!pts.is_array() || pts.size() > 512)
            throw std::invalid_argument("route points");
        for (const auto& pt : pts) {
            if (!pt.is_array() || pt.size() != 2 ||
                !pt[0].is_number() || !pt[1].is_number())
                throw std::invalid_argument("route point");
            double lat = pt[0].get<double>(), lon = pt[1].get<double>();
            if (!std::isfinite(lat) || !std::isfinite(lon) ||
                lat < -90 || lat > 90 || lon < -180 || lon > 180)
                throw std::invalid_argument("route point");
            p.route.emplace_back(lat, lon);
        }
        return p;
    }
    if (p.kind == "metar") {
        p.icao = Text(j, "icao", 8, true);
        for (const unsigned char c : p.icao)
            if (!std::isalnum(c)) throw std::invalid_argument("icao");
        return p;
    }
    if (p.kind == "match") {
        p.type = Text(j, "type", 4, true);
        p.op = Text(j, "op", 3); p.livery = Text(j, "livery", 128);
        p.cs = Text(j, "cs", 16);
        if (!j.at("q").is_number_unsigned())
            throw std::invalid_argument("match token");
        p.q = j.at("q").get<uint64_t>();
        return p;
    }
    if (p.kind == "native") {
        p.exclusive = j.contains("exclusive") && Light(j, "exclusive");
        const auto& ac = j.at("ac");
        if (!ac.is_array() || ac.size() > 19)
            throw std::invalid_argument("native roster");
        std::set<int> slots;
        for (const auto& a : ac) {
            NativeAssign assign;
            assign.id = Text(a, "id", 64, true);
            assign.type = Text(a, "type", 4, true);
            assign.op = Text(a, "op", 3);
            if (!a.at("slot").is_number_integer()) throw std::invalid_argument("slot");
            assign.slot = a.at("slot").get<int>();
            // Nineteen planes is all X-Plane models; a wider index would
            // walk off the renderer's tables downstream, so it is a
            // malformed packet here rather than a crash there.
            if (assign.slot < 1 || assign.slot > 19 ||
                !slots.insert(assign.slot).second)
                throw std::invalid_argument("slot");
            if (a.contains("lat") || a.contains("lon") || a.contains("alt")) {
                assign.lat = Number(a, "lat", -90, 90);
                assign.lon = Number(a, "lon", -180, 180);
                assign.ele = Number(a, "alt", -2000, 100000);
                if (a.contains("hdg")) assign.hdg = Number(a, "hdg", -360, 720);
                if (a.contains("gs")) assign.gs = Number(a, "gs", 0, 1200);
                if (a.contains("vs")) assign.vs = Number(a, "vs", -30000, 30000);
                if (a.contains("trk")) {
                    assign.track = Number(a, "trk", -360, 720);
                    assign.hasTrack = true;
                }
                if (a.contains("gnd") && a.at("gnd").is_boolean()) assign.ground = a.at("gnd").get<bool>();
                assign.pos = true;
            }
            p.native.push_back(std::move(assign));
        }
        return p;
    }
    if (p.kind == "set_dref") {
        p.dref.path = Text(j, "path", 256, true);
        p.dref.kind = Text(j, "kind", 16);
        if (j.contains("index")) {
            if (!j.at("index").is_number_integer()) throw std::invalid_argument("dref index");
            p.dref.index = std::max(0, j.at("index").get<int>());
        }
        if (j.contains("bytes")) {
            p.dref.bytes = Text(j, "bytes", 1024);
        } else if (j.contains("values")) {
            const auto& arr = j.at("values");
            if (!arr.is_array() || arr.size() > 256) throw std::invalid_argument("dref values");
            for (const auto& item : arr) {
                if (!item.is_number() || !std::isfinite(item.get<double>()))
                    throw std::invalid_argument("dref array item");
                p.dref.values.push_back(item.get<double>());
            }
        } else {
            p.dref.value = Number(j, "value", -1e12, 1e12);
            p.dref.hasScalar = true;
        }
        return p;
    }
    if (p.kind == "cmd") {
        p.cmd.path = Text(j, "path", 256, true);
        if (j.contains("action")) p.cmd.action = Text(j, "action", 16, true);
        if (p.cmd.action != "once" && p.cmd.action != "begin" && p.cmd.action != "end")
            throw std::invalid_argument("cmd action");
        return p;
    }
    if (p.kind == "fms_load") {
        if (j.contains("device")) {
            if (!j.at("device").is_number_integer()) throw std::invalid_argument("device");
            p.fmsLoad.device = std::clamp(j.at("device").get<int>(), 0, 1);
        }
        p.fmsLoad.fms = MultiLineText(j, "fms", 262144, true);
        return p;
    }
    if (p.kind == "weather_at") {
        if (j.contains("id")) {
            if (!j.at("id").is_number_unsigned()) throw std::invalid_argument("weather id");
            p.weatherAt.id = j.at("id").get<uint64_t>();
        }
        p.weatherAt.lat = Number(j, "lat", -90, 90);
        p.weatherAt.lon = Number(j, "lon", -180, 180);
        p.weatherAt.alt_m = j.contains("alt_m") ? Number(j, "alt_m", -500, 30000) : 0.0;
        return p;
    }
    if (p.kind == "ground_op") {
        p.groundOp.op = Text(j, "op", 32, true);
        if (p.groundOp.op != "pushback_plan" && p.groundOp.op != "pushback_start"
            && p.groundOp.op != "pushback_stop" && p.groundOp.op != "jetway_toggle")
            throw std::invalid_argument("ground op");
        if (j.contains("direction")) {
            p.groundOp.direction = Text(j, "direction", 16);
            if (!p.groundOp.direction.empty()
                && p.groundOp.direction != "straight"
                && p.groundOp.direction != "nose_left"
                && p.groundOp.direction != "nose_right")
                throw std::invalid_argument("ground op direction");
        }
        if (j.contains("heading")) {
            p.groundOp.heading = Number(j, "heading", 0.0, 360.0);
        }
        if (j.contains("id")) {
            if (!j.at("id").is_number_unsigned()) throw std::invalid_argument("ground op id");
            p.groundOp.id = j.at("id").get<uint64_t>();
        }
        return p;
    }
    if (p.kind == "overlay") {
        if (j.contains("show")) {
            p.overlay.hasShow = true;
            p.overlay.show = Light(j, "show");
        }
        p.overlay.title = Text(j, "title", 64);
        p.overlay.freq = Text(j, "freq", 24);
        p.overlay.station = Text(j, "station", 64);
        p.overlay.status = Text(j, "status", 96);
        if (j.contains("lines")) {
            const auto& arr = j.at("lines");
            if (!arr.is_array() || arr.size() > 16) throw std::invalid_argument("overlay lines");
            for (const auto& item : arr) {
                auto line = StripControlChars(item.get<std::string>());
                if (line.size() > 160) line.resize(160);
                p.overlay.lines.push_back(line);
            }
        }
        if (j.contains("actions")) {
            const auto& arr = j.at("actions");
            if (!arr.is_array() || arr.size() > 6) throw std::invalid_argument("overlay actions");
            for (const auto& item : arr) {
                auto act = StripControlChars(item.get<std::string>());
                if (!act.empty() && act.size() <= 48) p.overlay.actions.push_back(act);
            }
        }
        return p;
    }
    if (p.kind == "telemetry_cfg") {
        p.telemetryCfg.enabled = !j.contains("enabled") || Light(j, "enabled");
        if (j.contains("hz")) {
            if (!j.at("hz").is_number_integer()) throw std::invalid_argument("telemetry hz");
            p.telemetryCfg.hz = std::clamp(j.at("hz").get<int>(), 1, 20);
        }
        return p;
    }
    if (p.kind == "chunk") {
        if (!j.at("id").is_number_unsigned() || !j.at("i").is_number_unsigned()
            || !j.at("n").is_number_unsigned())
            throw std::invalid_argument("chunk header");
        p.chunk.id = j.at("id").get<uint64_t>();
        p.chunk.index = j.at("i").get<size_t>();
        p.chunk.total = j.at("n").get<size_t>();
        if (p.chunk.total == 0 || p.chunk.total > 64 || p.chunk.index >= p.chunk.total)
            throw std::invalid_argument("chunk bounds");
        p.chunk.data = MultiLineText(j, "d", 65000, true);
        return p;
    }
    if (p.kind != "traffic" || !j.at("seq").is_number_unsigned())
        throw std::invalid_argument("message type or sequence");
    p.seq = j.at("seq").get<uint64_t>();
    const auto& ac = j.at("ac");
    if (!ac.is_array() || ac.size() > 512) throw std::invalid_argument("aircraft array");
    for (const auto& a : ac) {
        AircraftState s;
        s.id = Text(a, "id", 64, true);
        s.type = Text(a, "type", 4, true);
        s.op = Text(a, "op", 3); s.livery = Text(a, "livery", 128); s.reg = Text(a, "reg", 32);
        s.squawk = Text(a, "squawk", 4, true);
        if (s.squawk.size() != 4 || s.squawk.find_first_not_of("01234567") != std::string::npos)
            throw std::invalid_argument("squawk");
        s.lat = Number(a, "lat", -90, 90); s.lon = Number(a, "lon", -180, 180);
        s.alt = Number(a, "alt_ft", -2000, 100000);
        s.hdg = Wrap(Number(a, "hdg", -360, 360));
        if (a.contains("trk")) {
            s.track = Wrap(Number(a, "trk", -360, 360));
            s.hasTrack = true;
        }
        s.pitch = Number(a, "pitch", -90, 90); s.roll = Number(a, "roll", -180, 180);
        s.gs = Number(a, "gs_kt", 0, 2000); s.vs = Number(a, "vs_fpm", -30000, 30000);
        s.ground = a.at("gnd").get<bool>();
        if (a.contains("phase")) s.phase = Text(a, "phase", 24);
        s.gear = Number(a, "gear", 0, 1); s.flaps = Number(a, "flaps", 0, 1);
        if (a.contains("spoilers")) s.spoilers = Number(a, "spoilers", 0, 1);
        if (a.contains("rollout")) {
            s.rollout = Light(a, "rollout");
            s.hasRollout = true;
        }
        if (a.contains("reversers")) {
            s.reversers = Light(a, "reversers");
            s.hasReversers = true;
        }
        const auto& lights = a.at("lights");
        s.taxi = Light(lights, "taxi"); s.land = Light(lights, "land");
        s.beacon = Light(lights, "bcn"); s.strobe = Light(lights, "strb"); s.nav = Light(lights, "nav");
        if (!p.aircraft.emplace(s.id, s).second) throw std::invalid_argument("duplicate id");
    }
    return p;
}

class ChunkReassembler {
    struct Bucket {
        uint64_t sender = 0;
        size_t total = 0;
        size_t totalBytes = 0;
        double updatedAt = 0.0;
        std::vector<std::string> parts;
        std::vector<bool> present;
        size_t received = 0;
    };
    std::map<std::pair<uint64_t, uint64_t>, Bucket> pending;
public:
    static constexpr size_t MaxBytes = 512 * 1024;
    static constexpr double ExpirySeconds = 5.0;

    void Expire(double now) {
        for (auto it = pending.begin(); it != pending.end();) {
            if (now - it->second.updatedAt > ExpirySeconds)
                it = pending.erase(it);
            else
                ++it;
        }
    }

    bool Add(uint64_t sender, const ChunkPiece& piece, double now, std::string& completeOut) {
        Expire(now);
        if (piece.total == 0 || piece.total > 64 || piece.index >= piece.total) return false;
        const auto key = std::make_pair(sender, piece.id);
        if (pending.size() >= 32 && !pending.count(key)) return false;
        auto& bucket = pending[key];
        if (bucket.total == 0) {
            bucket.sender = sender;
            bucket.total = piece.total;
            bucket.parts.resize(piece.total);
            bucket.present.assign(piece.total, false);
        } else if (bucket.total != piece.total) {
            pending.erase(key);
            return false;
        }
        bucket.updatedAt = now;
        if (!bucket.present[piece.index]) {
            if (bucket.totalBytes + piece.data.size() > MaxBytes) {
                pending.erase(key);
                return false;
            }
            bucket.parts[piece.index] = piece.data;
            bucket.present[piece.index] = true;
            bucket.totalBytes += piece.data.size();
            ++bucket.received;
        }
        if (bucket.received == bucket.total) {
            completeOut.clear();
            completeOut.reserve(bucket.totalBytes);
            for (const auto& part : bucket.parts) completeOut += part;
            pending.erase(key);
            return true;
        }
        return false;
    }

    void Clear() { pending.clear(); }
    size_t PendingCount() const { return pending.size(); }
};

inline AircraftState Project(AircraftState s, double seconds,
                             double gsRate = 0, double hdgRate = 0,
                             double trackRate = 0) {
    double travel = s.gs * seconds, heading = s.hdg;
    double course = s.hasTrack ? s.track : s.hdg;
    if (gsRate < 0 && s.gs + gsRate * seconds < 0) {
        double stop = -s.gs / gsRate;
        travel = s.gs * stop + 0.5 * gsRate * stop * stop;
    } else {
        travel += 0.5 * gsRate * seconds * seconds;
    }
    const double turnBlend = 1.0 - std::exp(-seconds);
    heading += hdgRate * turnBlend;
    if (s.hasTrack) course += trackRate * turnBlend;
    else course = heading;
    double angular = travel * 1852.0 / 3600.0 / 6371000.0;
    double lat = s.lat * Pi / 180, lon = s.lon * Pi / 180, bearing = course * Pi / 180;
    double nextLat = std::asin(std::clamp(std::sin(lat) * std::cos(angular) +
                          std::cos(lat) * std::sin(angular) * std::cos(bearing), -1.0, 1.0));
    lon += std::atan2(std::sin(bearing) * std::sin(angular) * std::cos(lat),
                     std::cos(angular) - std::sin(lat) * std::sin(nextLat));
    s.lat = nextLat * 180 / Pi; s.lon = Delta(0, lon * 180 / Pi);
    s.hdg = Wrap(heading);
    if (s.hasTrack) s.track = Wrap(course);
    if (!s.ground) s.alt += s.vs * seconds / 60;
    return s;
}

class Motion {
    std::deque<std::pair<double, AircraftState>> samples;
public:
    explicit Motion(const AircraftState& s, double now) { samples.emplace_back(now, s); }
    void Update(const AircraftState& s, double now) {
        if (now <= samples.back().first) samples.back().second = s;
        else samples.emplace_back(now, s);
        while (samples.size() > 64 || (samples.size() > 2 && now - samples[1].first > 4)) samples.pop_front();
    }
    std::tuple<double, double, double> Trend() const {
        if (samples.size() < 2) return {0, 0, 0};
        const auto& [t0, a] = *(samples.end() - 2);
        const auto& [t1, b] = samples.back();
        double dt = t1 - t0;
        if (dt <= 0.05 || dt > 5.0) return {0, 0, 0};
        const double trackRate = (a.hasTrack && b.hasTrack)
            ? std::clamp(Delta(a.track, b.track) / dt, -45.0, 45.0) : 0.0;
        return {std::clamp((b.gs - a.gs) / dt, -25.0, 25.0),
                std::clamp(Delta(a.hdg, b.hdg) / dt, -45.0, 45.0),
                trackRate};
    }
    AircraftState Sample(double now) const {
        double renderAt = now - .2;
        const auto& [currentAt, current] = samples.back();
        if (renderAt >= currentAt) {
            const auto [gsRate, hdgRate, trackRate] = Trend();
            double cap = current.ground ? 1.0 : 2.0;
            return Project(current, std::clamp(renderAt - currentAt, 0.0, cap),
                           gsRate, hdgRate, trackRate);
        }
        if (renderAt <= samples.front().first) return samples.front().second;
        auto next = std::upper_bound(samples.begin(), samples.end(), renderAt,
            [](double t, const auto& sample) { return t < sample.first; });
        const auto& [previousAt, previous] = *std::prev(next);
        const auto& [nextAt, target] = *next;
        double f = (renderAt - previousAt) / (nextAt - previousAt);
        auto s = target;
        s.lat = previous.lat + (target.lat - previous.lat) * f;
        s.lon = Delta(0, previous.lon + Delta(previous.lon, target.lon) * f);
        s.alt = previous.alt + (target.alt - previous.alt) * f;
        s.hdg = Wrap(previous.hdg + Delta(previous.hdg, target.hdg) * f);
        if (previous.hasTrack && target.hasTrack)
            s.track = Wrap(previous.track + Delta(previous.track, target.track) * f);
        s.pitch = previous.pitch + (target.pitch - previous.pitch) * f;
        s.roll = previous.roll + Delta(previous.roll, target.roll) * f;
        return s;
    }
};

class Session {
    bool hasSequence = false;
    uint64_t sequence = 0;
    double trafficAt = -1e9;
    double nativeAt = -1e9;
    double followmeAt = -1e9;
    double routeAt = -1e9;
    bool ownerKnown = false;
    uint64_t owner = 0;
    double ownerAt = -1e9;
public:
    std::map<std::string, AircraftState> snapshot;
    FollowMe followme;
    std::vector<std::pair<double, double>> route;
    bool Connected(double now) const { return ownerKnown && now - ownerAt < 10; }
    bool IsOwnerOrUnclaimed(uint64_t sender, double now) const {
        return !Connected(now) || sender == owner;
    }
    void TouchNative(uint64_t sender, double now) {
        if (!Connected(now)) {
            owner = sender;
            ownerKnown = true;
        }
        ownerAt = now;
        nativeAt = now;
    }
    bool Claim(uint64_t sender, double now) {
        // A re-claim from the owner IS the keepalive: the hello stream is
        // the only message guaranteed to arrive while the backend lives,
        // and ownerAt is the clock the session expiry reads.
        if (sender == owner && ownerKnown) { ownerAt = now; return true; }
        // Keep ownership protected above Python's 2.0 s HELLO_EVERY_S cadence.
        if (Connected(now) && now - ownerAt < 3.0) return false;
        Clear();
        owner = sender; ownerKnown = true; ownerAt = now;
        return true;
    }
    bool FollowmeActive(double now) const { return followme.on && now - followmeAt < 15; }
    bool RouteActive(double now) const { return !route.empty() && now - routeAt < 20; }
    bool Apply(const Packet& packet, double now, uint64_t sender = 0) {
        if (packet.kind == "hello") return true;
        if (Connected(now) && sender != owner) return false;
        if (!Connected(now)) Clear();
        if (packet.kind == "traffic" && now - trafficAt < 10 && hasSequence && packet.seq <= sequence) return false;
        if (packet.kind == "clear") Clear();
        else if (packet.kind == "followme") {
            followme = packet.followme; followmeAt = now;
        } else if (packet.kind == "route") {
            if (packet.routeOn) route = packet.route;
            else route.clear();
            routeAt = now;
        } else {
            snapshot = packet.aircraft;
            trafficAt = now; sequence = packet.seq; hasSequence = true;
        }
        owner = sender; ownerKnown = true; ownerAt = now;
        return true;
    }
    bool ExpireTraffic(double now) {
        if (now - trafficAt < 10 || !hasSequence) return false;
        ClearTraffic(); return true;
    }
    bool ExpireNative(double now) {
        if (nativeAt < -1e8 || now - nativeAt < 10) return false;
        nativeAt = -1e9;
        return true;
    }
    bool Expire(double now) {
        const bool trafficExpired = ExpireTraffic(now);
        const bool nativeExpired = ExpireNative(now);
        return trafficExpired || nativeExpired;
    }
    void ClearTraffic() {
        snapshot.clear(); hasSequence = false; trafficAt = -1e9;
    }
    void Clear() {
        ClearTraffic();
        nativeAt = -1e9;
        followme.on = false; followmeAt = -1e9;
        route.clear(); routeAt = -1e9;
    }
};
}
