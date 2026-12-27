#include "Udp.h"
#include "StickyRelease.h"
#include "Traffic.h"
#include "StickyRelease.h"
#include <iostream>
#include <thread>

using namespace Meridian;
void Check(bool condition, const char* what) {
    if (!condition) throw std::runtime_error(what);
}
template<typename F> void Reject(F fn) {
    bool rejected = false;
    try { fn(); } catch (const std::exception&) { rejected = true; }
    Check(rejected, "expected rejection");
}
Json Aircraft() {
    return {{"id", "DLH4AB"}, {"type", "A320"}, {"op", "DLH"}, {"livery", ""}, {"reg", "D-AIAB"},
        {"lat", 48.0}, {"lon", 11.0}, {"alt_ft", 12000}, {"hdg", 359}, {"pitch", 2}, {"roll", 0},
        {"gs_kt", 250}, {"vs_fpm", 600}, {"gnd", false}, {"gear", 0}, {"flaps", 0},
        {"lights", {{"taxi", 0}, {"land", 0}, {"bcn", 1}, {"strb", 1}, {"nav", 1}}}, {"squawk", "2000"}};
}
void Protocol() {
    auto a = Aircraft();
    Json j = {{"v", 1}, {"t", "traffic"}, {"seq", 1}, {"ac", Json::array({a})}};
    auto packet = Parse(j.dump());
    Check(packet.aircraft.at("DLH4AB").beacon, "lights");
    Check(packet.aircraft.at("DLH4AB").alt == 12000, "altitude");
    Check(!packet.aircraft.at("DLH4AB").hasTrack, "track is optional");
    auto tracked = a; tracked["trk"] = 275.0;
    j["ac"] = Json::array({tracked});
    packet = Parse(j.dump());
    Check(packet.aircraft.at("DLH4AB").hasTrack
          && std::abs(packet.aircraft.at("DLH4AB").track - 275.0) < .001,
          "ground track parses");
    j["ac"] = Json::array({a});
    Check(Parse(R"({"v":1,"t":"hello"})").kind == "hello", "hello");
    Check(Parse(R"({"v":1,"t":"hello","probe":true})").probe, "probe hello parses");
    Check(Parse(R"({"v":1,"t":"clear"})").kind == "clear", "clear");
    Session session;
    Check(session.Apply(packet, 10) && session.snapshot.size() == 1, "snapshot");
    Check(!session.Apply(packet, 11), "duplicate sequence");
    auto empty = packet; empty.aircraft.clear(); empty.seq = 2;
    Check(session.Apply(empty, 12) && session.snapshot.empty(), "absent aircraft removed");
    packet.seq = 3; session.Apply(packet, 13);
    session.Apply(Parse(R"({"v":1,"t":"followme","on":1,"lat":48.1,"lon":11.2,"hdg":275})"), 20, 0);
    Check(!session.Expire(22.99) && session.Expire(23) && session.snapshot.empty(), "timeout");
    Check(session.FollowmeActive(23), "traffic timeout keeps live follow-me");
    packet.seq = 0; Check(session.Apply(packet, 24), "restart after timeout");
    session.Apply(Parse(R"({"v":1,"t":"clear"})"), 25);
    Check(session.snapshot.empty(), "clear session");
    j["ac"] = Json::array(); Check(Parse(j.dump()).aircraft.empty(), "empty snapshot");
    Reject([] { Parse(""); }); Reject([] { Parse("not json"); });
    Reject([] { Parse(R"({"v":99,"t":"hello"})"); });
    Reject([] { Parse(R"({"v":0,"t":"hello"})"); });
    Reject([] { Parse(R"({"v":1,"t":"unknown"})"); });
    Reject([] { Parse(std::string(65508, ' ')); });
    Reject([] { Parse(std::string(30, '[') + "0" + std::string(30, ']')); });
    j["ac"] = Json::array({a, a}); Reject([&] { Parse(j.dump()); });
    j["ac"] = Json::array({a}); j["seq"] = -1; Reject([&] { Parse(j.dump()); });
    j["seq"] = 2; j["ac"][0]["lat"] = 91; Reject([&] { Parse(j.dump()); });
    j["ac"][0] = a; j["ac"][0]["squawk"] = "8888"; Reject([&] { Parse(j.dump()); });
    j["ac"][0] = a; j["ac"][0]["gnd"] = 1; Reject([&] { Parse(j.dump()); });
    j["ac"][0] = a; j["ac"][0]["lights"]["taxi"] = .5; Reject([&] { Parse(j.dump()); });
    j["ac"][0] = a; j["ac"][0].erase("hdg"); Reject([&] { Parse(j.dump()); });
    j["ac"] = Json::array(); for (int i = 0; i < 513; ++i) j["ac"].push_back(a);
    Reject([&] { Parse(j.dump()); });
}
void FollowMePacket() {
    auto p = Parse(R"({"v":1,"t":"followme","on":1,"lat":48.1,"lon":11.2,"hdg":275})");
    Check(p.kind == "followme" && p.followme.on, "followme parses");
    Check(std::abs(p.followme.lat - 48.1) < .001 && std::abs(p.followme.hdg - 275) < .001,
          "followme fields");
    Session session;
    Check(session.Apply(p, 10) && session.FollowmeActive(10), "car active");
    Check(!session.FollowmeActive(25.1), "car expires when updates stop");
    auto off = Parse(R"({"v":1,"t":"followme","on":0,"lat":0,"lon":0,"hdg":0})");
    Check(session.Apply(off, 12) && !session.FollowmeActive(12), "car withdrawn");
    Reject([] { Parse(R"({"v":1,"t":"followme","on":1,"lat":91,"lon":0,"hdg":0})"); });
    Reject([] { Parse(R"({"v":1,"t":"followme","on":1,"lat":0,"lon":0})"); });
    // The car is the owner's business, like the traffic stream.
    Session other;
    auto hello = Parse(R"({"v":1,"t":"hello"})");
    other.Apply(hello, 0, 1);
    Check(other.Apply(p, 1, 2), "followme claims the slot");
    Check(!other.Apply(off, 2, 3), "foreign followme rejected");
}
void RouteAndMetar() {
    auto p = Parse(R"({"v":1,"t":"route","on":1,"pts":[[48.1,11.2],[48.2,11.3]]})");
    Check(p.kind == "route" && p.routeOn && p.route.size() == 2, "route parses");
    Check(std::abs(p.route[0].first - 48.1) < .001 && std::abs(p.route[1].second - 11.3) < .001,
          "route coordinates");
    Session session;
    Check(session.Apply(p, 10) && session.RouteActive(10), "route active");
    Check(!session.RouteActive(30.1), "route expires when updates stop");
    auto off = Parse(R"({"v":1,"t":"route","on":0,"pts":[]})");
    Check(session.Apply(off, 12) && !session.RouteActive(12), "route cleared");
    Session cleared;
    cleared.Apply(p, 10);
    cleared.Apply(Parse(R"({"v":1,"t":"clear"})"), 11);
    Check(!cleared.RouteActive(11), "clear withdraws the route too");
    auto m = Parse(R"({"v":1,"t":"metar","icao":"LPPR"})");
    Check(m.kind == "metar" && m.icao == "LPPR", "metar request parses");
    Reject([] { Parse(R"({"v":1,"t":"route","on":1,"pts":[[91,0]]})"); });
    Reject([] { Parse(R"({"v":1,"t":"route","on":1,"pts":[["a",0]]})"); });
    Reject([] { Parse(R"({"v":1,"t":"route","on":1,"pts":[[0,0],[1]]})"); });
    std::string wide = R"({"v":1,"t":"route","on":1,"pts":[)";
    for (int i = 0; i < 600; ++i) wide += (i ? ",[0,0]" : "[0,0]");
    Reject([&] { Parse(wide + "]}"); });
    Reject([] { Parse(R"({"v":1,"t":"metar","icao":"BAD ICAO"})"); });
    Reject([] { Parse(R"({"v":1,"t":"metar","icao":"TOOLONGSTATION"})"); });
}
void MatchPacket() {
    auto p = Parse(R"({"v":1,"t":"match","q":7,"type":"A321","op":"JBU","cs":"JBU1234","livery":"Mint"})");
    Check(p.kind == "match" && p.q == 7 && p.type == "A321" && p.op == "JBU"
          && p.cs == "JBU1234" && p.livery == "Mint", "match parses");
    auto bare = Parse(R"({"v":1,"t":"match","q":2,"type":"B738"})");
    Check(bare.op.empty() && bare.cs.empty() && bare.livery.empty(), "optional fields");
    Reject([] { Parse(R"({"v":1,"t":"match","type":"A321"})"); });
    Reject([] { Parse(R"({"v":1,"t":"match","q":1,"type":"TOOLONG"})"); });
    Reject([] { Parse(R"({"v":1,"t":"match","q":-1,"type":"A321"})"); });
}
void NativeRoster() {
    auto p = Parse(R"({"v":1,"t":"native","ac":[{"id":"FDX512","type":"B77L","op":"FDX","slot":1,"lat":48.1,"lon":11.2,"alt":3000},{"id":"G-ABCD","type":"C172","slot":2}]})");
    Check(p.kind == "native" && p.native.size() == 2 && !p.exclusive,
          "native roster parses, shared by default");
    Check(Parse(R"({"v":1,"t":"native","exclusive":true,"ac":[]})").exclusive,
          "exclusive flag parses");
    Check(p.native[0].op == "FDX" && p.native[0].pos, "operator and seed");
    Check(p.native[1].op.empty() && !p.native[1].pos, "optional fields");
    Reject([] { Parse(R"({"v":1,"t":"native","ac":[{"id":"A","type":"A320","slot":0}]})"); });
    Reject([] { Parse(R"({"v":1,"t":"native","ac":[{"id":"A","type":"A320","slot":1},{"id":"B","type":"A320","slot":1}]})"); });
    Reject([] { Parse(R"({"v":1,"t":"native","ac":[{"id":"A","type":"A320","op":"TOOLONG","slot":1}]})"); });
}
void Ownership() {
    Session session;
    auto hello = Parse(R"({"v":1,"t":"hello"})");
    auto clear = Parse(R"({"v":1,"t":"clear"})");
    auto traffic = Parse(Json{{"v", 1}, {"t", "traffic"}, {"seq", 1}, {"ac", Json::array({Aircraft()})}}.dump());
    Check(session.Apply(hello, 0, 1) && !session.Connected(0), "doctor hello never owns idle slot");
    Check(session.Apply(traffic, 1, 2), "traffic claims slot after doctor");
    Check(session.Apply(hello, 9, 3) && session.snapshot.size() == 1, "foreign hello does not clear traffic");
    Check(!session.Apply(clear, 9, 3), "foreign clear rejected");
    Check(!session.Apply(traffic, 9, 3), "foreign traffic rejected");
    Check(session.Apply(hello, 10, 2), "owner hello answered");
    Check(session.Apply(traffic, 11, 3), "hello does not postpone takeover or sequence reset");
    Check(session.Apply(clear, 12, 3) && session.snapshot.empty(), "owner clear accepted");
    Check(!session.Apply(traffic, 13, 2), "clear retains sender ownership");
    Check(session.Apply(clear, 22, 2), "clear can take over after inactivity");
    Check(!session.Connected(32), "ownership expires after clear");
}
void Claiming() {
    Session session;
    auto traffic5 = Parse(Json{{"v", 1}, {"t", "traffic"}, {"seq", 5},
                               {"ac", Json::array({Aircraft()})}}.dump());
    auto traffic0 = traffic5; traffic0.seq = 0;
    Check(session.Apply(traffic5, 0, 1), "first engine claims");
    // A foreign claim inside the 3.0 s keepalive window is refused.
    Check(!session.Claim(9, 2.5), "foreign claim inside grace window refused");
    // A restarted engine announces itself after the old owner goes quiet
    // (past 3.0 s): claim hands it the session and resets sequence.
    Check(session.Claim(2, 3.1), "claim succeeds after grace window");
    Check(session.Connected(3.1), "claim connects the new owner");
    Check(session.Apply(traffic0, 3.1, 2) && session.snapshot.size() == 1,
          "restarted sequence accepted after claim");
    Check(!session.Apply(traffic5, 3.1, 1), "old owner rejected after claim");
    // The owner's own hello is a no-op: it must not clear its snapshot.
    session.Claim(2, 3.5);
    Check(session.snapshot.size() == 1, "owner claim is a no-op");
    // A status probe's hello while the owner is still sending is not a
    // takeover: the snapshot and the ownership both stay.
    auto traffic6 = traffic5; traffic6.seq = 6;
    auto traffic7 = traffic5; traffic7.seq = 7;
    Check(session.Apply(traffic6, 4.0, 2), "owner's traffic still lands");
    Check(!session.Claim(3, 4.1), "probe's claim refused");
    Check(session.Apply(traffic7, 4.2, 2) && session.snapshot.size() == 1,
          "live owner survives a probe's claim");
    Check(!session.Apply(traffic7, 4.3, 3), "probe's traffic still refused");
    // Native lease expires independently of CSL traffic.
    session.TouchNative(2, 5.0);
    Check(!session.ExpireNative(14.9) && session.ExpireNative(15.0),
          "native lease expires after 10 s");
}
void Movement() {
    auto a = Parse(Json{{"v", 1}, {"t", "traffic"}, {"seq", 1}, {"ac", Json::array({Aircraft()})}}.dump()).aircraft.begin()->second;
    a.hdg = 359; Motion motion(a, 10);
    auto b = a; b.hdg = 1; b.lat += .01;
    motion.Update(b, 11);
    auto middle = motion.Sample(10.7);
    Check(std::abs(Delta(0, middle.hdg)) < .001, "heading wraps through north");
    Check(std::abs(middle.lat - (a.lat + .005)) < .00001, "position interpolation");
    auto projected = motion.Sample(12.2);
    Check(projected.lat > b.lat && std::abs(projected.alt - b.alt - 10) < .0001, "gs/vs extrapolation");
    Check(std::abs(motion.Sample(100).lat - motion.Sample(13.2).lat) < .00001, "extrapolation capped");
    b.ground = true; Check(Project(b, 2).alt == b.alt, "ground ignores VS");
    a.lon = 179.9; b.lon = -179.9; Motion dateLine(a, 0); dateLine.Update(b, 1);
    Check(std::abs(std::abs(dateLine.Sample(.7).lon) - 180) < .001, "date line wrap");
    a.lat = 0; Motion frequent(a, 0);
    for (int i = 1; i <= 10; ++i) { a.lat = i * .001; frequent.Update(a, i * .1); }
    Check(std::abs(frequent.Sample(1.05).lat - .0085) < .000001, "10 Hz buffered interpolation");
    a.lat = .011; frequent.Update(a, 1.1);
    Check(std::abs(frequent.Sample(1.1).lat - .009) < .000001, "new snapshot does not snap to previous tick");
    frequent.Update(a, 1.1);
    Check(std::isfinite(frequent.Sample(1.2).lat), "duplicate arrival timestamp");
    // A braking aeroplane is projected to its stop, not through it:
    // 20 kt bleeding off at 10 kt/s stops inside two seconds.
    AircraftState taxi{}; taxi.lat = 48; taxi.lon = 11; taxi.hdg = 90;
    taxi.gs = 20; taxi.ground = true;
    Motion braking(taxi, 0);
    auto slower = taxi; slower.gs = 10; slower.lat += .00002;
    braking.Update(slower, 1);
    auto stopped = braking.Sample(30);
    Check(stopped.gs > 0 && std::abs(stopped.lat - 48) < .0001
          && stopped.lon - 11 < .0004, "deceleration runs to the stop");
    // And a corner keeps turning through the render delay instead of
    // snapping straight, decaying toward a heading rather than past it.
    Motion turning(taxi, 0);
    auto bent = taxi; bent.hdg = 100; turning.Update(bent, 1);
    auto mid = turning.Sample(1.7);
    Check(Delta(bent.hdg, mid.hdg) > 1 && Delta(bent.hdg, mid.hdg) < 8,
          "turn continues, damped");
    Check(std::abs(Delta(90, Project(taxi, 1, 0, -20).hdg) + 12.642) < .5,
          "turn rate decays exponentially");
    // Pushback is the extreme case of heading and ground track parting:
    // the nose still points at the stand while the aircraft moves backwards.
    AircraftState pushing{}; pushing.lat = 48; pushing.lon = 11;
    pushing.hdg = 90; pushing.track = 270; pushing.hasTrack = true;
    pushing.gs = 6; pushing.ground = true;
    auto backwards = Project(pushing, 1.0);
    Check(backwards.lon < pushing.lon, "pushback extrapolates along track");
    Check(std::abs(Delta(90, backwards.hdg)) < .001,
          "pushback keeps the nose heading");
    // A nose correction is not a course correction: crosswind heading
    // changes must not slew an explicitly reported ground track.
    AircraftState crab{}; crab.lat = 48; crab.lon = 11;
    crab.hdg = 0; crab.track = 270; crab.hasTrack = true;
    crab.gs = 100; crab.ground = false;
    Motion crabbing(crab, 0);
    auto nose = crab; nose.hdg = 10;
    crabbing.Update(nose, 1);
    auto ahead = crabbing.Sample(2.0);
    Check(std::abs(Delta(270, ahead.track)) < .1,
          "heading trend does not rotate explicit track");
}
void Rotation() {
    AircraftState s{};
    s.type = "C172"; s.ground = false; s.gs = 110; s.beacon = true;
    auto piston = RotationFor(s, "L1P");
    Check(std::abs(piston.propRpm - 2400.0) < .001
          && std::abs(piston.engineRpm - 2400.0) < .001,
          "airborne piston propeller turns");
    auto turbo = RotationFor(s, "L2T");
    Check(std::abs(turbo.propRpm - 1600.0) < .001
          && std::abs(turbo.engineRpm - 10000.0) < .001,
          "airborne turboprop propeller turns");
    auto rotor = RotationFor(s, "H1T");
    Check(std::abs(rotor.propRpm - 450.0) < .001,
          "helicopter rotor uses rotor rpm");
    s.type = "GLID";
    Check(RotationFor(s, "").propRpm == 0.0, "glider has no engine animation");
    s.type = "C172"; s.ground = true; s.gs = 0; s.beacon = false;
    Check(RotationFor(s, "L1P").propRpm == 0.0, "parked propeller stopped");
    s.beacon = true; s.gs = 10;
    auto taxi = RotationFor(s, "L1P");
    Check(taxi.propRpm > 700.0 && taxi.propRpm < 1200.0,
          "ground piston idles above zero");
}
void Socket() {
    Udp server;
    int port = 49110;
    while (port < 49210 && !server.Open(port)) ++port;
    Check(port < 49210, "bind loopback");
    Udp duplicate; Check(!duplicate.Open(port), "duplicate port fails safely");
    std::string wire; sockaddr_in from{};
    Check(!server.Receive(wire, from), "nonblocking empty socket");
    auto client = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    sockaddr_in to{}; to.sin_family = AF_INET; to.sin_port = htons(static_cast<unsigned short>(port));
    to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    std::string hello = R"({"v":1,"t":"hello"})";
    sendto(client, hello.data(), static_cast<int>(hello.size()), 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
    bool received = false;
    for (int i = 0; i < 100 && !(received = server.Receive(wire, from)); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    Check(received && Parse(wire).kind == "hello", "UDP receive");
    server.Send("status", from);
#ifdef _WIN32
    DWORD timeout = 1000;
    setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout));
#else
    timeval timeout{1, 0}; setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
#endif
    char reply[32]{};
    Check(recv(client, reply, sizeof(reply), 0) == 6 && std::string(reply, 6) == "status", "source-address reply");
#ifdef _WIN32
    closesocket(client);
#else
    close(client);
#endif
    server.Close(); Check(server.Open(port), "clean socket reopen");
}
void ProtocolV2AndChunking() {
    auto dref = Parse(R"({"v":2,"t":"set_dref","path":"sim/cockpit2/radios/actuators/com1_frequency_hz_833","value":118100,"kind":"int"})");
    Check(dref.version == 2 && dref.kind == "set_dref" && dref.dref.hasScalar && dref.dref.value == 118100, "v2 set_dref scalar");
    auto arr = Parse(R"({"v":2,"t":"set_dref","path":"sim/foo/bar","values":[1,2,3],"index":4})");
    Check(arr.dref.values.size() == 3 && arr.dref.index == 4, "v2 set_dref array");
    auto cmd = Parse(R"({"v":2,"t":"cmd","path":"sim/radios/com1_standy_flip","action":"once"})");
    Check(cmd.cmd.action == "once", "v2 cmd");
    auto fms = Parse(R"({"v":2,"t":"fms_load","device":0,"fms":"I\n1100 Version\n"})");
    Check(fms.fmsLoad.device == 0 && fms.fmsLoad.fms.find("1100") != std::string::npos, "v2 fms_load");
    auto wx = Parse(R"({"v":2,"t":"weather_at","id":9,"lat":48.35,"lon":11.78,"alt_m":453})");
    Check(wx.weatherAt.id == 9 && std::abs(wx.weatherAt.lat - 48.35) < .001, "v2 weather_at");
    auto go = Parse(R"({"v":2,"t":"ground_op","op":"pushback_plan"})");
    Check(go.groundOp.op == "pushback_plan", "v2 ground_op");
    auto goDir = Parse(R"({"v":2,"t":"ground_op","op":"pushback_start","direction":"nose_left"})");
    Check(goDir.groundOp.op == "pushback_start" && goDir.groundOp.direction == "nose_left", "v2 ground_op direction");
    auto goHdg = Parse(R"({"v":2,"t":"ground_op","op":"pushback_start","direction":"nose_right","heading":255.0})");
    Check(std::abs(goHdg.groundOp.heading - 255.0) < .001, "v2 ground_op pushback heading");
    auto goId = Parse(R"({"v":2,"t":"ground_op","op":"pushback_stop","id":42})");
    Check(goId.groundOp.id == 42, "v2 ground_op request id");
    Reject([] { Parse(R"({"v":2,"t":"ground_op","op":"pushback_start","heading":361.0})"); });
    Reject([] { Parse(R"({"v":2,"t":"ground_op","op":"pushback_start","direction":"sideways"})"); });
    Reject([] { Parse(R"({"v":2,"t":"ground_op","op":"pushback_start","id":1.5})"); });
    auto split1 = SplitDrefIndex("sim/flightmodel/engine/ENGN_thro_use[2]", 0);
    Check(split1.first == "sim/flightmodel/engine/ENGN_thro_use" && split1.second == 2, "split [2]");
    auto split2 = SplitDrefIndex("sim/cockpit2/switches/beacon_on", 0);
    Check(split2.first == "sim/cockpit2/switches/beacon_on" && split2.second == 0, "scalar unsplit");
    auto ov = Parse(R"({"v":2,"t":"overlay","show":true,"freq":"118.100","station":"Munich Tower","lines":["Cleared for takeoff"],"actions":["Ready"]})");
    Check(ov.overlay.hasShow && ov.overlay.show && ov.overlay.lines.size() == 1 && ov.overlay.actions.size() == 1, "v2 overlay");
    Reject([] { Parse(R"({"v":2,"t":"ground_op","op":"bogus"})"); });
    Reject([] { Parse(R"({"v":2,"t":"cmd","path":"a/b","action":"hold"})"); });

    // Out-of-order and duplicate chunk reassembly
    ChunkReassembler reassembler;
    const std::string inner = R"({"v":2,"t":"hello","probe":true})";
    auto p2 = Parse(R"({"v":2,"t":"chunk","id":77,"i":1,"n":2,"d":)" + Json(inner.substr(15)).dump() + "}");
    auto p1 = Parse(R"({"v":2,"t":"chunk","id":77,"i":0,"n":2,"d":)" + Json(inner.substr(0, 15)).dump() + "}");
    std::string assembled;
    Check(!reassembler.Add(1, p2.chunk, 10.0, assembled), "first out-of-order chunk waits");
    Check(!reassembler.Add(1, p2.chunk, 10.5, assembled), "duplicate chunk ignored");
    Check(reassembler.Add(1, p1.chunk, 11.0, assembled), "second chunk completes payload");
    Check(assembled == inner && Parse(assembled).probe, "reassembled payload parses");
    Check(reassembler.PendingCount() == 0, "bucket cleared after completion");
}

void StickyRelease() {
    const std::string heading = "sim/operation/override/override_joystick_heading";
    Check(ReleasedBy(heading, heading, 0.0), "release drops its own latch");
    Check(ReleasedBy("sim/flightmodel2/controls/heading_ratio", heading, 0.0), "heading release drops direct rudder");
    Check(ReleasedBy("sim/joystick/yoke_heading_ratio", heading, 0.0), "heading release drops stick rudder");
    Check(!ReleasedBy("sim/flightmodel2/controls/heading_ratio", heading, 1.0), "latch keeps rudder");
    Check(!ReleasedBy("sim/joystick/yoke_pitch_ratio", heading, 0.0), "heading release leaves pitch");
    Check(ReleasedBy("sim/joystick/yoke_roll_ratio", "sim/operation/override/override_joystick", 0.0), "master release");
    Check(!ReleasedBy("sim/joystick/yoke_roll_ratio", "sim/joystick/yoke_heading_ratio", 0.0), "axis write is not a release");
    Check(!ReleasedBy("sim/joystick/yoke_roll_ratio", "sim/operation/override/override_throttles", 0.0), "lever release leaves stick");
}

int main() {
    try { StickyRelease(); Protocol(); FollowMePacket(); RouteAndMetar(); MatchPacket(); NativeRoster(); Ownership(); Claiming(); Movement(); Rotation(); Socket(); ProtocolV2AndChunking(); std::cout << "protocol, v2, chunking, ownership, snapshot lifecycle, motion, rotation and UDP tests passed\n"; }
    catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
