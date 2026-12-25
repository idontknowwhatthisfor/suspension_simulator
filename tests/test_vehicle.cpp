#include <filesystem>
#include <fstream>

#include "core/filter.hpp"
#include "core/scenario.hpp"
#include "core/telemetry.hpp"
#include "core/vehicle_loader.hpp"
#include "helpers.hpp"

using namespace susp;
using namespace susp::test;
using Catch::Approx;
using Catch::Matchers::ContainsSubstring;

namespace {

VehicleSpec vehicle(const std::string& text) {
  Diagnostics diag;
  const auto spec = loadVehicle(*YamlDocument::fromText(text, "test.yaml", diag), diag);
  INFO(diag.toString());
  REQUIRE(spec);
  return *spec;
}
VehicleSpec vehicleTemplate(const std::string& name) { return vehicle(templateText("vehicle", name)); }

ManeuverSpec maneuver(const std::string& text) {
  Diagnostics diag;
  const auto spec = loadManeuver(*YamlDocument::fromText(text, "test.yaml", diag), diag);
  INFO(diag.toString());
  REQUIRE(spec);
  return *spec;
}

std::string problems(const std::string& kind, const std::string& text) {
  Diagnostics diag;
  if (const auto doc = YamlDocument::fromText(text, "test.yaml", diag)) {
    if (kind == "vehicle") CHECK_FALSE(loadVehicle(*doc, diag));
    else CHECK_FALSE(loadManeuver(*doc, diag));
  }
  return diag.toString();
}

std::shared_ptr<const Terrain> ground(const std::string& text) {
  Diagnostics diag;
  auto t = Terrain::build(terrain(text), diag);
  INFO(diag.toString());
  REQUIRE(t);
  return t;
}

// Runs a maneuver to the end, recording every hundredth of a second.
struct Drive {
  std::unique_ptr<Run> run;
  std::unique_ptr<Telemetry> log;
  double scraping = 0;

  double last(const std::string& channel) const { return log->find(channel)->values.back(); }
  // Average over the last `seconds`.
  double settled(const std::string& channel, double seconds = 0.5) const {
    const auto& v = log->find(channel)->values;
    const size_t n = static_cast<size_t>(seconds * 100);
    REQUIRE(v.size() >= n);
    double sum = 0;
    for (size_t i = v.size() - n; i < v.size(); ++i) sum += v[i];
    return sum / static_cast<double>(n);
  }
  double most(const std::string& channel) const {
    const auto& v = log->find(channel)->values;
    return *std::max_element(v.begin(), v.end());
  }
  double least(const std::string& channel) const {
    const auto& v = log->find(channel)->values;
    return *std::min_element(v.begin(), v.end());
  }
};

Drive drive(const VehicleSpec& v, const std::string& m, std::shared_ptr<const Terrain> t = nullptr,
            Scenario::Options options = {}) {
  const Scenario s(v, maneuver(m), std::move(t), options);
  Drive d;
  d.run = s.start();
  d.log = std::make_unique<Telemetry>(d.run->simulation(), d.run->driver());
  for (int i = 1; !s.finished(d.run->simulation()); ++i) {
    d.run->step();
    if (d.run->simulation().bodyContact() > 0) d.scraping += options.timeStep;
    if (i % 10 == 0) d.log->sample();
  }
  return d;
}

double totalMass(const Simulation& s) {
  double m = 0;
  for (const auto& b : s.assembly().system.bodies()) m += b.mass;
  return m;
}
Vec3 centreOfMass(const Simulation& s) {
  Vec3 c = Vec3::Zero();
  const auto& bodies = s.assembly().system.bodies();
  for (size_t i = 0; i < bodies.size(); ++i) c += bodies[i].mass * s.state().poses[i].p;
  return c / totalMass(s);
}

}  // namespace

TEST_CASE("vehicle and maneuver templates load without a complaint") {
  REQUIRE(templateNames("vehicle").size() >= 4);
  REQUIRE(templateNames("maneuver").size() >= 6);
  for (const auto& t : embeddedTemplates()) {
    INFO(t.kind << " " << t.name);
    Diagnostics diag;
    const auto doc = YamlDocument::fromText(t.text, t.name, diag);
    REQUIRE(doc);
    if (t.kind == "vehicle") CHECK(loadVehicle(*doc, diag));
    if (t.kind == "maneuver") CHECK(loadManeuver(*doc, diag));
    INFO(diag.toString());
    CHECK(diag.all().empty());
  }
}

TEST_CASE("mistakes in vehicle and maneuver files are explained") {
  const std::string car = templateText("vehicle", "hatchback");
  CHECK_THAT(problems("vehicle", edited(car, "suspension: macpherson", "suspension: macphersen")),
             ContainsSubstring("no built-in suspension called 'macphersen' (did you mean 'macpherson'?)"));
  CHECK_THAT(problems("vehicle", edited(car, "x: -2550, ", "x: -2550, steered: true, ")),
             ContainsSubstring("its suspension cannot steer"));
  CHECK_THAT(problems("vehicle", edited(car, "com: [-1180, 0, 550]", "com: [-3180, 0, 550]")),
             ContainsSubstring("the chassis would tip over"));
  CHECK_THAT(problems("vehicle", edited(car, "drive_share: 1, ", "")),
             ContainsSubstring("the engine drives nothing"));
  CHECK_THAT(problems("vehicle", edited(car, "name: rear, ", "name: front,")),
             ContainsSubstring("this name is already used"));
  CHECK_THAT(problems("maneuver", "speed: 10\nsteer: [[1, 0], [0.5, 1]]"),
             ContainsSubstring("the times in 'steer' must increase"));
  CHECK_THAT(problems("maneuver", "speed: 10\nbrake: 1.5"), ContainsSubstring("must be from 0 to 1"));
  CHECK_THAT(problems("maneuver", "steer: 0"), ContainsSubstring("missing 'speed'"));
  CHECK_THAT(problems("maneuver", "speed: [[0, 5], [2, 9]]\nbrake: 0"),
             ContainsSubstring("a list of speeds already decides the pedals"));
  CHECK_THAT(problems("maneuver", "speed: [[0, 5], [2, -9]]"), ContainsSubstring("must be from 0 to 100"));
  CHECK_THAT(problems("vehicle", car + "sensors: {name: seat, at: [0, 0, 0]}\n"), ContainsSubstring("'sensors' must be a list"));
  CHECK_THAT(problems("vehicle", car + "sensors: [{name: my seat, at: [0, 0, 0]}]\n"), ContainsSubstring("not a usable name"));
  CHECK_THAT(problems("vehicle", car + "sensors: [{name: body, at: [0, 0, 0]}]\n"), ContainsSubstring("this name is already used"));
  CHECK_THAT(problems("vehicle", car + "sensors: [{name: seat}]\n"), ContainsSubstring("missing 'at'"));
}

TEST_CASE("an axle can have other tires than its suspension file") {
  const std::string car = templateText("vehicle", "hatchback");
  const VehicleSpec v = vehicle(edited(car, "{name: rear, ", "{name: rear, tire: {preset: race_slick, friction: 1.5}, "));
  CHECK(v.axles[0].suspension.wheel.tire.name == "road_default");
  CHECK(v.axles[1].suspension.wheel.tire.name == "race_slick");
  CHECK(v.axles[1].suspension.wheel.tire.friction == 1.5);
  CHECK_THAT(problems("vehicle", edited(car, "{name: rear, ", "{name: rear, tire: race_slik, ")),
             ContainsSubstring("did you mean 'race_slick'?"));
}

TEST_CASE("a vehicle can use suspension files of its own") {
  const auto folder = std::filesystem::temp_directory_path() / "susp_sim_vehicle_test";
  std::filesystem::create_directories(folder);
  std::ofstream(folder / "mine.yaml") << templateText("suspension", "macpherson");
  std::ofstream(folder / "car.yaml") << edited(templateText("vehicle", "hatchback"),
                                               "suspension: macpherson, ", "suspension: mine.yaml, ");
  Diagnostics diag;
  const auto spec = loadVehicle(*YamlDocument::fromFile((folder / "car.yaml").string(), diag), diag);
  INFO(diag.toString());
  REQUIRE(spec);
  CHECK(spec->axles[0].suspension.name == "front_macpherson");
  std::filesystem::remove_all(folder);
}

TEST_CASE("the axles share the weight by leverage") {
  for (const auto& name : templateNames("vehicle")) {
    INFO(name);
    const VehicleSpec v = vehicleTemplate(name);
    Simulation s(buildVehicle(v), std::make_shared<FlatGround>());
    REQUIRE(s.settle().converged);
    const double weight = totalMass(s) * kGravity, com = centreOfMass(s).x();
    const auto axleX = [&](size_t wheel) { return s.wheels()[wheel].contact.point.x(); };
    const double front = weight * (com - axleX(2)) / (axleX(0) - axleX(2));
    CHECK(s.wheels()[0].load + s.wheels()[1].load == Approx(front).epsilon(1e-6));
    CHECK(s.wheels()[2].load + s.wheels()[3].load == Approx(weight - front).epsilon(1e-6));
    // The car sits level and near its design height.
    const Vec3 angles = chassisAngles(s);
    CHECK(std::abs(angles.y()) < 0.5 * kDeg);
    CHECK(std::abs(angles.x()) < 0.1 * kDeg);
  }
}

TEST_CASE("a car left alone runs straight and stays symmetric") {
  // Only symmetric cars: a Panhard bar really does pull to one side.
  for (const char* name : {"sports_sedan", "hatchback", "formula"}) {
    INFO(name);
    const Drive d = drive(vehicleTemplate(name), "speed: 20\nsteer: 0\nduration: 5");
    CHECK(std::abs(d.last("y_m")) < 1e-6);
    CHECK(std::abs(d.last("heading_deg")) < 1e-6);
    CHECK(d.last("front_left_load_N") == Approx(d.last("front_right_load_N")).epsilon(1e-6));
    CHECK(d.last("rear_left_travel_mm") == Approx(d.last("rear_right_travel_mm")).margin(1e-6));
    CHECK(d.settled("speed_kmh") == Approx(72).epsilon(0.01));  // the driver holds the speed
  }
}

TEST_CASE("left and right turns are mirror images") {
  for (const char* name : {"sports_sedan", "hatchback"}) {
    INFO(name);
    const Drive left = drive(vehicleTemplate(name), "speed: 15\nsteer: [[0.5, 0], [0.7, 0.2]]\nduration: 4");
    const Drive right = drive(vehicleTemplate(name), "speed: 15\nsteer: [[0.5, 0], [0.7, -0.2]]\nduration: 4");
    CHECK(left.last("y_m") > 1);
    CHECK(left.settled("yaw_rate_degps") > 3);
    CHECK(left.settled("roll_deg") > 0.1);  // it leans out of the corner, to the right
    CHECK(right.last("y_m") == Approx(-left.last("y_m")).epsilon(1e-4));
    CHECK(right.last("x_m") == Approx(left.last("x_m")).epsilon(1e-4));
    CHECK(right.last("roll_deg") == Approx(-left.last("roll_deg")).epsilon(1e-3));
    CHECK(right.last("front_left_load_N") == Approx(left.last("front_right_load_N")).epsilon(1e-3));
    CHECK(right.last("rear_right_travel_mm") == Approx(left.last("rear_left_travel_mm")).epsilon(1e-3));
  }
}

TEST_CASE("steady cornering obeys the laws of motion") {
  const Drive d = drive(vehicleTemplate("sports_sedan"), "speed: 18\nsteer: [[0.5, 0], [0.8, 0.15]]\nduration: 10");
  const Simulation& s = d.run->simulation();
  const double v = d.settled("speed_kmh") / 3.6, turning = d.settled("yaw_rate_degps") * kDeg;
  const double sideways = d.settled("accel_y_g") * kGravity;
  CHECK(sideways > 3);
  CHECK(sideways == Approx(v * turning).epsilon(0.02));

  // The tires supply the whole sideways force...
  double grip = 0;
  Vec3 aside = s.state().poses[0].R.col(1);
  aside.z() = 0;
  aside.normalize();
  for (const auto& w : s.wheels()) grip += w.force.dot(aside);
  const double m = totalMass(s);
  CHECK(grip == Approx(m * sideways).epsilon(0.03));
  // ...and the outer wheels take over load equal to force x height / track.
  double transfer = 0, momentArm = 0;
  for (size_t axle : {0u, 2u}) {
    const double shift = 0.5 * (s.wheels()[axle + 1].load - s.wheels()[axle].load);
    transfer += shift;
    momentArm += shift * (s.wheels()[axle].contact.point - s.wheels()[axle + 1].contact.point).norm();
  }
  CHECK(transfer > 1000);
  // The body also leans outwards, which moves its weight sideways a little.
  const Vec3 com = centreOfMass(s);
  double middle = 0;
  for (const auto& w : s.wheels()) middle += 0.25 * w.contact.point.dot(aside);
  const double lean = m * kGravity * (middle - com.dot(aside));
  CHECK(momentArm == Approx(m * sideways * com.z() + lean).epsilon(0.03));
}

TEST_CASE("a stiffer front anti-roll bar moves load transfer to the front") {
  const auto transferShare = [](double bar) {
    VehicleSpec v = vehicleTemplate("sports_sedan");
    for (auto& f : v.axles[0].suspension.forces) {
      if (f.type == ForceType::AntiRollBar) f.stiffness = bar;
    }
    const Drive d = drive(v, "speed: 18\nsteer: [[0.5, 0], [0.8, 0.12]]\nduration: 6");
    const auto& w = d.run->simulation().wheels();
    const double front = w[1].load - w[0].load, rear = w[3].load - w[2].load;
    return std::pair(front / (front + rear), d.settled("yaw_rate_degps"));
  };
  const auto soft = transferShare(5000), stiff = transferShare(60000);
  CHECK(stiff.first > soft.first + 0.05);
  CHECK(stiff.second < soft.second);  // which makes the car turn less: understeer
}

TEST_CASE("braking obeys the laws of motion") {
  const Drive d = drive(vehicleTemplate("sports_sedan"),
                        "speed: 25\nthrottle: 0\nsteer: 0\nbrake: [[0.5, 0], [0.7, 0.4]]\nduration: 2.5");
  const Simulation& s = d.run->simulation();
  const double slowing = -d.settled("accel_x_g") * kGravity;
  CHECK(slowing > 3);
  // Brake torque / wheel radius = mass x deceleration, counting the wheels'
  // own spin and rolling resistance.
  double push = 0, spinning = 0, resistance = 0;
  for (size_t i = 0; i < 4; ++i) {
    const WheelSpec& w = s.assembly().wheels[i].spec;
    const double r = w.radius - s.wheels()[i].contact.depth;
    push += s.controls.brake[i] / r;
    spinning += w.spinInertia / (r * r);
    resistance += w.tire.rollingResistance * s.wheels()[i].load;
  }
  const double m = totalMass(s);
  CHECK(slowing == Approx((push + resistance) / (m + spinning)).epsilon(0.02));
  // The nose dives and the front wheels gain load = m a h / wheelbase.
  CHECK(d.settled("pitch_deg") > 0.3);
  const double front = s.wheels()[0].load + s.wheels()[1].load;
  const double wheelbase = s.wheels()[0].contact.point.x() - s.wheels()[2].contact.point.x();
  const Vec3 com = centreOfMass(s);
  const double still = m * kGravity * (com.x() - s.wheels()[2].contact.point.x()) / wheelbase;
  CHECK(front - still == Approx(m * slowing * com.z() / wheelbase).epsilon(0.05));
}

TEST_CASE("the driver keeps to a list of speeds, using all the engine has") {
  const VehicleSpec v = vehicleTemplate("sports_sedan");
  // At 30 m/s only half of the engine's peak torque is left.
  const std::string plan = "speed: [[0, 20], [1, 20], [8, 30], [10, 30], [13, 15], [14, 15]]\nsteer: 0";
  const Drive d = drive(v, plan);
  CHECK(d.run->simulation().state().time == Approx(14));
  const auto speedAt = [&](double t) { return d.log->find("speed_kmh")->values[static_cast<size_t>(100 * t)] / 3.6; };
  CHECK(speedAt(4.5) == Approx(25).margin(0.3));
  CHECK(speedAt(9) == Approx(30).margin(0.3));
  CHECK(speedAt(11.5) == Approx(22.5).margin(0.3));
  // A speed given for the whole run replaces the list.
  Scenario::Options o;
  o.speed = 12;
  o.duration = 3;
  CHECK(drive(v, plan, nullptr, o).last("speed_kmh") == Approx(43.2).epsilon(0.01));
}

TEST_CASE("the filter of a sensor passes slow signals and stops fast ones") {
  constexpr double h = 0.001;
  const auto gain = [&](double cutoff, double frequency) {
    LowPass filter(cutoff, h);
    double most = 0;
    for (int i = 0; i < 4000; ++i) {
      const double out = filter.next(std::sin(2 * kPi * frequency * i * h));
      if (i > 2000) most = std::max(most, std::abs(out));
    }
    return most;
  };
  // Four poles: 1 / sqrt(1 + (f / cutoff)^8), with the frequency scale bent a
  // little by the time step.
  const auto theory = [&](double cutoff, double f) {
    return 1 / std::sqrt(1 + std::pow(std::tan(kPi * f * h) / std::tan(kPi * cutoff * h), 8));
  };
  CHECK(gain(30, 3) == Approx(1).epsilon(1e-3));
  CHECK(gain(30, 30) == Approx(std::sqrt(0.5)).epsilon(1e-3));
  for (double f : {15.0, 25.0, 40.0, 60.0, 120.0}) CHECK(gain(30, f) == Approx(theory(30, f)).epsilon(0.01));
  CHECK(gain(0, 50) == Approx(1).epsilon(1e-3));     // no filter
  CHECK(gain(2000, 50) == Approx(1).epsilon(1e-3));  // too fast to matter
}

TEST_CASE("sensors feel the movement of their own place on the body") {
  VehicleSpec v = vehicleTemplate("sports_sedan");
  v.sensors = {{"middle", v.com, 0}, {"nose", v.com + Vec3(2, 0.5, 0.3), 0}, {"seat", v.com + Vec3(0.4, 0.4, 0), 30}};
  const Scenario s(v, maneuver("speed: 12"), ground("size: {length: 60, width: 10}\nlayers:\n"
                   "  - {type: bump, x: 8, length: 1, height: 0.06, y: 1, width: 2}\n"), {});
  const auto run = s.start();
  const Simulation& sim = run->simulation();
  const int body = sim.assembly().chassis;
  const auto velocity = [&](const Vec3& place) {  // of a point `place` from the centre of mass
    const Pose& p = sim.state().poses[static_cast<size_t>(body)];
    return (sim.linearVelocity(body) + sim.angularVelocity(body).cross(p.R * place)).z();
  };
  double before = velocity(Vec3(2, 0.5, 0.3)), most = 0, error = 0;
  LowPass filter(30, sim.timeStep());
  for (int i = 0; i < 1200; ++i) {
    run->step();
    const double now = velocity(Vec3(2, 0.5, 0.3));
    CHECK(sim.sensors()[0] == Approx(sim.acceleration(body).z()).margin(1e-9));
    error = std::max(error, std::abs(sim.sensors()[1] - (now - before) / sim.timeStep()));
    most = std::max(most, std::abs(sim.sensors()[1]));
    const double raw = sim.acceleration(sim.assembly().sensors[2].at).z();
    CHECK(sim.sensors()[2] == Approx(filter.next(raw)).margin(1e-9));
    before = now;
  }
  CHECK(most > 3);  // m/s^2
  CHECK(error < 0.01 * most);
  const Telemetry log(sim, run->driver());
  REQUIRE(log.find("nose_accel_z_g"));
  CHECK(log.find("nose_accel_z_g")->measure == log.find("body_accel_z_g")->measure);
}

TEST_CASE("the surface limits how fast a car can stop") {
  const std::string stop = "speed: 15\nthrottle: 0\nsteer: 0\nbrake: [[0.3, 0], [0.4, 1]]\nduration: 2";
  const auto strip = [](const std::string& grip) {
    return ground("size: {length: 200, width: 10}\ndefault_surface: {friction: " + grip + "}\nlayers: []\n");
  };
  const Drive dry = drive(vehicleTemplate("hatchback"), stop, strip("0.9"));
  const Drive ice = drive(vehicleTemplate("hatchback"), stop, strip("0.1"));
  CHECK(-dry.least("accel_x_g") > 0.6);
  CHECK(-dry.least("accel_x_g") < 1.05);
  CHECK(-ice.settled("accel_x_g") > 0.05);
  CHECK(-ice.settled("accel_x_g") < 0.115);
}

TEST_CASE("the engine accelerates the car until power runs out") {
  VehicleSpec v = vehicleTemplate("off_roader");
  const Drive d = drive(v, "speed: 0\nthrottle: [[0.2, 0], [0.4, 0.5]]\nbrake: 0\nsteer: 0\nduration: 3");
  const Simulation& s = d.run->simulation();
  double push = 0, spinning = 0, resistance = 0;
  for (size_t i = 0; i < 4; ++i) {
    const WheelSpec& w = s.assembly().wheels[i].spec;
    const double r = w.radius - s.wheels()[i].contact.depth;
    push += s.controls.drive[i] / r;
    spinning += w.spinInertia / (r * r);
    resistance += w.tire.rollingResistance * s.wheels()[i].load;
  }
  CHECK(d.settled("accel_x_g", 0.2) * kGravity ==
        Approx((push - resistance) / (totalMass(s) + spinning)).epsilon(0.03));
  // Full throttle at speed: force x speed cannot exceed the engine's power.
  const Drive fast = drive(v, "speed: 35\nthrottle: 1\nbrake: 0\nsteer: 0\nduration: 2");
  const double power = totalMass(fast.run->simulation()) * fast.settled("accel_x_g") * kGravity * 35;
  CHECK(power < 1.02 * v.maxPower);
  CHECK(power > 0.7 * v.maxPower);
}

TEST_CASE("brakes hold a parked car on a hill") {
  const auto hill = ground("size: {length: 60, width: 10}\nstart_x: 30\nlayers:\n  - {type: slope, x: 5, length: 50, angle: 12}\n");
  for (const char* name : {"sports_sedan", "off_roader"}) {
    INFO(name);
    const Drive d = drive(vehicleTemplate(name), "speed: 0\nthrottle: 0\nbrake: 1\nsteer: 0\nduration: 6", hill);
    const auto& x = d.log->find("x_m")->values;
    CHECK(std::abs(x.back() - x[x.size() / 2]) < 0.001);  // m, over the last three seconds
    CHECK(std::abs(d.last("speed_kmh")) < 0.01);
  }
  // Without brakes it rolls away backwards.
  const Drive rolling = drive(vehicleTemplate("sports_sedan"), "speed: 0\nthrottle: 0\nbrake: 0\nsteer: 0\nduration: 2", hill);
  CHECK(rolling.last("speed_kmh") < -10);
}

namespace {

void driveEverywhere(const std::string& name, const std::vector<std::string>& places) {
  for (const auto& where : places) {
    INFO(name << " on " << where);
    const bool trail = where == "off_road";
    Scenario::Options o;
    o.duration = trail ? 20 : 7;
    const Drive d = drive(vehicleTemplate(name), trail ? "speed: 5" : "speed: 12",
                          ground(templateText("terrain", where)), o);
    const Simulation& s = d.run->simulation();
    CHECK_FALSE(Scenario::rolledOver(s));
    CHECK(std::abs(d.last("y_m")) < 1.0);  // the driver kept it on the road
    CHECK(d.last("x_m") > (where == "skid_pad" ? 170 : 75));
    CHECK(s.jointError() < 1e-6);
  }
}
const std::vector<std::string> kRoads{"rough_road", "speed_bumps", "washboard", "skid_pad"};

}  // namespace

// Separate cases, so they can run at the same time.
TEST_CASE("the sports sedan copes with every road") { driveEverywhere("sports_sedan", kRoads); }
TEST_CASE("the hatchback copes with every road") { driveEverywhere("hatchback", kRoads); }
TEST_CASE("the off-roader copes with every road") { driveEverywhere("off_roader", kRoads); }
TEST_CASE("the off-roader copes with the trail") { driveEverywhere("off_roader", {"off_road"}); }
TEST_CASE("the sports sedan copes with the trail") { driveEverywhere("sports_sedan", {"off_road"}); }
TEST_CASE("the racing car copes with smooth ground") { driveEverywhere("formula", {"skid_pad"}); }

TEST_CASE("a reckless swerve rolls a tall car, and the run stops") {
  VehicleSpec v = vehicleTemplate("off_roader");
  v.com.z() = 1.5;  // a very top-heavy load
  const Drive d = drive(v, "speed: 22\nsteer: [[0.5, 0], [0.8, 0.8], [1.6, -0.8]]\nduration: 8");
  CHECK(Scenario::rolledOver(d.run->simulation()));
  CHECK(d.run->simulation().state().time < 7.9);
}

TEST_CASE("the body lands on the ground instead of falling through it") {
  Scenario::Options o;
  o.drop = 1.5;
  const Drive d = drive(vehicleTemplate("hatchback"), "speed: 0\nbrake: 1\nsteer: 0\nduration: 6", nullptr, o);
  CHECK(d.scraping > 0);
  CHECK(d.least("body_height_mm") > -300);
  CHECK(std::abs(d.last("body_height_mm")) < 60);
}
