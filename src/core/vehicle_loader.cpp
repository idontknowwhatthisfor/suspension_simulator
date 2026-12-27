#include "core/vehicle_loader.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <set>

#include "core/assembly.hpp"
#include "core/mobility.hpp"
#include "core/suspension_loader.hpp"
#include "core/templates.hpp"

namespace susp {

double Schedule::at(double time) const {
  if (constant) return *constant;
  if (time <= points.x.front()) return points.y.front();
  if (time >= points.x.back()) return points.y.back();
  return points.value(time);
}

double Schedule::slopeAt(double time) const {
  if (constant || time < points.x.front() || time >= points.x.back()) return 0;
  return points.slope(time);
}

namespace {

std::optional<SuspensionSpec> openSuspension(MapReader& map, const std::string& vehicleFile,
                                             Diagnostics& diag) {
  const std::string name = map.requireText("suspension");
  if (name.empty()) return std::nullopt;
  const std::filesystem::path path = std::filesystem::path(vehicleFile).parent_path() / name;
  std::error_code ec;
  std::optional<YamlDocument> doc;
  if (std::filesystem::is_regular_file(path, ec)) {
    doc = YamlDocument::fromFile(path.string(), diag);
  } else if (const Template* t = findTemplate("suspension", name)) {
    doc = YamlDocument::fromText(t->text, "template:" + name, diag);
  } else {
    map.errorAt("suspension", "there is no file '" + path.string() + "', and no built-in suspension called '" +
                                  name + "'" + didYouMean(name, templateNames("suspension")));
    return std::nullopt;
  }
  auto spec = doc ? loadSuspension(*doc, diag) : std::nullopt;
  if (spec) {
    const Assembly fixed = buildFixedChassis(*spec);
    judgeMobility(fixed, analyseMobility(fixed), doc->name, diag);
  }
  return spec;
}

Mat3 readInertia(MapReader& map) {
  const YAML::Node node = map.child("inertia");
  const bool full = node.IsDefined() && node.IsSequence() && node.size() == 6;
  const auto v = map.numbers("inertia", full ? 6 : 3, true);
  if (!v) return Mat3::Identity();
  Mat3 inertia = Vec3((*v)[0], (*v)[1], (*v)[2]).asDiagonal();
  if (full) {
    inertia(0, 1) = inertia(1, 0) = (*v)[3];
    inertia(0, 2) = inertia(2, 0) = (*v)[4];
    inertia(1, 2) = inertia(2, 1) = (*v)[5];
  }
  if (Eigen::SelfAdjointEigenSolver<Mat3>(inertia).eigenvalues().minCoeff() <= 0) {
    map.errorAt("inertia", "'inertia' values must be greater than zero");
  }
  return inertia;
}

bool readLocked(MapReader& map, const std::string& key) {
  const std::string value = map.text(key, "open");
  if (value != "open" && value != "locked") map.errorAt(key, "'" + key + "' must be open or locked");
  return value == "locked";
}

void readSensors(MapReader& root, VehicleSpec& v, Diagnostics& diag) {
  if (!root.has("sensors")) return;
  const YAML::Node list = root.child("sensors");
  if (!list.IsSequence()) {
    root.errorAt("sensors", "'sensors' must be a list, e.g. - {name: driver_seat, at: [-1200, 400, 500]}");
    return;
  }
  std::set<std::string> names{"body"};  // whose acceleration is always recorded
  int index = 0;
  for (const auto& node : list) {
    MapReader map(node, "sensor " + std::to_string(++index), v.file, diag);
    if (!map.valid()) continue;
    SensorSpec s;
    s.name = map.requireText("name");
    if (!s.name.empty()) {
      map.rename("sensor '" + s.name + "'");
      if (!isUsableName(s.name)) {
        map.errorAt("name", "'" + s.name + "' is not a usable name (use letters, digits, _ and -)");
      } else if (!names.insert(s.name).second) {
        map.errorAt("name", "this name is already used");
      }
    }
    if (const auto at = map.vec3("at", true)) s.at = *at * kMm;
    s.filter = map.number("filter", 0, Range::Positive);
    map.finish();
    v.sensors.push_back(s);
  }
}

}  // namespace

std::optional<VehicleSpec> loadVehicle(const YamlDocument& doc, Diagnostics& diag) {
  const int errorsBefore = diag.errorCount();
  VehicleSpec v;
  v.file = doc.name;
  MapReader root(doc.root, "vehicle file", doc.name, diag);
  readHeader(root, "vehicle");
  v.name = root.text("name", "vehicle");

  if (root.has("chassis")) {
    MapReader c(root.child("chassis"), "chassis", doc.name, diag);
    v.mass = c.requireNumber("mass", "kg", Range::Positive);
    if (const auto com = c.vec3("com", true)) v.com = *com * kMm;
    v.inertia = readInertia(c);
    c.finish();
  } else {
    root.error("missing 'chassis', e.g. chassis: {mass: 1200, com: [-1300, 0, 540], inertia: [450, 1800, 2000]}");
  }

  const YAML::Node axles = root.child("axles");
  if (!axles.IsDefined() || !axles.IsSequence() || axles.size() == 0) {
    root.errorAt("axles", "'axles' must be a list with at least one axle");
  } else {
    std::set<std::string> names;
    int index = 0;
    for (const auto& node : axles) {
      MapReader map(node, "axle " + std::to_string(++index), doc.name, diag);
      if (!map.valid()) continue;
      AxleSpec axle;
      axle.name = map.requireText("name");
      if (!axle.name.empty()) map.rename("axle '" + axle.name + "'");
      if (!names.insert(axle.name).second) map.errorAt("name", "this name is already used");
      axle.x = map.requireNumber("x", "mm, 0 for the front axle and negative behind it") * kMm;
      const bool steered = map.boolean("steered", false);
      const double ratio = map.number("steer_ratio", 1);
      if (map.has("steer_ratio") && !steered) {
        map.errorAt("steer_ratio", "'steer_ratio' has no effect without steered: true");
      }
      axle.steerRatio = steered ? ratio : 0;
      axle.driveShare = map.number("drive_share", 0, Range::NonNegative);
      axle.brakeShare = map.number("brake_share", 1.0 / static_cast<double>(axles.size()), Range::NonNegative);
      axle.locked = readLocked(map, "differential");
      if (auto s = openSuspension(map, doc.name, diag)) {
        axle.suspension = std::move(*s);
        if (axle.locked && !axle.suspension.mirror) {
          map.errorAt("differential", "an axle with a single wheel has no differential to lock");
        }
        if (map.has("tire")) axle.suspension.wheel.tire = readTire(map.child("tire"), doc.name, diag);
        const bool canSteer = std::any_of(axle.suspension.joints.begin(), axle.suspension.joints.end(),
                                          [](const JointSpec& j) { return j.steer; });
        if (steered && !canSteer) {
          map.errorAt("steered", "its suspension cannot steer (none of its links has steer: true)");
        }
        v.axles.push_back(std::move(axle));
      }
      map.finish();
    }
  }
  // Shares are relative: 2 and 1 means two thirds and one third.
  double drive = 0, brake = 0;
  for (const auto& a : v.axles) drive += a.driveShare, brake += a.brakeShare;
  for (auto& a : v.axles) {
    a.driveShare = drive > 0 ? a.driveShare / drive : 0;
    a.brakeShare = brake > 0 ? a.brakeShare / brake : 0;
  }

  if (root.has("steering")) {
    MapReader s(root.child("steering"), "steering", doc.name, diag);
    v.rackTravel = s.requireNumber("rack_travel", "mm each way", Range::Positive) * kMm;
    s.finish();
  }
  if (root.has("engine")) {
    MapReader e(root.child("engine"), "engine", doc.name, diag);
    v.maxDriveTorque = e.requireNumber("max_wheel_torque", "N m, all driven wheels together", Range::Positive);
    v.maxPower = e.requireNumber("max_power", "W", Range::Positive);
    v.topSpeed = e.number("top_speed", v.topSpeed, Range::Positive);
    if (e.has("top_speed") && v.topSpeed > 100) {
      e.errorAt("top_speed", "'top_speed' is in m/s, up to 100; divide km/h by 3.6");
    }
    if (drive <= 0) e.error("no axle has a 'drive_share', so the engine drives nothing");
    v.centerLocked = readLocked(e, "center_differential");
    const auto driven = std::count_if(v.axles.begin(), v.axles.end(), [](const AxleSpec& a) { return a.driveShare > 0; });
    if (v.centerLocked && driven == 1) {
      e.errorAt("center_differential", "it joins driven axles, but only one has a 'drive_share'");
    }
    e.finish();
  }
  if (root.has("brakes")) {
    MapReader b(root.child("brakes"), "brakes", doc.name, diag);
    v.maxBrakeTorque = b.requireNumber("max_wheel_torque", "N m, all wheels together", Range::Positive);
    b.finish();
  }

  // Body outline: by default a car-like box around the wheels.
  double front = 0, rear = 0, halfTrack = 0.5, wheelTop = 0.6;
  if (!v.axles.empty()) front = rear = v.axles[0].x;
  for (const auto& a : v.axles) {
    front = std::max(front, a.x);
    rear = std::min(rear, a.x);
    const WheelSpec& w = a.suspension.wheel;
    halfTrack = std::max(halfTrack, std::abs(a.suspension.points.at(w.center).y()) - 0.5 * w.width);
    wheelTop = std::max(wheelTop, 2 * w.radius);
  }
  v.bodySize = Vec3(front - rear + 1.6, 1.9 * halfTrack, 2.1 * wheelTop);
  v.bodyFront = front + 0.8;
  v.clearance = 0.27 * wheelTop;
  if (root.has("body")) {
    MapReader b(root.child("body"), "body", doc.name, diag);
    if (const auto size = b.vec3("size", false)) {
      if (size->minCoeff() <= 0) b.errorAt("size", "'size' must be [length, width, height], all above zero");
      v.bodyFront = front + 0.5 * (size->x() * kMm - (front - rear));
      v.bodySize = *size * kMm;
    }
    if (b.has("front_overhang")) v.bodyFront = front + b.number("front_overhang", 800) * kMm;
    v.clearance = b.number("clearance", v.clearance / kMm, Range::Positive) * kMm;
    v.skidPlate = b.boolean("skid_plate", false);
    const std::string style = b.text("style", "car");
    if (style != "car" && style != "buggy") b.errorAt("style", "'style' must be car or buggy");
    v.buggy = style == "buggy";
    b.finish();
  }
  readSensors(root, v, diag);
  root.finish();

  if (diag.errorCount() != errorsBefore) return std::nullopt;
  // A vehicle must stand up by itself.
  if (v.axles.size() == 1) {
    diag.error(doc.name, 0, "a vehicle needs at least two axles to stand up; run a single axle's suspension "
                            "file on its own instead");
    return std::nullopt;
  }
  if (v.com.x() >= front || v.com.x() <= rear) {
    diag.error(doc.name, 0, "the chassis would tip over: its centre of mass (x = " +
                                std::to_string(static_cast<int>(std::lround(v.com.x() / kMm))) +
                                " mm) is not between the axles");
    return std::nullopt;
  }
  return v;
}

namespace {

std::optional<Schedule> readSchedule(MapReader& map, const std::string& key, double low, double high) {
  if (!map.has(key)) return std::nullopt;
  const YAML::Node node = map.child(key);
  const std::string range = "from " + std::to_string(static_cast<int>(low)) + " to " +
                            std::to_string(static_cast<int>(high));
  const auto inRange = [&](double v) {
    if (v >= low && v <= high) return true;
    map.errorAt(key, "'" + key + "' values must be " + range);
    return false;
  };
  Schedule s;
  if (const auto constant = parseNumber(node)) {
    if (!inRange(*constant)) return std::nullopt;
    s.constant = *constant;
    return s;
  }
  bool ok = node.IsSequence() && node.size() > 0;
  if (ok) {
    for (const auto& row : node) {
      const auto t = row.IsSequence() && row.size() == 2 ? parseNumber(row[0]) : std::nullopt;
      const auto v = row.IsSequence() && row.size() == 2 ? parseNumber(row[1]) : std::nullopt;
      if (!t || !v) {
        ok = false;
        break;
      }
      if (!inRange(*v)) return std::nullopt;
      if (!s.points.x.empty() && *t <= s.points.x.back()) {
        map.errorAt(key, "the times in '" + key + "' must increase down the list");
        return std::nullopt;
      }
      s.points.x.push_back(*t);
      s.points.y.push_back(*v);
    }
  }
  if (!ok) {
    map.errorAt(key, "'" + key + "' must be a number, or a list of [time s, value] pairs");
    return std::nullopt;
  }
  if (s.points.x.size() == 1) s.constant = s.points.y[0];
  return s;
}

}  // namespace

std::optional<ManeuverSpec> loadManeuver(const YamlDocument& doc, Diagnostics& diag) {
  const int errorsBefore = diag.errorCount();
  ManeuverSpec m;
  m.file = doc.name;
  MapReader root(doc.root, "maneuver file", doc.name, diag);
  readHeader(root, "maneuver");
  m.name = root.text("name", "maneuver");
  if (root.has("speed") && root.child("speed").IsSequence()) {
    m.speedPlan = readSchedule(root, "speed", 0, 100);
    if (m.speedPlan) m.speed = m.speedPlan->at(0);
    if (m.speedPlan && !m.speedPlan->constant) m.duration = m.speedPlan->points.x.back();
  } else {
    m.speed = root.requireNumber("speed", "m/s at the start", Range::NonNegative);
  }
  m.duration = root.number("duration", m.duration, Range::Positive);
  m.throttle = readSchedule(root, "throttle", 0, 1);
  m.brake = readSchedule(root, "brake", 0, 1);
  if (m.speedPlan && (m.throttle || m.brake)) {
    root.errorAt("speed", "a list of speeds already decides the pedals; leave out 'throttle' and 'brake'");
  }
  m.crawl = root.boolean("crawl", false);
  if (m.crawl && (m.throttle || m.brake)) {
    root.errorAt("crawl", "crawling already decides the pedals; leave out 'throttle' and 'brake'");
  }
  m.steer = readSchedule(root, "steer", -1, 1);
  root.finish();
  if (diag.errorCount() != errorsBefore) return std::nullopt;
  return m;
}

}  // namespace susp
