#include "xgc_scene/lidar/engine.hpp"
#include "xgc_scene/lidar/manifest.hpp"
#include "xgc_scene/lidar/roster.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace xgc_scene::lidar {
namespace {

constexpr std::int64_t kSecond = 1000000000LL;

struct Capture : Sink {
  std::vector<std::uint8_t> points;
  std::vector<std::uint8_t> beams;
  std::size_t point_deliveries = 0;
  std::size_t beam_deliveries = 0;

  void onPoints(std::size_t, CloudView cloud) override {
    ++point_deliveries;
    points.assign(cloud.data, cloud.data + cloud.byteSize());
  }
  void onBeams(std::size_t, CloudView cloud) override {
    ++beam_deliveries;
    beams.assign(cloud.data, cloud.data + cloud.byteSize());
  }
  void onReference(CloudView, ReferenceAction) override {}
};

std::vector<std::uint8_t> wallCloud() {
  const float xyz[] = {4.0f, 0.0f, 1.0f, 4.0f, 1.0f, 1.0f};
  std::vector<std::uint8_t> bytes(sizeof(xyz));
  std::memcpy(bytes.data(), xyz, sizeof(xyz));
  return bytes;
}

FleetManifest singleSensorManifest(const std::string& backend,
                                   xgc_math::scene::SensorConfig::Mode mode,
                                   xgc_math::scene::ScanFrame frame,
                                   bool publish_beams,
                                   bool with_body) {
  FleetManifest fleet;
  SensorSpec sensor;
  sensor.backend = backend;
  sensor.body_id = 1;
  sensor.name_space = "/scanner";
  sensor.publish_beams = publish_beams;
  sensor.config.mode = mode;
  sensor.config.scan_frame = frame;
  sensor.config.h_fov_deg = 90.0;
  sensor.config.v_fov_deg = 30.0;
  sensor.config.h_res = 17;
  sensor.config.v_res = 9;
  sensor.config.range = 8.0;
  sensor.config.surface_spacing = 0.1;
  fleet.robots.push_back(sensor);
  if (with_body) {
    fleet.body_roster = true;
    fleet.bodies = {{2, "/target", "/target/pose", 0.4, true}};
  }
  return fleet;
}

SessionInput makeSession(const Json& acceleration,
                         bool enabled = true,
                         const std::string& simulator = "xsim",
                         const Json* point_cloud_backend = nullptr) {
  Json doc = {
      {"runMode", "simulation"},
      {"scene", {{"simulator", simulator}}},
      {"robots",
       Json::array({{{"source", "simulation"},
                     {"namespace", "/scanner"},
                     {"binding",
                      {{"simulationSensors",
                        {{"simpleLidar",
                          {{"enabled", enabled},
                           {"acceleration", acceleration}}}}}}}}})},
      {"visualizationTopics", Json::array()}};
  if (point_cloud_backend != nullptr)
    doc["scene"]["parameters"] = {{"pointCloudBackend", *point_cloud_backend}};
  return parseSessionInput(doc.dump());
}

TEST(CpuBackendPolicy, AutoResolvesToCpuAndExplicitGpuRefusesAtAllEntryPoints) {
  EXPECT_EQ("cpu", resolveBeamBackend("auto", false));
  EXPECT_EQ("cpu", resolveBeamBackend("auto", true));
  EXPECT_EQ("cpu", resolveBeamBackend("cpu", false));
  EXPECT_EQ("cpu", resolveBeamBackend("cpu", true));

  EXPECT_THROW(resolveBeamBackend("gpu", false), std::invalid_argument);
  EXPECT_THROW(resolveBeamBackend("gpu", true), std::invalid_argument);
  EXPECT_THROW(resolveBeamBackend("cuda", false), std::invalid_argument);
  EXPECT_THROW(resolveBeamBackend("", false), std::invalid_argument);

  // parseManifest: fleet-level, robot-level, and reference-only gpu all fail closed
  const Json ref_only = {
      {"schemaVersion", 1},
      {"robots", Json::array()},
      {"referenceCloud", {{"surfaceSpacing", 0.5}}},
      {"backend", "gpu"}};
  EXPECT_THROW(parseManifest(ref_only.dump()), std::invalid_argument);

  Json ref_auto = ref_only;
  ref_auto["backend"] = "auto";
  EXPECT_NO_THROW(parseManifest(ref_auto.dump()));

  const Json robot_gpu = {
      {"schemaVersion", 1},
      {"robots", Json::array({{{"namespace", "/uav"}, {"backend", "gpu"}}})}};
  EXPECT_THROW(parseManifest(robot_gpu.dump()), std::invalid_argument);

  const Json robot_auto = {
      {"schemaVersion", 1},
      {"robots", Json::array({{{"namespace", "/uav"}, {"backend", "auto"}}})}};
  EXPECT_EQ("cpu", parseManifest(robot_auto.dump()).robots.at(0).backend);

  const Json robot_cuda = {
      {"schemaVersion", 1},
      {"robots", Json::array({{{"namespace", "/uav"}, {"backend", "cuda"}}})}};
  EXPECT_THROW(parseManifest(robot_cuda.dump()), std::invalid_argument);

  // buildFleetJson / buildFleet: auto -> cpu, explicit gpu -> SceneError
  for (const std::string& val : {"auto", "cpu"}) {
    const Json json_val = val;
    const auto fleet_json = buildFleetJson(makeSession(json_val, true, "xsim"), true);
    ASSERT_EQ(1u, fleet_json["robots"].size());
    EXPECT_EQ("cpu", fleet_json["robots"][0]["backend"]);
    EXPECT_EQ("cpu", buildFleet(makeSession(json_val, true, "xsim"), {}, true).robots.at(0).backend);
  }
  try {
    buildFleetJson(makeSession("gpu", true, "xsim"), true);
    FAIL() << "expected SceneError for acceleration=gpu";
  } catch (const SceneError& error) {
    EXPECT_NE(std::string::npos, std::string(error.what()).find("unavailable in this CPU-only ROS1 adapter"));
  }
  try {
    const Json gpu_backend = "gpu";
    buildFleet(makeSession("", true, "xsim", &gpu_backend), {}, true);
    FAIL() << "expected SceneError for pointCloudBackend=gpu";
  } catch (const SceneError& error) {
    EXPECT_NE(std::string::npos, std::string(error.what()).find("pointCloudBackend=gpu"));
  }

  // Malformed values still fail schema validation
  for (const Json& bad : {Json("cuda"), Json(nullptr)}) {
    EXPECT_THROW(buildFleetJson(makeSession(bad, true, "xsim"), true), SceneError);
    EXPECT_THROW(buildFleetJson(makeSession("", true, "xsim", &bad), true), SceneError);
  }

  // Engine constructor refuses explicit gpu with zero deliveries
  Capture sink;
  EXPECT_THROW(
      Engine(singleSensorManifest("gpu", xgc_math::scene::SensorConfig::kRaycast,
                                  xgc_math::scene::ScanFrame::BodyAttached, false, false),
             sink),
      std::invalid_argument);
  EXPECT_EQ(0u, sink.point_deliveries);
  EXPECT_EQ(0u, sink.beam_deliveries);
}

TEST(CpuBackendPolicy, AutoAndCpuProduceIdenticalObstacleSceneScans) {
  using xgc_math::scene::Obstacle;
  using xgc_math::scene::ScanFrame;
  using xgc_math::scene::SensorConfig;

  const std::vector<Obstacle> obstacles = {
      Obstacle::box({4.0, 0.0, 1.0}, {1.0, 4.0, 2.0})};

  for (const auto mode : {SensorConfig::kRaycast, SensorConfig::kPenetrating}) {
    for (const auto frame : {ScanFrame::WorldAligned, ScanFrame::BodyAttached}) {
      Capture cpu_sink, auto_sink;
      Engine cpu_engine(singleSensorManifest("cpu", mode, frame, mode == SensorConfig::kRaycast, false), cpu_sink);
      Engine auto_engine(singleSensorManifest("auto", mode, frame, mode == SensorConfig::kRaycast, false), auto_sink);
      EXPECT_EQ("cpu", auto_engine.manifest().robots.at(0).backend);

      cpu_engine.setScene(obstacles, 1);
      auto_engine.setScene(obstacles, 1);
      cpu_engine.setDemand(0, true);
      auto_engine.setDemand(0, true);

      xgc_math::Pose3 pose;
      pose.position = {0.0, 0.0, 1.0};
      pose.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(0.15, Eigen::Vector3d::UnitZ()));
      cpu_engine.setPose(0, pose, kSecond);
      auto_engine.setPose(0, pose, kSecond);

      ASSERT_EQ(1u, cpu_engine.tick(kSecond));
      ASSERT_EQ(1u, auto_engine.tick(kSecond));
      EXPECT_EQ(cpu_sink.point_deliveries, 1u);
      EXPECT_EQ(auto_sink.point_deliveries, 1u);
      EXPECT_FALSE(cpu_sink.points.empty());
      EXPECT_EQ(cpu_sink.points, auto_sink.points);
      EXPECT_EQ(cpu_sink.beams, auto_sink.beams);
    }
  }
}

TEST(CpuBackendPolicy, AutoAndCpuProduceIdenticalSavedPointMapScansWithBodies) {
  using xgc_math::scene::ScanFrame;
  using xgc_math::scene::SensorConfig;

  const auto cloud = wallCloud();
  for (const auto mode : {SensorConfig::kRaycast, SensorConfig::kPenetrating}) {
    for (const auto frame : {ScanFrame::WorldAligned, ScanFrame::BodyAttached}) {
      Capture cpu_sink, auto_sink;
      Engine cpu_engine(singleSensorManifest("cpu", mode, frame, false, true), cpu_sink);
      Engine auto_engine(singleSensorManifest("auto", mode, frame, false, true), auto_sink);
      EXPECT_EQ("cpu", auto_engine.manifest().robots.at(0).backend);

      cpu_engine.setPointCloud(cloud, 1);
      auto_engine.setPointCloud(cloud, 1);
      cpu_engine.setDemand(0, true);
      auto_engine.setDemand(0, true);

      xgc_math::Pose3 scanner, body;
      scanner.position = {0.0, 0.0, 1.0};
      scanner.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitZ()));
      body.position = {3.0, 0.0, 1.0};
      cpu_engine.setPose(0, scanner, kSecond);
      auto_engine.setPose(0, scanner, kSecond);
      cpu_engine.setBodyPose(0, body, kSecond);
      auto_engine.setBodyPose(0, body, kSecond);

      ASSERT_EQ(1u, cpu_engine.tick(kSecond));
      ASSERT_EQ(1u, auto_engine.tick(kSecond));
      EXPECT_EQ(cpu_sink.point_deliveries, 1u);
      EXPECT_EQ(auto_sink.point_deliveries, 1u);
      EXPECT_FALSE(cpu_sink.points.empty());
      EXPECT_EQ(cpu_sink.points, auto_sink.points);
    }
  }
}

}  // namespace
}  // namespace xgc_scene::lidar
