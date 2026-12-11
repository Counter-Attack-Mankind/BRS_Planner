#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <pocket_planner_msgs/PlanPath.h>
#include <pocket_planner_msgs/PlannedPath.h>
#include <pocket_planner/planner.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifndef POCKET_METHOD
#error "POCKET_METHOD must be BRS or HA"
#endif

namespace {
using Json = nlohmann::json;

geometry_msgs::Pose pose(double x, double y, double yaw) {
  geometry_msgs::Pose p;
  p.position.x = x; p.position.y = y; p.position.z = 0.0;
  p.orientation.z = std::sin(yaw / 2.0);
  p.orientation.w = std::cos(yaw / 2.0);
  return p;
}

pocket_planner_msgs::PlannedPath completeMessage(
    const Json& j, const std_msgs::Header& h) {
  pocket_planner_msgs::PlannedPath m;
  m.header = h;
  m.schema_version = j.value("schema_version", 1u);
  m.success = j.value("success", false);
  m.status = j.value("status", std::string("invalid_response"));
  m.method = j.value("method", std::string(POCKET_METHOD));
  m.planning_time = j.value("planning_time", 0.0);
  if (m.success) {
    m.length = j.at("length").get<double>();
    m.sample_spacing_actual = j.at("sample_spacing_actual").get<double>();
    for (const auto& a : j.at("samples")) {
      pocket_planner_msgs::PathSample s;
      s.s = a.at("s"); s.x = a.at("x"); s.y = a.at("y");
      s.yaw = a.at("yaw"); s.kappa = a.at("kappa");
      s.direction = a.at("direction").get<int>();
      m.samples.push_back(s);
    }
    for (const auto& a : j.at("events")) {
      pocket_planner_msgs::PathEvent e;
      e.s = a.at("s"); e.x = a.at("x"); e.y = a.at("y"); e.yaw = a.at("yaw");
      e.gear_before = a.at("gear_before").get<int>();
      e.gear_after = a.at("gear_after").get<int>();
      e.kappa_before = a.at("kappa_before"); e.kappa_after = a.at("kappa_after");
      e.type = a.at("type").get<std::string>();
      m.events.push_back(e);
    }
    for (const auto& a : j.at("pieces")) {
      pocket_planner_msgs::PathPiece p;
      p.length = a.at("length"); p.kappa_start = a.at("kappa_start");
      p.kappa_end = a.at("kappa_end"); p.direction = a.at("direction").get<int>();
      m.pieces.push_back(p);
    }
  }
  m.response_json = j.dump();
  return m;
}

// RViz only: insert exact event poses into the displayed polyline.
// All timestamps are publication time, not scheduled arrival times.
nav_msgs::Path displayPath(const pocket_planner_msgs::PlannedPath& m) {
  nav_msgs::Path p;
  p.header = m.header;
  std::vector<std::pair<double, geometry_msgs::Pose>> points;
  for (const auto& s : m.samples)
    points.emplace_back(s.s, pose(s.x, s.y, s.yaw));
  for (const auto& e : m.events)
    points.emplace_back(e.s, pose(e.x, e.y, e.yaw));
  std::stable_sort(points.begin(), points.end(),
      [](const auto& a, const auto& b) { return a.first < b.first; });
  double previous = -1.0;
  for (const auto& q : points) {
    if (previous >= 0.0 && std::abs(q.first - previous) < 1e-12) continue;
    geometry_msgs::PoseStamped s;
    s.header = p.header; s.pose = q.second;
    p.poses.push_back(s); previous = q.first;
  }
  return p;
}

visualization_msgs::MarkerArray environmentMarkers(const Json& j, const std_msgs::Header& h) {
  visualization_msgs::MarkerArray output;
  visualization_msgs::Marker clear;
  clear.header = h; clear.action = visualization_msgs::Marker::DELETEALL;
  output.markers.push_back(clear);
  if (!j.value("success", false) || !j.contains("environment")) return output;
  const auto& env = j.at("environment");
  int id = 0;
  auto polygon = [&](const Json& vertices, bool obstacle) {
    if (!vertices.is_array() || vertices.size() < 3) return;
    visualization_msgs::Marker m;
    m.header = h; m.ns = "environment"; m.id = id++;
    m.type = visualization_msgs::Marker::LINE_STRIP;
    m.action = visualization_msgs::Marker::ADD;
    m.pose.orientation.w = 1.0; m.scale.x = 0.008;
    m.color.r = obstacle ? 0.70f : 0.45f;
    m.color.g = obstacle ? 0.10f : 0.45f;
    m.color.b = obstacle ? 0.18f : 0.45f; m.color.a = 0.85f;
    for (const auto& a : vertices) {
      geometry_msgs::Point q; q.x = a.at(0); q.y = a.at(1); q.z = 0.0;
      m.points.push_back(q);
    }
    m.points.push_back(m.points.front()); output.markers.push_back(m);
  };
  polygon(env.at("workspace"), false);
  for (const auto& obstacle : env.at("obstacles")) polygon(obstacle, true);
  for (const auto& key : {"start", "goal"}) {
    const auto& q = env.at(key);
    visualization_msgs::Marker m;
    m.header = h; m.ns = "poses"; m.id = id++;
    m.type = visualization_msgs::Marker::ARROW; m.action = visualization_msgs::Marker::ADD;
    m.pose = pose(q.at(0), q.at(1), q.at(2));
    m.scale.x = 0.18; m.scale.y = 0.035; m.scale.z = 0.035;
    const bool start = std::string(key) == "start";
    m.color.r = start ? 0.10f : 0.58f;
    m.color.g = start ? 0.60f : 0.22f;
    m.color.b = start ? 0.45f : 0.60f; m.color.a = 1.0f;
    output.markers.push_back(m);
    m.ns = "labels"; m.id = id++; m.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    m.text = start ? "S" : "G"; m.pose.position.z = 0.08;
    m.scale.z = 0.09; output.markers.push_back(m);
  }
  return output;
}

class PlannerNode {
 public:
  PlannerNode() {
    complete_pub_ = nh_.advertise<pocket_planner_msgs::PlannedPath>("planned_path", 1, true);
    path_pub_ = nh_.advertise<nav_msgs::Path>("path", 1, true);
    environment_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("environment", 1, true);
    service_ = nh_.advertiseService("plan", &PlannerNode::callback, this);
    ROS_INFO_STREAM("Geometric " << POCKET_METHOD << " planner at " << nh_.getNamespace()
                    << "/plan; no speed profile or actuator commands.");
  }
  void planDefault() {
    ros::NodeHandle private_nh("~");
    bool enabled = false;
    std::string filename;
    private_nh.param("plan_on_start", enabled, false);
    if (!enabled || !private_nh.getParam("request_file", filename)) return;
    std::ifstream file(filename);
    if (!file) {
      std_msgs::Header h;
      h.seq = ++sequence_; h.stamp = ros::Time::now(); h.frame_id = "map";
      Json j = {{"schema_version", 1}, {"success", false}, {"status", "request_file_error"},
                {"method", POCKET_METHOD}, {"frame_id", "map"}, {"planning_time", 0.0},
                {"ros_sequence", h.seq}, {"message", "Cannot open request file: " + filename}};
      auto message = completeMessage(j, h);
      complete_pub_.publish(message); path_pub_.publish(displayPath(message));
      environment_pub_.publish(environmentMarkers(j, h));
      ROS_ERROR_STREAM("Cannot open request file: " << filename);
      return;
    }
    std::ostringstream content; content << file.rdbuf();
    pocket_planner_msgs::PlanPath::Request request;
    pocket_planner_msgs::PlanPath::Response response;
    request.request_json = content.str(); callback(request, response);
  }
 private:
  bool callback(pocket_planner_msgs::PlanPath::Request& req,
                pocket_planner_msgs::PlanPath::Response& response) {
    std_msgs::Header h;
    h.seq = ++sequence_;
    h.stamp = ros::Time::now();
    h.frame_id = "map";
    Json result;
    try {
      Json request = Json::parse(req.request_json);
      if (request.contains("frame_id") && request["frame_id"].is_string())
        h.frame_id = request["frame_id"].get<std::string>();
      result = pocket_planner::plan(request, POCKET_METHOD);
      if (!result.is_object()) throw std::runtime_error("Core returned a non-object");
      result["ros_sequence"] = h.seq;
      if (result.contains("frame_id") && result["frame_id"].is_string())
        h.frame_id = result["frame_id"].get<std::string>();
      h.stamp = ros::Time::now();
      auto msg = completeMessage(result, h);
      const auto environment = environmentMarkers(result, h);
      response.response_json = msg.response_json;
      complete_pub_.publish(msg);
      path_pub_.publish(displayPath(msg));
      environment_pub_.publish(environment);
    } catch (const std::exception& e) {
      // An unsuccessful query replaces any old latched path with an empty result.
      result = {{"schema_version", 1}, {"success", false}, {"status", "ros_request_error"},
                {"method", POCKET_METHOD}, {"frame_id", h.frame_id},
                {"planning_time", 0.0}, {"ros_sequence", h.seq}, {"message", e.what()},
                {"samples", Json::array()}, {"events", Json::array()}, {"pieces", Json::array()}};
      h.stamp = ros::Time::now();
      auto msg = completeMessage(result, h);
      const auto environment = environmentMarkers(result, h);
      response.response_json = msg.response_json;
      complete_pub_.publish(msg);
      path_pub_.publish(displayPath(msg));
      environment_pub_.publish(environment);
      ROS_WARN_STREAM("Planning request rejected: " << e.what());
    }
    return true; // Application failures are in response.success/status, not transport errors.
  }
  ros::NodeHandle nh_;
  ros::Publisher complete_pub_, path_pub_, environment_pub_;
  ros::ServiceServer service_;
  std::uint32_t sequence_ = 0;
};
} // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "planner");
  PlannerNode node;
  node.planDefault();
  // Single-threaded callback execution; never call the shared core concurrently.
  ros::spin();
  return 0;
}
