#include "autoware_v2x/v2x_node.hpp"

#include "autoware_v2x/cpm_application.hpp"
#include "autoware_v2x/link_layer.hpp"
#include "autoware_v2x/positioning.hpp"
#include "autoware_v2x/router_context.hpp"
#include "autoware_v2x/security.hpp"
#include "autoware_v2x/time_trigger.hpp"
#include "autoware_v2x/v2x_app.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"


#include <vanetza/asn1/cpm.hpp>

#include "std_msgs/msg/string.hpp"

#include <boost/date_time/posix_time/posix_time.hpp>
#include <boost/thread.hpp>

#include <chrono>
#include <iostream>
#include <memory>
#include <random>
#include <sstream>

#include <autoware_self_test_infrastructure/self_test_infrastructure.hpp>
#include <lanelet2_core/LaneletMap.h>
#include "autoware_lanelet2_extension/utility/message_conversion.hpp"
#include <autoware_lanelet2_extension/utility/query.hpp>
#include "cav_self_test_sandbox/i_cav_testable.hpp"

namespace gn = vanetza::geonet;

using namespace vanetza;
using namespace std::chrono;
using autoware::cav_self_test_sandbox::Pose2D;
using autoware::cav_self_test_sandbox::PeerPose;

namespace v2x
{
  constexpr int TRIGGER_DISTANCE_M = 25;
  V2XNode::V2XNode(const rclcpp::NodeOptions &node_options)
  : rclcpp::Node("autoware_v2x_node", node_options),
  self_test_infrastructure_(
    std::make_shared<autoware_self_test_infrastructure::SelfTestInfrastructure>())
  {

  using std::placeholders::_1;

  // To receive the map for the self test
  map_sub_ = this->create_subscription<autoware_map_msgs::msg::LaneletMapBin>(
    "/map/vector_map", rclcpp::QoS(1).transient_local(),
                                                                              std::bind(&V2XNode::mapCallback, this, _1));

  objects_sub_ = this->create_subscription<autoware_perception_msgs::msg::PredictedObjects>(
    "/perception/object_recognition/objects", 10, std::bind(&V2XNode::objectsCallback, this, _1));
  tf_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", 10, std::bind(&V2XNode::tfCallback, this, _1));

  cpm_objects_pub_ = create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
    "/v2x/cpm/objects", rclcpp::QoS{10});
  cpm_sender_pub_ = create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
    "/v2x/cpm/sender", rclcpp::QoS{10});

  // Declare Parameters
  this->declare_parameter<std::string>("network_interface", "vmnet1");
  this->declare_parameter<bool>("is_sender", true);

  // Launch V2XApp in a new thread
  app = new V2XApp(this);
  boost::thread v2xApp(boost::bind(&V2XApp::start, app));

  RCLCPP_INFO(get_logger(), "V2X Node Launched");

  // Start Self test
  self_test_infrastructure_->initialize_test_api(*this);
  self_test_client_ = create_client<std_srvs::srv::Trigger>("/self_test/run");
  trigger_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
    if (!self_test_requested_.exchange(false)) return;
    if (test_running_.exchange(true)) {
      last_trigger_ns_ = this->now().nanoseconds();
      return;
    }
    self_test_client_->async_send_request(
      std::make_shared<std_srvs::srv::Trigger::Request>(),
                                          [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f) {
                                            RCLCPP_INFO(get_logger(), "Self-test report: %s", f.get()->message.c_str());
                                            test_running_ = false;
                                          });
  });

  testable_ = std::make_unique<CavTestable>(*this);  // "adapter" instance

  self_test_component_id_ = "CAV" ; // ID hat es in der node keine kann ich was zum substituieren nehmen oder geht das so schon? wofür nutzt joni die ID?
  // Der rest müsste passen oder?
  tester_component_ = std::make_shared<autoware::cav_self_test_sandbox::TesterComponent>(*testable_);

  self_test_registry_ = self_test_infrastructure_->get_registry();

  if (self_test_registry_) {
    self_test_registry_->register_tester(self_test_component_id_, tester_component_);
    RCLCPP_INFO(get_logger(), "Registered tester, test cases: %zu", tester_component_->get_test_cases().size());
  } else {
    RCLCPP_ERROR(get_logger(), "Self-test registry is null, tester not registered.");
  }

  // Make latency_log file from current timestamp
  time_t t = time(nullptr);
  const tm * lt = localtime(&t);
  std::stringstream s;
  s << "20" << lt->tm_year - 100 << "-" << lt->tm_mon + 1 << "-" << lt->tm_mday << "_"
    << lt->tm_hour << ":" << lt->tm_min << ":" << lt->tm_sec;
  std::string timestamp = s.str();
  char cur_dir[1024];
  getcwd(cur_dir, 1024);
  std::string latency_log_filename =
    std::string(cur_dir) + "/latency_logs/latency_log_file_" + timestamp + ".csv";
  latency_log_file.open(latency_log_filename, std::ios::out);
  }

  void V2XNode::publishCpmSenderObject(double x_mgrs, double y_mgrs, double orientation) {
  {
  std::lock_guard<std::mutex> lock(peer_mutex_);
  peer_pose_ = Pose2D{x_mgrs, y_mgrs, orientation};
  peer_stamp_ = this->now();
  }
  // Der lock muss hiervor zu sein muss ich den noch irgendwie beenden?
  double ex, ey, eyaw;
  if (app && app->cp && app->cp->getEgoPose(ex, ey, eyaw)) {
    const double distance = std::hypot(ex - x_mgrs, ey - y_mgrs);
    const int64_t now_ns = this->now().nanoseconds();
    const int64_t last_ns = last_trigger_ns_.load();

    const bool cav_nearby = distance < TRIGGER_DISTANCE_M;
    const bool test_not_running = !test_running_.load();
    const bool cooldown_elapsed =
    (now_ns - last_ns) >= TRIGGER_COOLDOWN_NS;

    if (cav_nearby && test_not_running && cooldown_elapsed) {
      self_test_requested_ = true;
      last_trigger_ns_ = now_ns;

      RCLCPP_INFO(
        get_logger(),
                  "Self-test triggered. CAV distance: %.2f m",
                  distance
      );
    }

  }
    
  autoware_perception_msgs::msg::PredictedObjects cpm_sender_object_msg;
  std_msgs::msg::Header header;
  rclcpp::Time current_time = this->now();
  cpm_sender_object_msg.header.frame_id = "map";
  cpm_sender_object_msg.header.stamp = current_time;

  autoware_perception_msgs::msg::PredictedObject object;
  autoware_perception_msgs::msg::ObjectClassification classification;
  autoware_perception_msgs::msg::Shape shape;
  autoware_perception_msgs::msg::PredictedObjectKinematics kinematics;

  classification.label = autoware_perception_msgs::msg::ObjectClassification::CAR;
  classification.probability = 0.99;

  shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  shape.dimensions.x = 5.0;
  shape.dimensions.y = 2.0;
  shape.dimensions.z = 1.7;

  kinematics.initial_pose_with_covariance.pose.position.x = x_mgrs;
  kinematics.initial_pose_with_covariance.pose.position.y = y_mgrs;
  kinematics.initial_pose_with_covariance.pose.position.z = 0.1;

  tf2::Quaternion quat;
  quat.setRPY(0, 0, orientation);

  kinematics.initial_pose_with_covariance.pose.orientation.x = quat.x();
  kinematics.initial_pose_with_covariance.pose.orientation.y = quat.y();
  kinematics.initial_pose_with_covariance.pose.orientation.z = quat.z();
  kinematics.initial_pose_with_covariance.pose.orientation.w = quat.w();

  object.classification.emplace_back(classification);
  object.shape = shape;
  object.kinematics = kinematics;

  cpm_sender_object_msg.objects.push_back(object);

  cpm_sender_pub_->publish(cpm_sender_object_msg);

  }

  std::optional<PeerPose> V2XNode::get_peer_pose() const {
    std::lock_guard<std::mutex> lock(peer_mutex_);
    if (!peer_pose_) return std::nullopt;
    return PeerPose{*peer_pose_, (this->now() - peer_stamp_).seconds()};
  }

  std::optional<Pose2D> V2XNode::get_ego_pose() const {
    if (!app || !app->cp) return std::nullopt;
    double x, y, yaw;
    if (!app->cp->getEgoPose(x, y, yaw)) return std::nullopt;
    return Pose2D{x, y, yaw};
  }

  void V2XNode::publishObjects(std::vector<CpmApplication::Object> *objectsStack, int cpm_num) {
  autoware_perception_msgs::msg::PredictedObjects output_dynamic_object_msg;
  std_msgs::msg::Header header;
  rclcpp::Time current_time = this->now();
  output_dynamic_object_msg.header.frame_id = "map";
  output_dynamic_object_msg.header.stamp = current_time;

  for (CpmApplication::Object obj : *objectsStack) {
    autoware_perception_msgs::msg::PredictedObject object;
    autoware_perception_msgs::msg::ObjectClassification classification;
    autoware_perception_msgs::msg::Shape shape;
    autoware_perception_msgs::msg::PredictedObjectKinematics kinematics;

    classification.label = autoware_perception_msgs::msg::ObjectClassification::CAR;
    classification.probability = 0.99;

    shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
    shape.dimensions.x = obj.shape_x / 10.0;
    shape.dimensions.y = obj.shape_y / 10.0;
    shape.dimensions.z = obj.shape_z / 10.0;

    kinematics.initial_pose_with_covariance.pose.position.x = obj.position_x;
    kinematics.initial_pose_with_covariance.pose.position.y = obj.position_y;
    kinematics.initial_pose_with_covariance.pose.position.z = 0.1;

    kinematics.initial_pose_with_covariance.pose.orientation.x = obj.orientation_x;
    kinematics.initial_pose_with_covariance.pose.orientation.y = obj.orientation_y;
    kinematics.initial_pose_with_covariance.pose.orientation.z = obj.orientation_z;
    kinematics.initial_pose_with_covariance.pose.orientation.w = obj.orientation_w;

    object.classification.emplace_back(classification);
    object.shape = shape;
    object.kinematics = kinematics;

    std::mt19937 gen(std::random_device{}());
    std::independent_bits_engine<std::mt19937, 8, uint8_t> bit_eng(gen);
    std::generate(object.object_id.uuid.begin(), object.object_id.uuid.end(), bit_eng);

    output_dynamic_object_msg.objects.push_back(object);
  }

  std::chrono::milliseconds ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::system_clock::now().time_since_epoch());
  latency_log_file << "T_publish," << cpm_num << "," << ms.count() << std::endl;

  cpm_objects_pub_->publish(output_dynamic_object_msg);
  }

  void V2XNode::objectsCallback(const autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr msg) {
  rclcpp::Time msg_time = msg->header.stamp;  // timestamp included in the Autoware Perception Msg.

  std::chrono::milliseconds ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::system_clock::now().time_since_epoch());
  latency_log_file << "T_rosmsg,," << ms.count() << std::endl;

  app->objectsCallback(msg);
  }


  void V2XNode::storeTestObject(double x, double y, double yaw)
  {
    std::lock_guard<std::mutex> lock(test_object_mutex_);
    test_object_pose_ = autoware::cav_self_test_sandbox::Pose2D{x, y, yaw};
    test_object_stamp_ = this->now();
  }

  std::optional<autoware::cav_self_test_sandbox::ReceivedTestObject>
  V2XNode::get_received_test_object()
  {
    std::lock_guard<std::mutex> lock(test_object_mutex_);
    if (!test_object_pose_) {
      return std::nullopt;
    }
    return autoware::cav_self_test_sandbox::ReceivedTestObject{
      *test_object_pose_, (this->now() - test_object_stamp_).seconds()};
  }

  }  // namespace v2x


#include "rclcpp_components/register_node_macro.hpp"
  RCLCPP_COMPONENTS_REGISTER_NODE(v2x::V2XNode)
