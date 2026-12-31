#ifndef V2X_NODE_HPP_EUIC2VFR
#define V2X_NODE_HPP_EUIC2VFR

#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "autoware_perception_msgs/msg/predicted_objects.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include <boost/asio/io_service.hpp>
#include "autoware_v2x/v2x_app.hpp"
#include "autoware_v2x/cpm_application.hpp"
#include "autoware_v2x/time_trigger.hpp"
#include "autoware_v2x/link_layer.hpp"
#include "autoware_v2x/ethernet_device.hpp"
#include "autoware_v2x/positioning.hpp"
#include "autoware_v2x/security.hpp"
#include "autoware_v2x/router_context.hpp"
#include <fstream>

#include <atomic>
#include <std_srvs/srv/trigger.hpp>
#include <autoware_self_test_infrastructure/self_test_infrastructure.hpp>
#include <cav_self_test_sandbox/tester_component.hpp>
#include "autoware_v2x/cav_testable.hpp"

namespace v2x
{
  class CpmApplication;

  class V2XNode : public rclcpp::Node
  {
  public:
    explicit V2XNode(const rclcpp::NodeOptions &node_options);
    V2XApp *app;
    void publishObjects(std::vector<CpmApplication::Object> *, int cpm_num);
    void publishCpmSenderObject(double, double, double);
    
    std::ofstream latency_log_file;

    std::optional<autoware::cav_self_test_sandbox::Pose2D> get_ego_pose() const;
    std::optional<autoware::cav_self_test_sandbox::PeerPose> get_peer_pose() const;

    // Self-test trigger
    std::atomic<bool> self_test_requested_{false};
    std::atomic<bool> test_running_{false};

    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr self_test_client_;
    rclcpp::TimerBase::SharedPtr trigger_timer_;

    std::atomic<int64_t> last_trigger_ns_{-20'000'000'000LL};
    static constexpr int64_t TRIGGER_COOLDOWN_NS = 20'000'000'000LL;


    void storeTestObject(double x, double y, double yaw);
    std::optional<autoware::cav_self_test_sandbox::ReceivedTestObject> get_received_test_object();
    // private:
    std::mutex test_object_mutex_;
    std::optional<autoware::cav_self_test_sandbox::Pose2D> test_object_pose_;
    rclcpp::Time test_object_stamp_;

  private:
    void objectsCallback(const autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr msg);
    void tfCallback(const tf2_msgs::msg::TFMessage::ConstSharedPtr msg);

    void mapCallback(const autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr msg);

    rclcpp::Subscription<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr map_sub_;

    rclcpp::Subscription<autoware_perception_msgs::msg::PredictedObjects>::SharedPtr objects_sub_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
    rclcpp::Publisher<autoware_perception_msgs::msg::PredictedObjects>::SharedPtr cpm_objects_pub_;
    rclcpp::Publisher<autoware_perception_msgs::msg::PredictedObjects>::SharedPtr cpm_sender_pub_;

    std::shared_ptr<autoware_self_test_infrastructure::SelfTestInfrastructure>
    self_test_infrastructure_;
    std::shared_ptr<autoware_self_test_infrastructure::ISelfTestRegistry> self_test_registry_;
    std::string self_test_component_id_;
    std::unique_ptr<CavTestable> testable_;
    std::shared_ptr<autoware::cav_self_test_sandbox::TesterComponent> tester_component_;

    double pos_lat_;
    double pos_lon_;

    mutable std::mutex peer_mutex_;
    std::optional<autoware::cav_self_test_sandbox::Pose2D> peer_pose_;
    rclcpp::Time peer_stamp_;
  };
}

#endif
