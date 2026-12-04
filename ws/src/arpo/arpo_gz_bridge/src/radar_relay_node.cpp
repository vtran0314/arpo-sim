#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <gz/transport/Node.hh>
#include <gz/msgs/float_v.pb.h>

class RadarRelayNode : public rclcpp::Node
{
public:
  RadarRelayNode()
  : Node("radar_relay")
  {
    declare_parameter("gz_topic",  "/radar/ranges");
    declare_parameter("ros_topic", "/radar/ranges");

    std::string gz_t  = get_parameter("gz_topic").as_string();
    std::string ros_t = get_parameter("ros_topic").as_string();

    pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(ros_t, 10);

    if (!gz_node_.Subscribe(gz_t, &RadarRelayNode::onRanges, this)) {
      RCLCPP_ERROR(get_logger(), "Failed to subscribe to gz topic: %s", gz_t.c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "radar_relay: %s (gz) → %s (ROS2)", gz_t.c_str(), ros_t.c_str());
  }

private:
  void onRanges(const gz::msgs::Float_V & msg)
  {
    std_msgs::msg::Float32MultiArray ros_msg;
    ros_msg.data.assign(msg.data().begin(), msg.data().end());
    pub_->publish(ros_msg);
  }

  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_;
  gz::transport::Node gz_node_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RadarRelayNode>());
  rclcpp::shutdown();
  return 0;
}
