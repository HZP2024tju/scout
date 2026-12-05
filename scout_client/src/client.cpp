#include "client.hpp"

scout_client_node::scout_client_node(std::string Sub_topicname = "back_publish_map",std::string Pub_topicname= "map") : Node("client")
{
    auto qos = rclcpp::QoS(10).transient_local();
    pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(Pub_topicname, qos);//@TODO QOS能保留10条数据吗

    sub_ = this->create_subscription<scout_msg::msg::SubmapList>(Sub_topicname,10,
        [this]( scout_msg::msg::SubmapList::SharedPtr msg){recv_callback(msg);} ); //传入的回调函数必须是一个实例
    
    
}