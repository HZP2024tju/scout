#ifndef _CLIENT_HPP_
#define _CLIENT_HPP_

#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include "Eigen/Dense"
#include <memory>
#include "base_struct.hpp"
#include "scout_msg/msg/submap_grid.hpp"
#include "scout_msg/msg/submap_list.hpp"

class scout_client_node : public rclcpp::Node
{
public:
    scout_client_node(std::string Sub_topicname,std::string Pub_topicname);

private:
    void recv_callback(const scout_msg::msg::SubmapList::SharedPtr) //ros2习惯写法
    {//话题回调函数   基于标准消息
        
    }
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_;    
    rclcpp::Subscription<scout_msg::msg::SubmapList>::SharedPtr sub_; 

    nav_msgs::msg::OccupancyGrid map_;
};




#endif