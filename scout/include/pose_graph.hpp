#ifndef _POSE_GRAPH_HPP_
#define _POSE_GRAPH_HPP_
#include "base_struct.hpp"
#include <nav_msgs/msg/occupancy_grid.hpp>

namespace graph
{

class optimizen_builder
{//后端建图中控
    public:
    optimizen_builder();

    void recv_submap();
    private:
    
};

class back_map_publisher : public rclcpp::Node 
{//后端地图发布
public:
    back_map_publisher(std::string topicname= "back_publish_map") : Node("back_map_publisher") 
    {
        auto qos = rclcpp::QoS(1).transient_local();//@TODO搞明白qos是干嘛的
        // 创建 Publisher 和 Subscriber
        //pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(topicname, 5);//其实不需要qos huh
        
       // maps_ = std::make_shared<visualization_msgs::msg::MarkerArray>();//这样是对的吗？
    }

    // 暴露给主线程调用的发布函数  仅在submap创建时构造
    void MakeMapData(const scout::submap_back& submap) 
    {
        
    }

    inline void Map_publish()
    {
      
    }

private:
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_;
    std::vector<scout::submap_back> submap_list_;
    
};

}//namespace
#endif