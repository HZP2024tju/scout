#ifndef _POSE_GRAPH_HPP_
#define _POSE_GRAPH_HPP_

#include <nav_msgs/msg/occupancy_grid.hpp>
#include "boost/lockfree/spsc_queue.hpp"
#include "Eigen/Dense"
#include <memory>
#include "ceres/ceres.h"

#include "base_struct.hpp"
#include "compute.hpp"
#include "branchmap.hpp"
#include "scout_msg/msg/submap_grid.hpp"
#include "scout_msg/msg/submap_list.hpp"
namespace scout
{
namespace graph
{

struct Submap_graph
{//同时保存子图和发布的结构体，便于vector维护局部连续性
    submap_back submap;
    BranchMaps branch;
    uint32_t sample_count;
    uint32_t visit_count;
    Submap_graph(const std::shared_ptr<submap_back>& submap_in,uint8_t branch_depth):submap(submap_in),branch(submap,branch_depth)  //这里是零拷贝，已经处理好了
    { //先进行初始化列表后进行构造函数
        sample_count = 0;
        visit_count = 0;
    }
};

class back_map_publisher : public rclcpp::Node 
{//后端地图发布
public:
    back_map_publisher(Options* option,std::string topicname= "back_publish_map") : Node(topicname) ,resolution_(option->resolution)
    {
        auto qos = rclcpp::QoS(1).transient_local();//@TODO搞明白qos是干嘛的
        // 创建 Publisher 和 Subscriber
        pub_ = this->create_publisher<scout_msg::msg::SubmapList>(topicname, qos);//其实不需要qos huh
        submap_pub_list_.header.frame_id = "map" ;//@TODO 这里要填什么啊到底
       // maps_ = std::make_shared<visualization_msgs::msg::MarkerArray>();//这样是对的吗？
    }

    void MakeMapData(const std::shared_ptr<submap_back>& submap_in) 
    {
        auto& submap_new = submap_pub_list_.submaps.emplace_back(); //创建新的子图

        submap_new.id = submap_in->id;
        submap_new.lenth = submap_in->length;
        submap_new.width = submap_in->wide;
        submap_new.min_grid_x = submap_in->min_cell.x();
        submap_new.min_grid_y = submap_in->min_cell.y();
        submap_new.x = submap_in->Pose_origin.pose.x();
        submap_new.y = submap_in->Pose_origin.pose.y();
        submap_new.yaw = submap_in->Pose_origin.yaw;
        submap_new.resolution = resolution_;
        submap_new.data.reserve(submap_in->flat_grid.size());
        for(auto& point : submap_in->flat_grid)
        {
            submap_new.data.emplace_back(compute::Uint15ToOccupancy(point));
        }
        
    }

    inline void Map_publish()
    {
      submap_pub_list_.header.stamp = this->now();
      pub_->publish(submap_pub_list_);
    }

private:
    rclcpp::Publisher<scout_msg::msg::SubmapList>::SharedPtr pub_;    
    const float resolution_;
    scout_msg::msg::SubmapList submap_pub_list_;
};

class optimizen_builder
{//后端建图中控
    public:
    optimizen_builder(rclcpp::executors::SingleThreadedExecutor::SharedPtr& exec,Options* option, std::shared_ptr<boost::lockfree::spsc_queue<
    constraint, 
    boost::lockfree::capacity<30>
    >>& constraint_cloud_data,
    const std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<node_scan>, 
    boost::lockfree::capacity<30>
    >>&node_data,
    std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<submap_back>, 
    boost::lockfree::capacity<30>
    >>& submap_data);


    void add_node(std::shared_ptr<node_scan>& node_ptr);
    void add_submap(std::shared_ptr<submap_back>& submap_ptr);
    void recv_submap();

    private:

    void build_constraint(Submap_graph& submap,node_scan& node);

    const std::shared_ptr<boost::lockfree::spsc_queue<
    constraint, 
    boost::lockfree::capacity<30>
    >>& constraint_cloud_data_;//无锁队列 向后端传输约束

    const std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<node_scan>, 
    boost::lockfree::capacity<30>
    >>& node_data_;//无锁队列 向后端传输节点

    const std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<submap_back>, 
    boost::lockfree::capacity<30>
    >>& submap_data_;//无锁队列 向后端传输已冻结子图数据  向后传递

    const rclcpp::executors::SingleThreadedExecutor::SharedPtr& exec_;  //多节点执行接口 
    
    std::vector<Submap_graph> submaps_;
    std::vector<node_scan> nodes_;
    std::vector<constraint> constraints_;

    
    const uint8_t back_branch_depth_;//分支定界深度
    const float back_brachmatch_window_linear_; // 搜索窗口向一侧的延伸
    const float back_brachmatch_window_angle_step_;  //搜索窗口的角度步长
    const float back_ceres_max_time_;
    const uint16_t back_ceres_max_step_;//ceres最大迭代时间与步长 后端
    const float back_submap_sample_;
    const float back_nodescan_sample_;//节点有多少个扫描点在地图以内就认为是有效的
    const float back_buildconstraint_Squared_distance_;//子图中心和node相隔多远可以构建回环约束

    const std::shared_ptr<back_map_publisher> publisher;
};

}//namespace
}

#endif