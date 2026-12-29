#include "pose_graph.hpp"

namespace scout
{
namespace graph
{
    //@todo 各个下属的类应该减少对option的引用，应该把数据存在本地以减少可能的伪共享  减少对shared_ptr的按值传递
optimizen_builder::optimizen_builder(rclcpp::executors::SingleThreadedExecutor::SharedPtr& exec,scout::Options* option, std::shared_ptr<boost::lockfree::spsc_queue<
    scout::constraint, 
    boost::lockfree::capacity<30>
    >>& constraint_cloud_data,
    const std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<scout::node_scan>, 
    boost::lockfree::capacity<30>
    >>&node_data,
    std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<scout::submap_back>, 
    boost::lockfree::capacity<30>
    >>& submap_data):constraint_cloud_data_(constraint_cloud_data),node_data_(node_data),submap_data_(submap_data),exec_(exec),
    publisher(std::make_shared<back_map_publisher>(option,option->Back_topicname)),back_branch_depth_(option->back_branch_depth),
back_brachmatch_window_linear_(option->back_brachmatch_window_linear) , back_brachmatch_window_angle_step_(option->back_brachmatch_window_angle_step), 
back_ceres_max_time_(option->back_ceres_max_time), back_ceres_max_step_(option->back_ceres_max_step),
back_submap_sample_(option->back_submap_sample),back_nodescan_sample_(option->back_nodescan_sample),back_buildconstraint_Squared_distance_(option->back_buildconstraint_distance*option->back_buildconstraint_distance)
{
    submaps_.reserve(30);//@TODO改成option设定
    nodes_.reserve(500);
    constraints_.reserve(500);
    exec_->add_node(publisher);//加入发布节点
}

void optimizen_builder::add_node(std::shared_ptr<node_scan>& node_ptr)
{
    node_data_->pop(node_ptr);
    nodes_.emplace_back(node_ptr);
    auto& node = nodes_.back();
    for (auto& submap : submaps_)
    {
        if((node.pose.pose - submap.submap.Pose_origin.pose).squaredNorm() <= back_buildconstraint_Squared_distance_)
        {
            ++submap.visit_count;
            if ((submap.sample_count/static_cast<float>(submap.visit_count)) <= back_submap_sample_ )
            {//如果低于采样率且距离够近
                build_constraint(submap,node);
            }
        }

    }
    
}

void optimizen_builder::add_submap(std::shared_ptr<submap_back>& submap_ptr)
{
    publisher->MakeMapData(submap_ptr);
    submaps_.emplace_back(submap_ptr,back_branch_depth_);//注意这里会移走元数据
    auto& submap = submaps_.back();

    for (auto& node : nodes_)
    {//反向匹配
        if((node.pose.pose - submap.submap.Pose_origin.pose).squaredNorm() <= back_buildconstraint_Squared_distance_)
        {
            ++submap.visit_count;
            if ((submap.sample_count/static_cast<float>(submap.visit_count)) <= back_submap_sample_ )
            {//如果低于采样率且距离够近
                build_constraint(submap,node);
            }
        }
    }
    //看看要不要进行回环优化 只要有子图就反向进行有概率的约束构建
}

void optimizen_builder::build_constraint(Submap_graph& submap,node_scan& node)
{

}

//接受数据并进行后续工作 我们是事件驱动的 这里是单开一个线程进行recv
void optimizen_builder::recv_submap()
{
    bool back_renew=false;
    //取出数据
    while (constraint_cloud_data_->read_available())
    {
        constraint constraint_temp;
        constraint_cloud_data_->pop(constraint_temp);
        constraints_.emplace_back(constraint_temp);
    }
     
    while (node_data_->read_available())
    {
        std::shared_ptr<node_scan> node_ptr_temp;
        add_node(node_ptr_temp);
        //概率进行回环优化
    }
    
    while (submap_data_->read_available())
    {
        std::shared_ptr<submap_back> submap_ptr_temp;
        submap_data_->pop(submap_ptr_temp);
        add_submap(submap_ptr_temp);
        back_renew = true;
    }

    if ((back_renew == true )&& !submaps_.empty())
    {//只有收到新地图或者回环优化时才进行后端地图传输
         publisher->Map_publish();
    }
    //发布地图
}
}//namespace
}