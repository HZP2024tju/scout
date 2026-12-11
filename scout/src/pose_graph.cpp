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
    publisher(std::make_shared<back_map_publisher>(option,option->Back_topicname))
{
    submaps_.reserve(30);//@TODO改成option设定
    nodes_.reserve(500);
    constraints_.reserve(500);
    exec_->add_node(publisher);//加入发布节点
}

//接受数据并进行后续工作 我们是事件驱动的 这里是单开一个线程进行recv
void optimizen_builder::recv_submap()
{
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
        node_data_->pop(node_ptr_temp);
        nodes_.emplace_back(node_ptr_temp);
        //概率进行回环优化
    }
    
    while (submap_data_->read_available())
    {
        std::shared_ptr<submap_back> submap_ptr_temp;
        submap_data_->pop(submap_ptr_temp);

        publisher->MakeMapData(submap_ptr_temp);
        submaps_.emplace_back(submap_ptr_temp);//注意这里会移走元数据
        //看看要不要进行回环优化 只要有子图就反向进行有概率的约束构建
    }
    if (!submaps_.empty())
    {
         publisher->Map_publish();
    }
    //发布地图
}
}//namespace
}