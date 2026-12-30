#ifndef _SCOUT_HPP_
#define _SCOUT_HPP_
#include <vector>
#include <mutex>
#include <memory>
#include "boost/lockfree/spsc_queue.hpp"
#include "boost/thread/thread.hpp"
#include "rclcpp/rclcpp.hpp"

#include "submap.hpp"
#include "scan.hpp"
#include "sensor/imu.hpp"
#include "base_struct.hpp"
#include "value_tables.hpp"
#include "pose_graph.hpp"
namespace scout
{

class MapBuilder 
{       //总建图调度器
public:

    MapBuilder(Options* options):options_(options),uint15tofloat_table_(make_Uint15tofloat_table())
    {//@todo 这里应该按options选择是否使用imu odom等 
        //call_backs_ = std::make_shared<rclcpp::CallbackGroup>(rclcpp::CallbackGroupType::MutuallyExclusive, false);  好像没用上
        

    }
      
    ~MapBuilder() {
        // 先让 ROS 2 关闭 退出阻塞 
        exec_->cancel();
        rclcpp::shutdown();
        //等待后台线程真正执行完毕
        if (exec_thread_.joinable()) {
            exec_thread_.join();
        }
        if (back_thread_.joinable()) back_thread_.join();

    }

    void run()
    {   
        /* 测试用 @TODO 下面的选项改为可选的 */
        scaner.use_laser_node();
        
        exec_thread_ = boost::thread([this]() 
            {this->exec_->spin();});//分一个线程出去专门跑节点与回调 我们是事件驱动模型 所有节点启动必须在这之前

        //申请线程运行 当然要确定节点已经全部add了
        
        back_thread_ = boost::thread([this]() 
        {
            rclcpp::WallRate loop_rate(2);//2Hz 

            while (rclcpp::ok()) 
            {
                this->back_builder.recv_submap();//后端接收数据与发布地图
                loop_rate.sleep(); 
            }
        });//这样申请线程真的正确吗
        
        rclcpp::WallRate loop_rate(10);//10Hz 

        while (rclcpp::ok()) 
        {
            scaner.scan_build_front();//运行前端建图
            loop_rate.sleep(); 
        }
    }
private:
    Options* options_;

    //rclcpp::CallbackGroup::SharedPtr call_backs_;  //多线程回调函数组
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
                         //嵌入式平台（树莓派4b）性能有限，对于小开销的回调而言串行或许是更好的做法    这个必须写在最上面 @TODO优化这里的写法
    boost::thread exec_thread_;
    boost::thread back_thread_;

    const std::shared_ptr<std::vector<float>> uint15tofloat_table_;    

     // 队列要在 scaner/back_builder 之前声明 + 初始化
    using SubmapQueue  = boost::lockfree::spsc_queue<std::shared_ptr<submap_back>, boost::lockfree::capacity<30>>;
    using ConstraintQ  = boost::lockfree::spsc_queue<constraint, boost::lockfree::capacity<30>>;
    using NodeQueue    = boost::lockfree::spsc_queue<std::shared_ptr<node_scan>, boost::lockfree::capacity<30>>;

    std::shared_ptr<SubmapQueue>  submap_data_           = std::make_shared<SubmapQueue>();
    std::shared_ptr<ConstraintQ>  constraint_cloud_data_ = std::make_shared<ConstraintQ>();
    std::shared_ptr<NodeQueue>    node_data_             = std::make_shared<NodeQueue>();
    
    scan scaner{exec_, options_, uint15tofloat_table_,
                constraint_cloud_data_, node_data_, submap_data_};
    graph::optimizen_builder back_builder{exec_, options_,uint15tofloat_table_,
                constraint_cloud_data_, node_data_, submap_data_};

};

} // namespace scout
#endif