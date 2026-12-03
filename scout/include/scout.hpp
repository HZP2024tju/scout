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
namespace scout
{

class MapBuilder 
{       //总建图调度器
public:

    MapBuilder(const Options options):options_(options),uint15tofloat_table_(make_Uint15tofloat_table())
    {//@todo 这里应该按options选择是否使用imu odom等 
        //call_backs_ = std::make_shared<rclcpp::CallbackGroup>(rclcpp::CallbackGroupType::MutuallyExclusive, false);  好像没用上
        exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();

    }
      
    ~MapBuilder() {
        // 先让 ROS 2 关闭 退出阻塞 
        exec_->cancel();
        rclcpp::shutdown();
        //等待后台线程真正执行完毕
        if (exec_thread_.joinable()) {
            exec_thread_.join();
        }
    }

    void run()
    {   
        /* 测试用 @TODO 下面的选项改为可选的 */
        scaner.use_laser_node();

        exec_thread_ = boost::thread([this]() 
            {this->exec_->spin();});//分一个线程出去专门跑节点与回调 我们是事件驱动模型 所有节点启动必须在这之前
        
        
        rclcpp::WallRate loop_rate(100); 

        while (rclcpp::ok()) 
        {
            scaner.scan_build_front();//运行前端建图
            loop_rate.sleep(); 
        }
    }
private:
    std::mutex map_mutex_; // 保护地图的锁
    Options options_;

    //rclcpp::CallbackGroup::SharedPtr call_backs_;  //多线程回调函数组
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> exec_; //嵌入式平台（树莓派4b）性能有限，对于小开销的回调而言串行或许是更好的做法
    boost::thread exec_thread_;

    const std::shared_ptr<std::vector<float>> uint15tofloat_table_;

    scan scaner{exec_,&options_,uint15tofloat_table_ ,constraint_cloud_data_,node_data_,submap_data_};

    std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<submap_back>, 
    boost::lockfree::capacity<30>
    >> submap_data_;//无锁队列 向后端传输已冻结子图数据  向后传递

    std::shared_ptr<boost::lockfree::spsc_queue<
    constraint, 
    boost::lockfree::capacity<30>
    >> constraint_cloud_data_;//无锁队列 向后端传输约束

    std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<node_scan>, 
    boost::lockfree::capacity<30>
    >> node_data_;//无锁队列 向后端传输节点

};

} // namespace scout
#endif