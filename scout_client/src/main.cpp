#include "rclcpp/rclcpp.hpp"
#include "client.hpp"
//客户端需要运行的客户端文件
int main(int argc,char**argv)
{
    rclcpp::init(argc,argv);
    scout::client_options option;
    option.lenth = 10;//刚开始是10m * 10m
    option.wide = 10;
    option.resolution = 0.05;//5cm
    auto node = std::make_shared<scout::scout_client_node>(&option);//运行客户端

    boost::thread node_thread = boost::thread([node](){
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
        executor.add_node(node);
        executor.spin(); 
        rclcpp::shutdown();
    });
    
    rclcpp::Rate rate(5);//发布前端地图频率5hz
    while (rclcpp::ok())
    {
        node->check_and_insert_front_msg();
        rate.sleep();
    }
    rclcpp::shutdown();
    node_thread.join();
}