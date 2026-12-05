#include "rclcpp/rclcpp.hpp"
#include "client.hpp"
//客户端需要运行的客户端文件
int main(int argc,char**argv)
{
    rclcpp::init(argc,argv);

    rclcpp::WallRate loop_rate(4);//4Hz
    //前端应该运行sub节点 
    while (rclcpp::ok())
    {
        
    }
    
    rclcpp::shutdown();
}