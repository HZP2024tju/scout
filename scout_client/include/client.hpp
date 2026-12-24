#ifndef _CLIENT_HPP_
#define _CLIENT_HPP_

#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include "Eigen/Dense"
#include <memory>
#include "boost/lockfree/spsc_queue.hpp"
#include "boost/thread/mutex.hpp"
#include "boost/thread.hpp"
#include <tf2/utils.h>
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp" // 关键：引入 fromMsg 的声明

#include "base_struct.hpp"
#include "scout_msg/msg/submap_grid.hpp"
#include "scout_msg/msg/submap_list.hpp"

namespace scout
{
inline int fast_floor(float x)
{
    // 利用 C++ 默认的向零截断特性，对负数做特殊处理
    int i = static_cast<int>(x);
    return (x < 0 && i != x) ? i - 1 : i;
}

struct client_options
{
    float resolution;
    float lenth;
    float wide;//实际长宽
    client_options(float lenth_in,float wide_in,float resolution_in): lenth(lenth_in),wide(wide_in),resolution(resolution_in)
    {}
    client_options() = default;
};


class scout_client_node : public rclcpp::Node
{
public:
    scout_client_node(client_options* options,std::string Sub_topicname = "back_publish_map",std::string Pub_topicname= "map") ;

    //放在主循环里面来对消息进行处理 这个函数是线程安全的
    void check_and_insert_front_msg();
    
private:
    void msg_grid_extend(Eigen::AlignedBox2i current_box)
    {//传入扩增盒
        Eigen::Vector2i current_min(-static_cast<int>(lenth_),-static_cast<int>(wide_));//自动先乘2
        Eigen::Vector2i current_max(lenth_,wide_);
        
        while (current_max.x() < current_box.max().x() || current_max.y() < current_box.max().y() || 
            current_min.x() > current_box.min().x() || current_min.y() > current_box.min().y()) 
        {
            current_max = current_max.array() * 2;
            current_min = current_min.array() * 2;//我们的min点一定是负的
        }
        uint32_t new_lenth = current_max.x()- current_min.x()+1;
        uint32_t new_wide = current_max.y()- current_min.y()+1;

        std::vector<int8_t> new_grid;
    
        const int x_offset = min_cell.x() - current_min.x(); //倍增以后的偏移
        const int y_offset = min_cell.y() - current_min.y(); //倍增以后的偏移  请避免除2

        new_grid.resize(static_cast<size_t>(new_lenth)*static_cast<size_t>(new_wide),-1);
        for (size_t i = 0; i < wide_; ++i)
        {
            memcpy( &(new_grid[(y_offset+i)*new_lenth + x_offset]),&(map_.data[i*lenth_]),lenth_*sizeof(int8_t));//这样可以保证前后get index的一致性
        }
        
        map_.data = std::move(new_grid);
        lenth_ = new_lenth;
        wide_ = new_wide;
        max_cell = current_max;
        min_cell = current_min;
        map_.info.width  =lenth_;
        map_.info.height = wide_;
        map_.info.origin.position.x = (min_cell.x())* resolution_;   // 左下角世界坐标 这里不用+0.5
        map_.info.origin.position.y = (min_cell.y())* resolution_;

        max_grid_box_.extend(max_cell);
        max_grid_box_.extend(min_cell);
    }

    void back_recv_callback(const scout_msg::msg::SubmapList::SharedPtr msg) //两个回调调用同一个
    {//话题回调函数   基于标准消息   
        RCLCPP_INFO(this->get_logger(),"客户端收到子图表\n");

        //先看看要不要扩增
        Eigen::AlignedBox2i current_box;

        for (auto& submap : msg->submaps)
        {
            Eigen::Vector2f submap_origin(submap.x,submap.y);

            Eigen::Vector2f submap_offset((std::abs(submap.lenth * cos(submap.yaw))+std::abs(submap.width*sin(submap.yaw)))/2.0,
                                        (std::abs(submap.lenth * sin(submap.yaw))+std::abs(submap.width*cos(submap.yaw)))/2.0);
            Eigen::Vector2f submap_min_world =submap_origin - submap_offset* submap.resolution ;//计算正确的最小边界点

            Eigen::Vector2i submap_min(fast_floor((submap_min_world.x())*inv_resolution_),
                                    fast_floor((submap_min_world.y())*inv_resolution_));//切换为原点为0，0栅格下的点

            Eigen::Vector2f submap_max_world =submap_origin + submap_offset* submap.resolution ;//计算正确的最小边界点

            Eigen::Vector2i submap_max(fast_floor((submap_max_world.x())*inv_resolution_),
                                    fast_floor((submap_max_world.y())*inv_resolution_));//切换为原点为0，0栅格下的点
            current_box.extend(submap_min);
            current_box.extend(submap_max);//按子图扩增
        }
        
        boost::mutex::scoped_lock lock(map_mutex_);
        if (!max_grid_box_.contains(current_box.max()) || !max_grid_box_.contains(current_box.min()) )
        {//如果需要扩增
            msg_grid_extend(current_box);
        }

        //按子图表更新地图
        for(auto& submap : msg->submaps)
        {
            Eigen::Rotation2Df R(submap.yaw);
            Eigen::Vector2f submap_origin(submap.x,submap.y);

            for (size_t i = 0; i < submap.data.size(); ++i)
            {
                Eigen::Vector2f point_world =((R* (Eigen::Vector2i{ (i % submap.lenth) + submap.min_grid_x, submap.min_grid_y - (i/submap.lenth)-1+submap.width}.cast<float>() * submap.resolution)
                                            +   submap_origin) * inv_resolution_);//先计算相对坐标然后换为世界坐标最后转为我们的栅格
                Eigen::Vector2i point_grid(fast_floor(point_world.x()),fast_floor(point_world.y()));
                if(max_grid_box_.contains(point_grid))
                {//以防万一再检查一次
                    point_grid -= min_cell;
                    map_.data[point_grid.x() + point_grid.y()*lenth_ ] = submap.data[i];//更新点 这里肯定会被反复更新，正好就拿最新的map作为数据了
                }
            }
            
        }

        //发布地图
        map_.header.stamp = this->now();
        pub_->publish(map_);  //前后端用的同一个发布器  但是我们调用后端比较少而且前端有缓存队列
        
    }

    void front_active0_recv_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        front_active0_msgs_.push(msg);
        //我们仅推入就行了
    }

    void front_active1_recv_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        front_active1_msgs_.push(msg);
        //我们仅推入就行了
    }
    
    boost::mutex map_mutex_;

    double last_front_recv_time_=0;

    Eigen::AlignedBox2i max_grid_box_;//栅格最大最小盒 实际上是基于原点的所以可以直接和世界坐标转换

    Eigen::Vector2i min_cell;
    Eigen::Vector2i max_cell;

    uint32_t lenth_;
    uint32_t wide_;

    double resolution_;
    float inv_resolution_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_;    
    rclcpp::Subscription<scout_msg::msg::SubmapList>::SharedPtr sub_; 
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_active0_, sub_active1_;

    boost::lockfree::spsc_queue<nav_msgs::msg::OccupancyGrid::SharedPtr, boost::lockfree::capacity<100>> front_active0_msgs_,front_active1_msgs_;
    
    nav_msgs::msg::OccupancyGrid map_;
};
}
#endif