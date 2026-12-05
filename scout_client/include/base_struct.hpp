#ifndef _BASE_STRUCT_HPP_
#define _BASE_STRUCT_HPP_
#include "rclcpp/rclcpp.hpp"
#include "Eigen/Dense"
#include <vector>

//为了防止循环嵌套出的下策  结构体文件

namespace scout
{
struct Pose_time 
{
rclcpp::Time stamp;
Eigen::Vector2f pose;
float yaw;

Pose_time( rclcpp::Time& t,  Eigen::Vector2f& d,float yaw_in) 
        : stamp(t), pose(d) ,yaw(yaw_in) {}
Pose_time() = default;
};

struct Pose_anglef
{
Eigen::Vector2f pose;
float yaw;
Pose_anglef(  Eigen::Vector2f& d,float yaw_in) 
        : pose(d),yaw(yaw_in) {};

Pose_anglef( const float x,const float y,const float yaw_in) 
        : pose{x,y}  ,yaw(yaw_in) {};
Pose_anglef() = default;
};

struct Scan_point_Msg
{
    float time_increment;//与上一个点的间隔
    float range;//距离
Scan_point_Msg( float t,float range_in) 
        :time_increment(t),range(range_in){}
};

   
struct node_scan
{//扫描节点
    Pose_anglef pose;
    uint32_t id;
    
    std::vector<Eigen::Vector2f> point_cloud_global;//点云数据
    node_scan(scout::Pose_anglef& Pose, uint32_t id_in, std::vector<Eigen::Vector2f> point_cloud_global_in) :
    id(id_in),pose(Pose),point_cloud_global(std::move(point_cloud_global_in)){}

    node_scan(const std::shared_ptr<node_scan>& node_in):point_cloud_global(std::move(node_in->point_cloud_global))
    {
        pose = node_in->pose;
        id = node_in->id;
    }
};

struct constraint 
{//约束结构体 @TODO 注意结构体的摆放顺序
scout::Pose_anglef pose;//节点局部位姿
uint32_t submap_id;  // 'i' in the paper.
uint32_t node_id;      // 'j' in the paper.
enum Tag { FRONT_SUBMAP, BACKWARD_SUBMAP } tag;
    constraint(scout::Pose_anglef& Pose,uint32_t submap_id_in,uint32_t node_id_in,Tag tag_in)
    : pose(Pose),submap_id(submap_id_in),node_id(node_id_in),tag(tag_in) {}
    
    constraint() : pose(), submap_id(0), node_id(0), tag(FRONT_SUBMAP) {}
};

struct submap_back
{//前后端通信用子图结构体
std::vector<uint16_t> flat_grid; //扁平化的位姿
scout::Pose_anglef Pose_origin;//子图的全局位姿
const uint32_t id;      //id
const uint32_t lenth;
const uint32_t wide;
const Eigen::Vector2i min_cell;   // 裁剪后左下角格子栅格坐标
submap_back(scout::Pose_anglef& Pose, uint32_t id_in, std::vector<uint16_t> flat_grid_in,Eigen::Vector2i min_cell_in,
            uint32_t lenth_in,uint32_t wide_in) 
    : flat_grid(std::move(flat_grid_in)), // 这里依然是 move
      Pose_origin(Pose), 
      id(id_in),min_cell(min_cell_in),lenth(lenth_in),wide(wide_in) {}
      
submap_back(const std::shared_ptr<submap_back>& submap_in) 
    : flat_grid(std::move(submap_in->flat_grid)), // 这里依然是 move
      Pose_origin(submap_in->Pose_origin), 
      id(submap_in->id),min_cell(submap_in->min_cell),lenth(submap_in->lenth),wide(submap_in->wide) {}
};//在后端还原地图来进行发布

 //记录选项的结构体 向下传递
struct Options
{
    int vox_lenth;//体素滤波长  一般都是 1/分辨率
    double pose_trust_time;
    double odom_trust_time;
    double imu_trust_time;
    float laser_offset_x;//雷达相对于base_link的偏移
    float laser_offset_y;//雷达相对于base_link的偏移
    float laser_offset_angle;//雷达相对于base_link的偏移 我们是右手系逆时针为正
    bool  laser_follow_clock;//雷达是顺时针还是逆时针 1(true)为逆时针
    float laser_start;//雷达是顺时针还是逆时针 1(true)为逆时针 设置扫描起步，比如如果是360°顺时针，这里就是2pi
    uint16_t laser_hz;//雷达扫描频率
    uint32_t point_cloud_size ;//360  //请在运行前确定 雷达单次扫描最大点云数
    bool see_map  ;//是否发布地图  0就是只会在结束时发一次地图并记录 1
    bool use_particle_scan; //是否使用粒子滤波粗匹配
    float angle_search_window;//醋扫的角度窗口 最高是360°
    float linear_search_window;//粗扫的线性窗口
    float search_step_linear;//线性搜索步长
    float angle_cost_weight_;
    float linear_cost_weight_;//粗搜索的时候相对原点移动的损耗
    float submap_lenth;
    float submap_wide;//子图的实际长和宽
    float resolution;//地图分辨率

    double Rotation_weight;
    double Translate_weight;//前端旋转和平移优化的权重
    double Front_ceres_weight;//前端旋转和平移优化的权重
    float ceres_max_time;
    float ceres_max_step;//ceres最大迭代时间与步长 前端
    double kSubpixelScale;//亚精度因子
    float value_hit;
    float value_miss;//命中/空闲的概率

    float translate_insert_filter_value;
    float rotation_insert_filter_value;
    uint16_t insert_count_building_max;//前端活跃子图最多插入扫描数

    std::string Back_topicname= "back_publish_map"; //后端地图发布名称
    std::string Front_topicname=    "Front_publish_map";//前端
};
}
#endif