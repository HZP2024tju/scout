#ifndef _BASE_STRUCT_HPP_
#define _BASE_STRUCT_HPP_
#include "rclcpp/rclcpp.hpp"
#include "Eigen/Dense"
#include "ceres/ceres.h"
#include "ceres/jet.h"

#include <vector>

//为了防止循环嵌套出的下策  结构体文件

namespace scout
{

// 辅助：取 Jet/double 的数值部分
template <typename S>
inline double scalar_part(const S& v) { return static_cast<double>(v); }
template <typename S, int N>
inline float scalar_part(const ceres::Jet<S, N>& v) { return static_cast<double>(v.a); }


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
Pose_anglef(  Eigen::Vector2f d,float yaw_in) 
        : pose(d),yaw(yaw_in) {};

Pose_anglef( const float x,const float y,const float yaw_in) 
        : pose{x,y}  ,yaw(yaw_in) {};
Pose_anglef() = default;
};

struct Pose_angled
{
Eigen::Vector2d pose;
double yaw;
Pose_angled(  Eigen::Vector2d d,double yaw_in) 
        : pose(d),yaw(yaw_in) {};

Pose_angled( const double x,const double y,const double yaw_in) 
        : pose{x,y}  ,yaw(yaw_in) {};
Pose_angled() = default;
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
    Eigen::Vector2<uint32_t> Active_submap_ids;//这里就是两个地图 不需要考虑切换时的情况
    uint32_t id;
    
    std::vector<Eigen::Vector2f> point_cloud_local;//点云数据
    node_scan(scout::Pose_anglef& Pose, uint32_t id_in, std::vector<Eigen::Vector2f> point_cloud_global_in,uint32_t submap_id1,uint32_t submap_id2) :
    id(id_in),pose(Pose),point_cloud_local(std::move(point_cloud_global_in))
    {
        Active_submap_ids[0] = submap_id1;
        Active_submap_ids[1] = submap_id2;//两个前端活跃子图的id
    }

    node_scan(const std::shared_ptr<node_scan>& node_in):point_cloud_local(std::move(node_in->point_cloud_local))
    {
        pose = node_in->pose;
        id = node_in->id;
        Active_submap_ids =node_in->Active_submap_ids ;
    }
};

struct constraint 
{//约束结构体 @TODO 注意结构体的摆放顺序
scout::Pose_anglef pose;//节点在子图内的局部位姿
uint32_t submap_id;  // 'i' in the paper.
uint32_t node_id;      // 'j' in the paper.
enum Tag { FRONT_SUBMAP, BACKWARD_SUBMAP } tag;
    constraint(scout::Pose_anglef& Pose,uint32_t submap_id_in,uint32_t node_id_in,Tag tag_in)
    : pose(Pose),submap_id(submap_id_in),node_id(node_id_in),tag(tag_in) {}
    
    constraint(scout::Pose_anglef Pose,uint32_t submap_id_in,uint32_t node_id_in,Tag tag_in)
    : pose(Pose),submap_id(submap_id_in),node_id(node_id_in),tag(tag_in) {}

    constraint() : pose(), submap_id(0), node_id(0), tag(FRONT_SUBMAP) {}
};

struct submap_back
{//前后端通信用子图结构体
std::vector<uint16_t> flat_grid; //扁平化的位姿
scout::Pose_anglef Pose_origin;//子图的全局位姿 也就是原点的全局位姿
const uint32_t id;      //id
const uint32_t length;
const uint32_t wide;
const Eigen::Vector2i min_cell;   // 裁剪后左下角格子栅格坐标

//从局部栅格坐标获取index
uint16_t GetLocalFlatValue(Eigen::Vector2i local_pose) const
{
    if (local_pose.x() - min_cell.x() >= length || local_pose.x() - min_cell.x() <0
      || local_pose.y() - min_cell.y() >= wide || local_pose.y() - min_cell.y()<0)
    {
        return 0;//@TODO这里超出时是静默的 有没有方法抛出错误?
    }
    else
    {
        return flat_grid[local_pose.x() - min_cell.x() + length * (local_pose.y() - min_cell.y())];
    }
}

//从局部栅格坐标获取index
uint16_t GetLocalFlatValue(int x,int y) const
{
    if (x - min_cell.x() >= length || x - min_cell.x() <0
      || y- min_cell.y() >= wide || y - min_cell.y()<0)
    {
        return 0;//@TODO这里超出时是静默的 有没有方法抛出错误?
    }
    else
    {
        return flat_grid[x - min_cell.x() + length * (y - min_cell.y())];
    }
}

uint32_t GetLocalFlatIndex(Eigen::Vector2i& local_pose) const
{
    if (local_pose.x() - min_cell.x() >= length || local_pose.x() - min_cell.x() <0
      || local_pose.y() - min_cell.y() >= wide || local_pose.y() - min_cell.y()<0)
    {
        return 0;//@TODO这里超出时是静默的 有没有方法抛出错误?
    }
    else
    {
        return local_pose.x() - min_cell.x() + length * (local_pose.y() - min_cell.y());
    }
}

submap_back(scout::Pose_anglef& Pose, uint32_t id_in, std::vector<uint16_t> flat_grid_in,Eigen::Vector2i min_cell_in,
            uint32_t length_in,uint32_t wide_in) 
    : flat_grid(std::move(flat_grid_in)), // 这里依然是 move
      Pose_origin(Pose), 
      id(id_in),min_cell(min_cell_in),length(length_in),wide(wide_in) {}
      
submap_back(const std::shared_ptr<submap_back>& submap_in) 
    : flat_grid(std::move(submap_in->flat_grid)), // 这里依然是 move
      Pose_origin(submap_in->Pose_origin), 
      id(submap_in->id),min_cell(submap_in->min_cell),length(submap_in->length),wide(submap_in->wide) {}
};//在后端还原地图来进行发布



class RotationDeltaCostFunctor2D
{
 public:
    RotationDeltaCostFunctor2D(float angle_origin,const float wight) : wight_(wight),angle_(angle_origin)
    {};

  template <typename T>
  bool operator()(const T* const pose, T* residual) const
    {
        T angle_diff = pose[2] - T(angle_);
        T angle_diff_norm = ceres::atan2(
                    ceres::sin(angle_diff),
                    ceres::cos(angle_diff));//角度归一化
        residual[0] = T(wight_) * angle_diff_norm;
        return true;
    }
private:
    const float wight_;
    const float angle_;
};

class TranslationDeltaCostFunctor2D
{
 public:
    TranslationDeltaCostFunctor2D(float x,float y,const float wight) : wight_(wight),x_(x),y_(y)
    {};

   template <typename T>
  bool operator()(const T* const pose, T* residual) const {
    residual[0] = T(wight_) * (pose[0] - T(x_));
    residual[1] = T(wight_) * (pose[1] - T(y_));
    return true;
  }
private:
    const float wight_;
    const float x_;
    const float y_;
};

 //记录选项的结构体 向下传递
struct Options
{
    float hit_value;
    float miss_value;//栅格命中和未命中的odd更新值
    float vox_lenth;//体素滤波长  一般都是 1/分辨率
    float range_min;
    float range_max;
    double pose_trust_time;
    double odom_trust_time;
    double imu_trust_time;
    float laser_offset_x;//雷达相对于base_link的偏移
    float laser_offset_y;//雷达相对于base_link的偏移
    float laser_offset_angle;//雷达相对于base_link的偏移 我们是右手系逆时针为正
    int8_t  laser_follow_clock;//雷达是顺时针还是逆时针 1(true)为逆时针
    float laser_start;//雷达是顺时针还是逆时针 1(true)为逆时针 设置扫描起步，比如如果是360°顺时针，这里就是2pi
    uint16_t laser_hz;//雷达扫描频率
    bool see_map  ;//是否发布地图  0就是只会在结束时发一次地图并记录 1
    bool use_particle_scan; //是否使用粒子滤波粗匹配
    bool use_fix_pointcloud_with_imu;//使用去畸变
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
    uint16_t ceres_max_step;//ceres最大迭代时间与步长 前端
    double kSubpixelScale;//亚精度因子

    float translate_insert_filter_value;//平移多少就发布
    float rotation_insert_filter_value;//旋转多少度就发布
    uint16_t insert_count_building_max;//前端活跃子图最多插入扫描数

    std::string Back_topicname= "back_publish_map"; //后端地图发布名称
    std::string Front_topicname= "Front_publish_map";//前端

/*----------------   后端参数    -------------------*/
    uint8_t back_branch_depth; //分支定界图的深度
    float back_brachmatch_window_linear; // 搜索窗口向一侧的延伸
    float back_brachmatch_window_angle_step;  //搜索窗口的角度步长
    float back_brachmatch_score_min;//分支定界最小分数
    float back_ceres_max_time;
    uint16_t back_ceres_max_step;//ceres最大迭代时间与步长 后端
    float back_submap_sample;// 后端子图的构建率
    float back_nodescan_sample;//节点有多少个扫描点在地图以内就认为是有效的
    float back_buildconstraint_distance;//子图中心和node相隔多远可以构建回环约束
    uint16_t back_ceres_fix_local_step;
    float back_ceres_fix_local_time;//ceres在进行局部位姿修正时的最大迭代时间与步长 后端

    double back_Rotation_weight;
    double back_Translate_weight;//前端旋转和平移优化的权重
    double back_ceres_weight;//前端旋转和平移优化的权重
};
}
#endif