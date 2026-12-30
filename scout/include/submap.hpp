#ifndef _SUBMAP_HPP_
#define _SUBMAP_HPP_
#include <memory>
#include <Eigen/Dense>
#include "grid2d.hpp"
#include "boost/lockfree/spsc_queue.hpp"
#include <nav_msgs/msg/occupancy_grid.hpp>

#include "compute.hpp"
#include "settings.hpp"
#include "base_struct.hpp"
#include "submap.hpp" // 替换为实际头文件路径
namespace scout
{
class Submap2D;//向前声明


//前端活跃子图发布节点  请声明为sharedptr  活跃子图建立时向下传递
class Front_map_publisher : public rclcpp::Node 
{
public:

    ///active_grid_0 /active_grid_1
    Front_map_publisher(std::string topic_name) ;

    // 供 SLAM 主线程调用的更新接口 不检查溢出 因为这个与grid同步大小 与grid更新同步
    void UpdateCell(std::vector<uint32_t>& renew_arr,Submap2D * submap) ;

    //子图进行扩张/重置时必须要调整消息
    void AdjustMapMsg(Submap2D * submap);
    //根据grid拓展
    void extend(Submap2D * submap);
    
    //切换子图数据 在子图初始化时进行
    void ResetBySubmap(Submap2D * submap) ;

    //注意！不要与子图更新多线程调用
    void PublishGrid() 
    { 
        // 更新时间戳   这里会造成阻塞吗？
        grid_msg_.header.stamp = this->now();
        grid_pub_->publish(grid_msg_);
    }
private:
    
    inline uint32_t grid_indexToOccu_index(uint32_t flat_index,grid2d& grid) const 
    {
        return flat_index%grid.lenth_ +  (grid.wide_ - (flat_index/grid.lenth_) - 1) * grid.lenth_;
    }
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
    nav_msgs::msg::OccupancyGrid grid_msg_; // 持久化的消息对象 如果类已经在堆上(shared_ptr)了的话那么这个在堆上
};


class Submap2D
{
    //前端子图
public:
    Submap2D(const Pose_anglef& world_origin,const std::shared_ptr<std::vector<float>> uint15tofloat_table,
    const std::shared_ptr<std::vector<uint16_t>> odd_hit_table,
    const std::shared_ptr<std::vector<uint16_t>> odd_miss_table,uint32_t id ,std::shared_ptr<Front_map_publisher> front_map_publisher_node,
    const Options* option);   //起始世界位姿       转换表    设置   

    const uint16_t GetProbability_global(float x,float y);

    const uint16_t GetProbability_local(float x,float y);

    inline Pose_anglef Get_world2localPose(Pose_anglef& node_pose)
    {
      return Pose_anglef(R_World2Submap * (node_pose.pose - Pose_origin.pose),node_pose.yaw - Pose_origin.yaw);
    }

    void insert(Pose_anglef& pose_best_global,std::vector<Eigen::Vector2f>& point_cloud_global,const std::vector<Eigen::Vector2f>& miss_points);

    void RayToRenewGrid(const Eigen::Vector2i& point_begin,
                                const Eigen::Vector2i& point_end,
                              std::shared_ptr<std::vector<uint16_t>>table,std::vector<uint32_t>& renew_point,const double& inv_kSubpixelScale_);

    void Reset(const Pose_anglef& world_origin,uint16_t id_in)
    { 
      grid_.Reset(option_->submap_lenth * inv_resolution_,option_->submap_wide * inv_resolution_) ;
      cos_yaw_=std::cos(world_origin.yaw);
      sin_yaw_=std::sin(world_origin.yaw);
      R_World2Submap = Eigen::Rotation2Df(-world_origin.yaw);
      id = id_in;
      Pose_origin = world_origin;
      front_map_publisher_node_->ResetBySubmap(this); //重置发布地图数据
    }
                            
template <typename T> //用local点云获取数据
inline T GetlocalLinearFloatProbability(T x,T y)//使用双线性插值获取可微概率 ceres用
const {//@TODO试试双三次插值看看
    //输入点的局部位姿
    int x0 = static_cast<int>(compute::fast_floor(scalar_part(x)*inv_resolution_ ));
    int y0 = static_cast<int>(compute::fast_floor(scalar_part(y)*inv_resolution_ ));//变为栅格点
    int x1 = x0 + 1;
    int y1 = y0 + 1;
    
    if (!grid_.known_cells_box_.contains(Eigen::Vector2i(x0, y0)) ||!grid_.known_cells_box_.contains(Eigen::Vector2i(x1, y1)))
    {
      return T(unknow_value);//这样做是不是不太好？@TODO
    }
    
    T dx = x * T(inv_resolution_)- T(x0);
    T dy = y * T(inv_resolution_)- T(y0);

    T p00 = T((*uint15tofloat_table_)[grid_.Get_ProbabilityUncheck(x0, y0)]); //前面已经检查过knowbox的话这里就不再检查溢出了
    T p10 = T((*uint15tofloat_table_)[grid_.Get_ProbabilityUncheck(x1, y0)]);
    T p01 = T((*uint15tofloat_table_)[grid_.Get_ProbabilityUncheck(x0, y1)]);
    T p11 = T((*uint15tofloat_table_)[grid_.Get_ProbabilityUncheck(x1, y1)]);

    T p0 = p00 * (T(1.0) - dx) + p10 * dx;
    T p1 = p01 * (T(1.0) - dx) + p11 * dx;
    
    return p0 * (T(1.0) - dy) + p1 * dy;
}

  uint16_t id;
  grid2d grid_;//子图对应的概率栅格
  Pose_anglef Pose_origin;//子图全局位姿
  const float inv_resolution_;//分辨率的逆 如 1.0/0.05
  const float resolution_;
  std::shared_ptr<Front_map_publisher> front_map_publisher_node_;//分配的发布节点
  
 private:
   
    const Options* option_;
    const double kSubpixelScale_;//亚精度因子
     // 初始化时算好，后续永不改变
    float cos_yaw_;
    float sin_yaw_;
    Eigen::Rotation2Df R_World2Submap;//前端子图的位姿不会变 这里static就行

    std::vector<Eigen::Vector2f> point_cloud_local;//防止反复申请 

    std::vector<uint32_t> hit_points_renew;
    std::vector<uint32_t> miss_points_renew; //制造数组防止重复申请空间

    const std::shared_ptr<std::vector<float>> uint15tofloat_table_;//uint16/2转float的表格
    const std::shared_ptr<std::vector<uint16_t>> odd_hit_table_; //odd命中更新表格
    const std::shared_ptr<std::vector<uint16_t>> odd_miss_table_; //odd空闲更新表格
};

//活跃子图管理
class ActiveSubmaps2D 
{
 public:
   ActiveSubmaps2D(Options* option,const std::shared_ptr<std::vector<float>> uint15tofloat_table,std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<submap_back>, 
    boost::lockfree::capacity<30>
    >>& submap_data,std::shared_ptr<Front_map_publisher> front_map_publisher_node_0,std::shared_ptr<Front_map_publisher> front_map_publisher_node_1);

  void insert(Pose_anglef& pose_best_global,std::vector<Eigen::Vector2f>& point_cloud_global,const std::vector<Eigen::Vector2f>& miss_points);
   const uint16_t GetProbability_global(float x,float y) ;
   const uint16_t GetProbability_local(float x,float y) ;

  inline Submap2D* GetActiveSubmapMatchingPtr()
  {
    return &submaps_[matching_map_];
  }

  inline Submap2D* GetActiveSubmapbuildingPtr()
  {
    return &submaps_[1^matching_map_];
  }

  inline void Publish_active_map()
  {//发布
    for(auto& submap : submaps_)
    {
        submap.front_map_publisher_node_->PublishGrid();
    }
#if SCOUT_DEBUG_MODE
    RCLCPP_INFO(GetActiveSubmapMatchingPtr()->front_map_publisher_node_->get_logger(),"已成功发布活跃地图");
#endif
  }
  std::vector<Submap2D> submaps_; //两个map
  uint16_t scan_limit;
  uint16_t map_num_id_;//分配到哪个id了
  
private:
  const Options* option_;
  uint8_t matching_map_;//正在使用哪一张活跃地图作为匹配

  uint16_t insert_count_matching_;//旧子图已经插入了多少帧扫描
  uint16_t insert_count_building_;//新来的子图已经插入了多少帧扫描
  const uint16_t insert_count_building_max_;//最大插入扫描

  const std::shared_ptr<Front_map_publisher> front_map_publisher_node_0_;
  const std::shared_ptr<Front_map_publisher> front_map_publisher_node_1_;//前端传进来的两个发布节点

  const std::shared_ptr<std::vector<float>> uint15tofloat_table_;//uint16/2转float的表格
  const std::shared_ptr<std::vector<uint16_t>> odd_hit_table_; //odd命中更新表格
  const std::shared_ptr<std::vector<uint16_t>> odd_miss_table_; //odd空闲更新表格

  const std::shared_ptr<boost::lockfree::spsc_queue<
  std::shared_ptr<submap_back>, 
  boost::lockfree::capacity<30>
  >>& submap_data_;//无锁队列 向后端传输已冻结子图数据  向后传递
};



}
#endif