#ifndef _POSE_GRAPH_HPP_
#define _POSE_GRAPH_HPP_

#include <nav_msgs/msg/occupancy_grid.hpp>
#include "boost/lockfree/spsc_queue.hpp"
#include "Eigen/Dense"
#include <memory>
#include <array>
#include "absl/container/node_hash_map.h"
#include "ceres/ceres.h"
#include "absl/container/flat_hash_map.h"//absl 20220623

#include "base_struct.hpp"
#include "compute.hpp"
#include "branchmap.hpp"
#include "compute.hpp"
#include "scout_msg/msg/submap_grid.hpp"
#include "scout_msg/msg/submap_list.hpp"
namespace scout
{
namespace graph
{

struct Submap_graph
{//同时保存子图和发布的结构体，便于vector维护局部连续性
    submap_back submap;
    BranchMaps branch;
    uint32_t sample_count;
    uint32_t visit_count;
    uint8_t branch_depth;
    Submap_graph(const std::shared_ptr<submap_back>& submap_in,uint8_t branch_depth_in):submap(submap_in),branch(submap,branch_depth_in)  //这里是零拷贝，已经处理好了
    { //先进行初始化列表后进行构造函数
        sample_count = 0;
        visit_count = 0;
        branch_depth=branch_depth_in;
    }

    uint16_t Get_BranchMap_value(Eigen::Vector2i pose,uint8_t stack_depth)
    {
        if (stack_depth > branch_depth || stack_depth==0||pose.x() - submap.min_cell.x() >= submap.length 
        ||pose.x() - submap.min_cell.x() <0 || pose.y() -submap. min_cell.y() >= submap.wide ||pose. y() - min_cell.y()<0) 
        {
            return unknow_value;
        }

        return branch.BranchmapStack[stack_depth-1][submap.GetLocalFlatIndex(pose)];//获取对应深度下的值
    }
};


class Back_Fix_Cost_Function2D 
{ //后端点云代价函数
public:
Back_Fix_Cost_Function2D(const submap_back& submap,
                    const std::vector<Eigen::Vector2f>& pointcloud_node_local,Pose_anglef node_local_best_pose,const std::vector<float>& table, double weight, float inv_resolution)
    : pointcloud_node_local_(pointcloud_node_local), submap_(submap), uint15tofloat_table_(table),
      weight_(weight), inv_resolution_(inv_resolution),node_local_pose_(node_local_best_pose) {}

template <typename T> //用local点云获取数据
inline T GetlocalLinearFloatProbability(T x,T y)//使用双线性插值获取可微概率 ceres用
const {//@TODO试试双三次插值看看
    //输入点的局部位姿
    int x0 = static_cast<int>(compute::fast_floor(scalar_part(x)*inv_resolution_ ));
    int y0 = static_cast<int>(compute::fast_floor(scalar_part(y)*inv_resolution_ ));//变为栅格点
    int x1 = x0 + 1;
    int y1 = y0 + 1;

    T dx = x *T(inv_resolution_) - T(x0);
    T dy = y *T(inv_resolution_) - T(y0); //由于局部点云已经是格了，不需要再进行分辨率还原

    T p00 = T(uint15tofloat_table_[submap_.GetLocalFlatValue(x0, y0)]); //前面已经检查过knowbox的话这里就不再检查溢出了
    T p10 = T(uint15tofloat_table_[submap_.GetLocalFlatValue(x1, y0)]);
    T p01 = T(uint15tofloat_table_[submap_.GetLocalFlatValue(x0, y1)]);
    T p11 = T(uint15tofloat_table_[submap_.GetLocalFlatValue(x1, y1)]);

    T p0 = p00 * (T(1.0) - dx) + p10 * dx;
    T p1 = p01 * (T(1.0) - dx) + p11 * dx;

    return p0 * (T(1.0) - dy) + p1 * dy;
}

template <typename T>
bool operator()(const T* const node_pose_local, T* residual) const 
{
    //这是一个计算残差的函数
    const Eigen::Matrix<T, 2, 1> offset(
    node_pose_local[0],
    node_pose_local[1]);

    const Eigen::Rotation2D<T> R(node_pose_local[2]);
    for (size_t i = 0; i < pointcloud_node_local_.size(); ++i)
    {
        const Eigen::Matrix<T, 2, 1> point =R *pointcloud_node_local_[i].cast<T>() + offset; 
        residual[i] =  (T(1.0) - GetlocalLinearFloatProbability(point(0),point(1))) * T(weight_);//计算残差
    }
    return true;
}

private:
    const Pose_anglef node_local_pose_;
    const std::vector<Eigen::Vector2f>& pointcloud_node_local_;
    const submap_back& submap_;
    const std::vector<float>& uint15tofloat_table_;
    const double weight_;
    const double inv_resolution_;
};//自动选用了动态    默认为QR求解        @TODO从自定的块中获取


class Back_Constraint_Cost_Function2D 
{ //后端约束残差函数  对于每一个约束都构建

public:
    Back_Constraint_Cost_Function2D(const Pose_anglef& node_pose_best_local,const double Translation_weight,const double angle_weight)
        :Translation_weight_(Translation_weight),angle_weight_(angle_weight)
    {
        node_local_best_yaw_ = node_pose_best_local.yaw;
        node_local_best_x_ = node_pose_best_local.pose.x();
        node_local_best_y_ = node_pose_best_local.pose.y();
    }

    template <typename T>
    bool operator()(
        const T* const submap,
        const T* const node,
        T* residual) const
    {
        const T dx = node[0] - submap[0];
        const T dy = node[1] - submap[1];

        const T c = ceres::cos(submap[2]);
        const T s = ceres::sin(submap[2]);

        // 实际相对平移
        const T x = c * dx + s * dy;
        const T y = -s * dx + c * dy; 

        // 相对角度误差
        const T dtheta =
            node[2] - submap[2] - T(node_local_best_yaw_);

        residual[0] = T(Translation_weight_) * (x - T(node_local_best_x_));
        residual[1] = T(Translation_weight_) * (y - T(node_local_best_y_)); //我们期望把实际位姿尽量拉近最优位姿

        residual[2] = T(angle_weight_) * ceres::atan2(
            ceres::sin(dtheta),
            ceres::cos(dtheta));

        return true;
    }
    double node_local_best_yaw_;
    double node_local_best_x_;
    double node_local_best_y_;
    const double Translation_weight_;
    const double angle_weight_;
};


class back_map_publisher : public rclcpp::Node 
{//后端地图发布
public:
    back_map_publisher(Options* option,std::string topicname= "back_publish_map") : Node(topicname) ,resolution_(option->resolution)
    {
        auto qos = rclcpp::QoS(1).transient_local();//@TODO搞明白qos是干嘛的
        // 创建 Publisher 和 Subscriber
        pub_ = this->create_publisher<scout_msg::msg::SubmapList>(topicname, qos);//其实不需要qos huh
        submap_pub_list_.header.frame_id = "map" ;//@TODO 这里要填什么啊到底
       // maps_ = std::make_shared<visualization_msgs::msg::MarkerArray>();//这样是对的吗？
    }

    void MakeMapData(const std::shared_ptr<submap_back>& submap_in) 
    {
        auto& submap_new = submap_pub_list_.submaps.emplace_back(); //创建新的子图

        submap_new.id = submap_in->id;
        submap_new.lenth = submap_in->length;
        submap_new.width = submap_in->wide;
        submap_new.min_grid_x = submap_in->min_cell.x();
        submap_new.min_grid_y = submap_in->min_cell.y();
        submap_new.x = submap_in->Pose_origin.pose.x();
        submap_new.y = submap_in->Pose_origin.pose.y();
        submap_new.yaw = submap_in->Pose_origin.yaw;
        submap_new.resolution = resolution_;
        submap_new.data.reserve(submap_in->flat_grid.size());
        for(auto& point : submap_in->flat_grid)
        {
            submap_new.data.emplace_back(compute::Uint15ToOccupancy(point));
        }
        
    }

    inline void Map_publish()
    {
      submap_pub_list_.header.stamp = this->now();
      pub_->publish(submap_pub_list_);
    }

    scout_msg::msg::SubmapList submap_pub_list_;
private:
    rclcpp::Publisher<scout_msg::msg::SubmapList>::SharedPtr pub_;    
    const float resolution_;
    
};

class optimizen_builder
{//后端建图中控
    public:
    optimizen_builder(rclcpp::executors::SingleThreadedExecutor::SharedPtr& exec,Options* option,std::shared_ptr<std::vector<float>> uint15tofloat_table,
    std::shared_ptr<boost::lockfree::spsc_queue<
    constraint, 
    boost::lockfree::capacity<30>
    >>& constraint_cloud_data,
    const std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<node_scan>, 
    boost::lockfree::capacity<30>
    >>&node_data,
    std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<submap_back>, 
    boost::lockfree::capacity<30>
    >>& submap_data);


    void add_node(std::shared_ptr<node_scan>& node_ptr);
    void add_submap(std::shared_ptr<submap_back>& submap_ptr);
    void recv_submap();

    const float resolution_;
    const float inv_resolution_;
    const uint8_t back_branch_depth_;//分支定界深度
    const float back_brachmatch_window_linear_; // 搜索窗口向一侧的延伸
    const float back_brachmatch_window_angle_step_;  //搜索窗口的角度步长
    const float back_brachmatch_score_min_;
    const float back_ceres_max_time_;
    const uint16_t back_ceres_max_step_;//ceres最大迭代时间与步长 后端
    const float back_submap_sample_;
    const float back_nodescan_sample_;//节点有多少个扫描点在地图以内就认为是有效的
    const float back_buildconstraint_Squared_distance_;//子图中心和node相隔多远可以构建回环约束
    const uint16_t back_ceres_fix_local_step_;
    const float back_ceres_fix_local_time_;

    const double back_Rotation_weight_;
    const double back_Translate_weight_;//前端旋转和平移优化的权重
    const double back_ceres_weight_;//点云匹配优化的权重

    const double back_graph_weight_Trans_;
    const double back_graph_weight_roll_;

    ceres::Problem graph_problem;

    absl::node_hash_map<uint32_t, std::array<double, 3>> ceres_submaps_pose;//这里为了方便计算发布用的是子图的左下角位姿
    absl::node_hash_map<uint32_t, std::array<double, 3>> ceres_nodes_pose; //给ceres用的子图和node的待优化位姿

    const std::shared_ptr<back_map_publisher> publisher;

    private:
    struct pose_score
    {
        Pose_anglef pose;
        float   score;
        uint32_t point_cloud_index;

        pose_score(Pose_anglef pose_in,
        float   score_in,
        uint32_t point_cloud_index_in):pose(pose_in),score(score_in),point_cloud_index(point_cloud_index_in)
        {}

        pose_score() = default;
    };

    struct alignas(64) ThreadBestPoseResult 
    {
        pose_score pose;
        // 让编译器自动帮我们填充剩余空间到 64 字节来防止伪共享
    };

    void build_backward_constraint(Submap_graph& submap,node_scan& node);
    float Score_by_branch_IndexAndOffset(std::vector<Eigen::Vector2f>& point_clouds,uint32_t index,Eigen::Vector2f node_offset, size_t point_cloud_size,Submap_graph& submap,uint8_t stack_depth);

    //输入多个角度点云 带分数位姿 累计子图局部偏移 点云大小 子图 当前搜索深度 搜索限制    返回最佳偏移量
    Eigen::Vector2f BranchAndBound(std::vector<Eigen::Vector2f>& point_clouds,pose_score& pose,Eigen::Vector2f node_offset,size_t point_cloud_size,Submap_graph& submap,uint16_t depth,Eigen::Vector4f& linear_bound);

    /*我们的做法是，先将约束推入后进先出队列，这时候由于前端的子图还没完成构建，
    约束还需要等一会，到子图传到后端的时候，我们可以搜索到子图id的时候，就允许继续构建残差块*/
    void Build_constraint_ResidualBlock();

    void graph_optimizen();
    Pose_angled local_to_global_{0., 0., 0.};

    const std::shared_ptr<boost::lockfree::spsc_queue<
    constraint, 
    boost::lockfree::capacity<30>
    >>& constraint_cloud_data_;//无锁队列 向后端传输约束

    const std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<node_scan>, 
    boost::lockfree::capacity<30>
    >>& node_data_;//无锁队列 向后端传输节点

    const std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<submap_back>, 
    boost::lockfree::capacity<30>
    >>& submap_data_;//无锁队列 向后端传输已冻结子图数据  向后传递

    const rclcpp::executors::SingleThreadedExecutor::SharedPtr& exec_;  //多节点执行接口 
    
    absl::flat_hash_map<uint32_t,Submap_graph> submaps_;//按id查照的哈希表 vector在rehash的时候不会造成深拷贝
    absl::flat_hash_map<uint32_t,node_scan> nodes_;
    std::deque<constraint> constraints_;//key: submap id<<32 | node id

    std::shared_ptr<std::vector<float>> uint15tofloat_table_;//预计算表;

    std::vector<Eigen::Vector2f> node_scan_point_temp_;//临时存放变换后扫描点的数组，这样可以防止重复申请和内存碎片
    std::vector<Eigen::Vector4f> linear_bounds_temp_;//临时存放多个位姿的边界
    std::vector<std::pair<pose_score,Eigen::Vector2f>> low_scan_pose_and_offset_temp_;//粗扫下的候选位姿,我们按子图局部offset进行记录  并记录得分
    //把大型的临时数组拉长生命周期避免了重复申请内存的开销
};


}//namespace

}

#endif