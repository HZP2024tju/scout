#include <rclcpp/rclcpp.hpp>
#include "base_struct.hpp"
#include "scout.hpp"
int main(int argc,char**argv)
{
    //std::thread ros_thread([pub]()//创建一个线程运行ros 最好是低占用率
    rclcpp::init(argc,argv);
    scout::Options option_main;

    // 1. 体素滤波与时间参数
    option_main.vox_lenth = 0.04;                      // 体素滤波长：通常比分辨率稍低
    option_main.pose_trust_time = 1.0;              // 位姿队列的保留时间（秒），对应 pose_queue_duration
    option_main.odom_trust_time = 0.2;              // 里程计信任时间
    option_main.imu_trust_time = 0.07;              // IMU信任时间

    // 2. 传感器外参
    option_main.laser_offset_x = 0.0;               // 雷达相对于 base_link 的 x 偏移（米）
    option_main.laser_offset_y = 0.0;               // 雷达相对于 base_link 的 y 偏移（米）
    option_main.laser_offset_angle = 0.0;           // 雷达相对于 base_link 的旋转（弧度）
    option_main.laser_follow_clock = -1;          // 顺时针扫描设为 -1  我们是逆时针
    option_main.laser_start = 0;                     // 逆时针直接0就可以 顺时针2pi 后面由雷达自发消息修正起始角
    option_main.laser_hz = 10;                      // 激光雷达频率（10Hz）
    option_main.range_min = 0.1;                    //最小接受距离
    option_main.range_max = 10.;                    //最大接受距离

    // 3. 前端功能开关
    option_main.see_map = true;                     // 是否实时发布地图
    option_main.use_particle_scan = true;          // 是否使用粒子滤波粗匹配 这里也包含了粗扫

    // 4. 前端扫描匹配参数（粗匹配窗口）
    option_main.angle_search_window = 0.95;         // 粗扫角度窗口（弧度），Cartographer 默认约 20 度
    option_main.linear_search_window = 0.5;         // 粗扫线性窗口（米），Cartographer 默认 0.1 米
    option_main.search_step_linear = 0.05;          // 线性搜索步长（通常等于分辨率）
    option_main.angle_cost_weight_ = 12.0;          // 角度惩罚权重（偏离预测角度越远越差）
    option_main.linear_cost_weight_ = 5.0;         // 线性惩罚权重（偏离预测位置越远越差）
    option_main.hit_value = 0.65;
    option_main.miss_value = 0.45;                   //命中/空闲参数

    // 5. 子图与地图参数
    option_main.submap_lenth = 10.0;                // 子图物理长度（米）
    option_main.submap_wide = 10.0;                 // 子图物理宽度（米）
    option_main.resolution = 0.05;                  // 地图分辨率（5cm/格）

    // 6. Ceres 精匹配与权重参数
    option_main.Rotation_weight = 20.0;             // Ceres 旋转先验权重
    option_main.Translate_weight = 5.0;            // Ceres 平移先验权重
    option_main.Front_ceres_weight = 1.0;           // Ceres 地图匹配权重（占用空间权重）
    option_main.ceres_max_time = 0.1;               // Ceres 最大求解时间（秒）
    option_main.ceres_max_step = 15;              // Ceres 步长限制:15步
    option_main.kSubpixelScale = 100.0;            // 亚精度因子（射线追踪时放大 100 倍）

    // 8. 插入子图运动过滤与阈值
    option_main.translate_insert_filter_value = 0.1;    // 平移大于 0.1 米才插入
    option_main.rotation_insert_filter_value = 0.01;   // 或者旋转大于 0.01 弧度才插入 0.01 rad ≈ 0.57°
    option_main.insert_count_building_max = 90;         // 一个子图最多插入 90 次扫描后冻结

    // 9. 话题名称（结构体里已有默认值，这里显式填一遍）
    option_main.Back_topicname = "back_publish_map";
    option_main.Front_topicname = "Front_publish_map";

    option_main.use_fix_pointcloud_with_imu = 1;

    option_main.back_branch_depth = 7;                 // 分支定界深度 (2D 默认 7；3D 默认 8)
    option_main.back_brachmatch_window_linear = 7.0f;  // 线性搜索窗口 (m)，向一侧延伸的搜索距离
    option_main.back_brachmatch_window_angle_step = 0.1f; // 角度搜索步长 (rad)，约 5.7°
    option_main.back_brachmatch_score_min = 0.55f;     // 分支定界最低匹配分数 (constraint_builder.min_score)

    option_main.back_ceres_max_time = 2.f;            // 后端 Ceres 单次求解最大时间 (s)，防止长时间阻塞 这里可以久一点
    option_main.back_ceres_max_step = 20;              // 后端 Ceres 最大迭代步数 (max_num_iterations)
    option_main.back_ceres_fix_local_step = 15;
    option_main.back_ceres_fix_local_time = 0.08;

    option_main.back_Rotation_weight = 15;
    option_main.back_Translate_weight = 5;//后端旋转和平移优化的权重
    option_main.back_ceres_weight = 2;//后端ceres修正权重

    option_main.back_submap_sample = 0.3f;             // 子图采样率 (sampling_ratio)，每子图参与约束搜索的节点比例
    option_main.back_nodescan_sample = 0.5f;           // 节点扫描点落在子图内的有效比例阈值 (低于此值不建约束)
    option_main.back_buildconstraint_distance = 15.0f; // 节点与子图中心的最大建约束距离 (max_constraint_distance, m)

    scout::MapBuilder builder(&option_main);
    builder.run();
    rclcpp::shutdown();
}