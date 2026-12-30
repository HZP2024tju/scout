#include "rclcpp/rclcpp.hpp" 
#include "sensor_msgs/msg/laser_scan.hpp"
#include "Eigen/Dense"
#include <omp.h>

#include "sensor/filter.hpp"
#include "scan.hpp"
#include "compute.hpp"
namespace scout
{//建图前端
scan::scan(rclcpp::executors::SingleThreadedExecutor::SharedPtr exec,Options* option, std::shared_ptr<std::vector<float>> uint15tofloat_table, std::shared_ptr<boost::lockfree::spsc_queue<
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
    >>& submap_data):
    front_map_publisher_node_0(std::make_shared<Front_map_publisher>("active_grid_0")),
    front_map_publisher_node_1(std::make_shared<Front_map_publisher>("active_grid_1")),//@TODO改成option命名
    active_submaps_{option,uint15tofloat_table,submap_data,front_map_publisher_node_0,front_map_publisher_node_1},
    extrapolator_(exec,option),
    exec_(exec),options_(option),
 laser_offset_x(option->laser_offset_x),laser_offset_y(option->laser_offset_y),laser_offset_angle(option->laser_offset_angle),use_particle_scan(option->use_particle_scan),ceres_max_step(option->ceres_max_step),
 ceres_max_time(option->ceres_max_time),angle_cost_weight_(option->angle_cost_weight_),translate_cost_weight_(option->Translate_weight),
 Front_ceres_weight(option->Front_ceres_weight),uint15tofloat_table_(uint15tofloat_table),translate_insert_filter_SquaredValue_(pow(option->translate_insert_filter_value,2)),
 rotation_insert_filter_value_(option->rotation_insert_filter_value),constraint_cloud_data_(constraint_cloud_data),node_data_(node_data),submap_data_(submap_data),
 resolution_(option->resolution),laser_follow_clock(option->laser_follow_clock),laser_start(option->laser_start),angle_search_window(option->angle_search_window),
 linear_search_window(option->linear_search_window),search_step_linear(option->search_step_linear),use_fix_pointcloud_with_imu(option->use_fix_pointcloud_with_imu),
 range_max(option->range_max),range_min(option->range_min)
{
    scan_node_count=0;
    extrapolator_.use_imu_node();
    extrapolator_.use_odom_node();//@TODO这里要根据options设置
    pose_best_last.yaw=0;
    pose_best_last.pose = Eigen::Vector2f(0,0);

    exec->add_node(front_map_publisher_node_1);
    exec->add_node(front_map_publisher_node_0);
}

Front_Cost_Function2D::Front_Cost_Function2D(const Submap2D* submap,
                        const std::vector<Eigen::Vector2f>& global_point_cloud,const Pose_anglef& pose_origin,double weight)
      : point_cloud_(global_point_cloud),
        submap_ptr_(submap),pose_origin_(pose_origin) ,weight_(weight)
        {};//这里我们选择使用子图传过来grid

//别纠结了 去畸变完以后必然是全局点云
void scan::fix_pointcloud_with_imu(float* range_arr ,size_t& point_count, Pose_anglef& pose_push,double time_base,std::vector<Eigen::Vector2f>&miss_points,std::vector<Eigen::Vector2f>& point_cloud)
{
    float range;

    point_cloud.reserve(point_count);
    float angle_step_offset = laser_offset_angle + laser_start + angle_min;//我们默认从0°开始扫描
    float angle_step;
    for (size_t i = 0; i < point_count; ++i) 
    {
        extrapolator_.extrapolator(time_base + i * time_increment, pose_push);//先按时间外推
        angle_step = pose_push.yaw + angle_step_offset - laser_follow_clock * static_cast<double>(i) * angle_increment;
        
        range=range_arr[i];
        if(!std::isfinite(range) || range>range_max)
        {//@TODO真的可以这样吗
            miss_points.emplace_back(Eigen::Vector2f{pose_push.pose.x()+range_max*cos(angle_step),pose_push.pose.y()+range_max*sin(angle_step)});
            //我们选择使用这个数组来存未命中的点
        }
        else if(range > range_min)
        {                  
            point_cloud.emplace_back(Eigen::Vector2f{pose_push.pose.x()+range*cos(angle_step),pose_push.pose.y()+range*sin(angle_step)});//全局坐标系下的点云
        }   
    }
}

//用实际位姿计算点云得分 直接查看原始栅格  
float scan::compute_pointcloud_score(std::vector<Eigen::Vector2f>&point_cloud) 
{              
    float candidate_score = 0.f;
    uint16_t probability;
    //@TODO这里需要测试并行开销
    for (const Eigen::Vector2f& xy_index : point_cloud)
    {
        probability = active_submaps_.GetProbability_global(xy_index.x() ,xy_index.y());//这里是全局位姿
        if (probability!=unknow_value)
        {
            candidate_score += probability;//unknow_value是0
        }
    }
    candidate_score /= static_cast<float>(point_cloud.size());
    return candidate_score;
}

//依赖当前推断位姿和点云用窗口粗匹配 返回最优位姿
void scan::scan_particle_match(Pose_anglef& pose_origin, std::vector<Eigen::Vector2f>& point_cloud,float* range_arr,size_t& range_count,std::vector<Eigen::Vector2f>& point_cloud_miss)
{//@TODO再review一遍
  //首先按步长生成搜索空间
    if (point_cloud.empty())
    {
        return; // 保持里程计给出的 pose_origin
    }
    float max_scan_range = 3.f * resolution_;//防止点云为空 3个格子距离的平方

    for (size_t i=0;i < range_count;++i)
    {//看看最长的是哪个
        if (std::isfinite(range_arr[i]) && range_arr[i] > range_min && range_arr[i] < range_max)
        {
            max_scan_range = std::max(range_arr[i], max_scan_range);
        }   
    }

    const double kSafetyMargin = 1. - 1e-3;//为了防止浮点误差漏掉格子 乘一个数  细节
    const double search_step_angle =  kSafetyMargin * 
                std::acos(1. - (resolution_*resolution_) /
                (2. * max_scan_range*max_scan_range)) ;//余弦定理 每个搜索变化的角度

    const uint32_t num_search_angle = std::ceil(angle_search_window / search_step_angle); //这里一共有几个搜索角? 
    const uint32_t num_search_linear =std::ceil(linear_search_window /  search_step_linear);//有几个线性搜索点？

    const uint32_t point_count = point_cloud.size();

    std::vector<ThreadBestResult>  score_result; //各个线程得到的最好分数与位姿 对齐64Byte的缓存行 在其它机器上可能就要改一下@TODO
    score_result.resize(SCOUT_OMP_THREAD_NUM_FRONT);
    //圆形或者扇形搜索空间内进行点云变换并打分  @todo 这里需要测试并行是否比串行快  说实话因为伪共享读取活跃子图，并不能保证速度更快
    #pragma omp parallel num_threads(SCOUT_OMP_THREAD_NUM_FRONT) 
    {
        const uint32_t thread_num = omp_get_thread_num();
        score_result[thread_num].score =0;
        float score;
        float delta_yaw;//相对于原本的点云旋转了多少角度
        float cos_d;
        float sin_d;
        float point_dx;
        float point_dy;
        float linear_dx;
        float linear_dy;
        float current_pose_x;
        float current_pose_y;
        uint16_t probability_temp;
        #pragma omp for schedule(static)
        for (size_t i = 0; i < num_search_angle; i++) //交给两个线程执行这个for
        {
            current_pose_x=pose_origin.pose.x();
            current_pose_y=pose_origin.pose.y();
            delta_yaw = angle_search_window/2 - i*search_step_angle;//相对于原本的点云旋转了多少角度
            cos_d = std::cos(delta_yaw);
            sin_d = std::sin(delta_yaw);
            linear_dx = std::cos(delta_yaw+pose_origin.yaw)*search_step_linear;
            linear_dy = std::sin(delta_yaw+pose_origin.yaw)*search_step_linear;
            for (size_t j = 0; j < num_search_linear; j++)
            {//按角度线性搜索
                score=0;
                for (size_t k = 0; k < point_count; k++)
                {//对点云进行变换
                    point_dx = point_cloud[k].x() - pose_origin.pose.x();
                    point_dy = point_cloud[k].y() - pose_origin.pose.y(); //这里如果提出来变成数组的话，下面就可以SIMD化@TODO
                    // 旋转后
                    probability_temp = active_submaps_.GetProbability_global(current_pose_x+ point_dx * cos_d - point_dy * sin_d,
                                                                current_pose_y + point_dx * sin_d + point_dy * cos_d);//这里直接世界位姿就行，由世界位姿转到子图坐标系再计算匹配
                                                                //由于之前已经算好了所以开销并不是很大
                    if (probability_temp!=unknow_value) //@TODO这里换成更易读的eigen形式
                    {
                        score += probability_temp;//unknow_value是0
                    }
                }
                
                score *= std::exp(-std::pow((std::hypot(current_pose_x-pose_origin.pose.x(), current_pose_y-pose_origin.pose.y()) * translate_cost_weight_+
                            std::abs(delta_yaw) * angle_cost_weight_),2))/ static_cast<float>(point_cloud.size()+1e-5);;//乘一个惩罚系数，距离原始位姿越远越需要惩罚@TODO hypot和pow运行较慢待测试
                               
                if (score > score_result[thread_num].score)
                {//确定最佳位姿
                    score_result[thread_num].pose = Pose_anglef{current_pose_x,current_pose_y,pose_origin.yaw+delta_yaw};
                    score_result[thread_num].score =  score;//这里不需要设计best_score 本来数组里存的就是
                }
                
                current_pose_x += linear_dx;
                current_pose_y += linear_dy;
            }
        }
    } //omp

    uint16_t index_best_thread=0;
    float best_score=0;
    for (size_t i = 0; i < score_result.size(); ++i)
    {
        if (score_result[i].score > best_score )
        {//
            best_score = score_result[i].score ;
            index_best_thread = i;
        }
    }
    if (best_score==0)
    {
        return; //不进行任何变换
    }
    
    //下面计算旋转的点云
    float delta_yaw = score_result[index_best_thread].pose.yaw - pose_origin.yaw;//相对于原本的点云旋转了多少角度
    float cos_d = std::cos(delta_yaw);
    float sin_d = std::sin(delta_yaw);
    float point_dx;
    float point_dy;
    
    for (size_t k = 0; k < point_count; ++k)
    {//对点云进行变换
        point_dx = point_cloud[k].x() - pose_origin.pose.x();
        point_dy = point_cloud[k].y() - pose_origin.pose.y(); 
        // 旋转后
        point_cloud[k][0] =  score_result[index_best_thread].pose.pose.x() + point_dx * cos_d - point_dy * sin_d;           
        point_cloud[k][1] =  score_result[index_best_thread].pose.pose.y() + point_dx * sin_d + point_dy * cos_d;
    }

    for (size_t k = 0; k < point_cloud_miss.size(); ++k)
    {//对点云进行变换
        point_dx = point_cloud_miss[k].x() - pose_origin.pose.x();
        point_dy = point_cloud_miss[k].y() - pose_origin.pose.y(); 
        // 旋转后
        point_cloud_miss[k][0] =  score_result[index_best_thread].pose.pose.x() + point_dx * cos_d - point_dy * sin_d;           
        point_cloud_miss[k][1] =  score_result[index_best_thread].pose.pose.y() + point_dx * sin_d + point_dy * cos_d;
    }
    
    pose_origin = score_result[index_best_thread].pose;
}//void

void scan::scan_ceres_match(Pose_anglef& pose_origin,std::vector<Eigen::Vector2f>& point_cloud,std::vector<Eigen::Vector2f>& point_cloud_miss)//ceres求解最优位姿
{
    if (point_cloud.empty())
    {
        return; // 保持里程计给出的 pose_origin
    }
    ceres::Problem problem;
    double pose_ceres[3] = {pose_origin.pose.x(),pose_origin.pose.y(),pose_origin.yaw};
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Front_Cost_Function2D,ceres::DYNAMIC ,3>(
new Front_Cost_Function2D(active_submaps_.GetActiveSubmapMatchingPtr (), point_cloud, pose_origin,Front_ceres_weight/static_cast<double>(std::sqrt(point_cloud.size() + 1e-5)))
      ,point_cloud.size())
      ,nullptr,pose_ceres );
    
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<RotationDeltaCostFunctor2D,1 ,3>(
      new RotationDeltaCostFunctor2D(pose_origin.yaw,angle_cost_weight_) ),nullptr,pose_ceres);

    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<TranslationDeltaCostFunctor2D,2 ,3>(
      new TranslationDeltaCostFunctor2D(pose_origin.pose.x(),pose_origin.pose.y() ,translate_cost_weight_) ),nullptr,pose_ceres);

    ceres::Solver::Options option_ceres;
    option_ceres.linear_solver_type = ceres::DENSE_QR;   // 3 个变量，dense 最快 @todo待验证
    option_ceres.max_num_iterations = ceres_max_step;
    option_ceres.max_solver_time_in_seconds = ceres_max_time;      // 单帧最多 50ms，超了就用当前结果
    option_ceres.num_threads = 1;                        // @TODO 确定此处的线程 小问题多线程反而有开销
    option_ceres.minimizer_progress_to_stdout = false;   // 别打印


    ceres::Solver::Summary summary;
    ceres::Solve(option_ceres, &problem, &summary);//@TODO这里需要测试运行时间

    if (!summary.IsSolutionUsable()) 
    {
        return;   // 保持 pose_origin 不变，用初值（里程计）
    }
    Eigen::Vector2f pose_best=Eigen::Vector2f{pose_ceres[0],pose_ceres[1]};
    Eigen::Rotation2Df rotation(pose_ceres[2] - pose_origin.yaw);
    for (uint32_t i = 0; i < point_cloud.size(); ++i)
    {//转为最优位姿下的全局点云
        point_cloud[i] = rotation*(point_cloud[i] - pose_origin.pose) + pose_best;//@TODO 来点xsimd
    }
    
    for (uint32_t i = 0; i < point_cloud_miss.size(); ++i)
    {//转为最优位姿下的全局点云
        point_cloud_miss[i] = rotation*(point_cloud_miss[i] - pose_origin.pose) + pose_best;
    }

    pose_origin.pose.x() = static_cast<float>(pose_ceres[0]);
    pose_origin.pose.y() = static_cast<float>(pose_ceres[1]);
    pose_origin.yaw      = static_cast<float>(pose_ceres[2]);
}


void scan::scan_build_front()
{
    if (!point_cloud_data_->read_available())
    {//没数据就返回
        return;
    }
    //RCLCPP_INFO( front_map_publisher_node_0->get_logger(),"收到扫描\n");
    
    scout::Pose_anglef pose_push_temp;
    sensor_msgs::msg::LaserScan::SharedPtr current_scan;
    float* range_arr;
    size_t point_count;
    double time_push_temp;
    std::vector<Eigen::Vector2f> miss_point;//记录实际未命中的点

    if (!scan_first)
    {//如果是第一次
        pose_push_temp.pose = Eigen::Vector2f(0,0);
        pose_push_temp.yaw = 0;
        angle_min = point_cloud_data_->front()->angle_min;                // 这一帧扫描的起始角度（弧度，通常是 -π 或 0）一般都认为是0吧 这个待测 我们将这个作为修正量
        angle_max = point_cloud_data_->front()->angle_max;  
        scan_time = point_cloud_data_->front()->scan_time; 
        extrapolator_.add_pose(pose_push_temp.pose, pose_push_temp.yaw,
                               rclcpp::Time(point_cloud_data_->front()->header.stamp));
        scan_first=1;
    }
    else
    {//不是第一次
        angle_min = point_cloud_data_->front()->angle_min;                // 这一帧扫描的起始角度（弧度，通常是 -π 或 0）一般都认为是0吧 这个待测 我们将这个作为修正量
        angle_max = point_cloud_data_->front()->angle_max;  
        scan_time = point_cloud_data_->front()->scan_time; 

        pose_push_temp.pose =extrapolator_.pose_data_.back().pose;
        pose_push_temp.yaw  =extrapolator_.pose_data_.back().yaw;
    }
   
    while (point_cloud_data_->pop(current_scan)) 
    {//取出数据 直到没有为止
        time_increment=current_scan->time_increment;//看看本次点间隔多久
        angle_increment=current_scan->angle_increment;
        const rclcpp::Time scan_start(current_scan->header.stamp);
        time_push_temp = scan_start.seconds();
        angle_min = current_scan->angle_min;
        
        range_arr = current_scan->ranges.data();
        point_count = current_scan->ranges.size();//数据
        if (point_count == 0) continue;
        const auto scan_end = scan_start + rclcpp::Duration::from_seconds((point_count - 1) * time_increment);
        if (scan_end < extrapolator_.pose_data_.back().stamp) continue;//排除旧扫描
        miss_point.reserve(point_count);
        point_cloud_temp.reserve(point_count);
        //下面进行去畸变    同时会将pose推到最新
        if (use_fix_pointcloud_with_imu)
        {
            fix_pointcloud_with_imu(range_arr,point_count,pose_push_temp,time_push_temp,miss_point,point_cloud_temp);//这里还是全局点云
        }
        else
        {//直接将最后一个点作为此时的位姿 一般是测试的时候才会这么做
            time_push_temp = scan_end.seconds();
            extrapolator_.extrapolator(time_push_temp,pose_push_temp);//然后这里是外推出最新的位姿了

            float range;
            float angle_step = pose_push_temp.yaw + (laser_offset_angle +laser_start  + angle_min);//我们默认从0°开始扫描;//计算每条射线的角度
            for (size_t i = 0; i < point_count; ++i) 
            {  //转换为全局点云
                range=range_arr[i];
                if(!std::isfinite(range) || range>range_max)
                {//@TODO真的可以这样吗
                    miss_point.emplace_back(Eigen::Vector2f{pose_push_temp.pose.x()+range_max*cos(angle_step),pose_push_temp.pose.y()+range_max*sin(angle_step)});
                    //我们选择使用这个数组来存未命中的点
                }
                else if(range<range_min)
                {                  
                    continue;//跳过
                }
                else
                {
                    point_cloud_temp.emplace_back(Eigen::Vector2f{pose_push_temp.pose.x()+range*cos(angle_step),pose_push_temp.pose.y()+range*sin(angle_step)});
                }
                angle_step+= -laser_follow_clock*angle_increment;
            }
        }

        filter_.volex_filter(point_cloud_temp);//体素滤波 这里没问题吧  同时过滤掉无效点
        /********notice: 整个过程中必须全程使用全局点云，只在向后端传递数据的时候变为局部********/
         
        if (active_submaps_.submaps_.size()==0)
        {//如果刚开始还没有活跃子图


        }
        else
        {//已经有子图了 那就匹配
            if (use_particle_scan)
            {//是否启用多粒子粗匹配
                scan_particle_match(pose_push_temp,point_cloud_temp,range_arr,point_count,miss_point);//将pose_push_temp变为粗扫后的位姿
            }   
            scan_ceres_match(pose_push_temp,point_cloud_temp,miss_point);//ceres求解最优位姿

            //修正步：发布map -> odom的变换 万一客户端还没启动map节点怎么办？我们是把后端数据交给客户端发布的来节省开销，前端我们自己发布
            publishMapToOdom(pose_push_temp);
        }

        std::vector<Eigen::Vector2f> point_cloud_local;//在堆上重新申请一块内存用来存局部点云
        Eigen::Rotation2Df R_node_inv(-pose_push_temp.yaw);//倒着转
        point_cloud_local.reserve(point_cloud_temp.size());//仅拷贝有效点 
        for (size_t i = 0; i < point_cloud_temp.size(); ++i)
        {
            point_cloud_local.emplace_back( R_node_inv*(point_cloud_temp[i] - pose_push_temp.pose) );//命中点转为节点局部点云
        } 

        //插入使用局部点云
        if(active_submaps_.submaps_.size()==0)
        { 
            //转为子图局部点云后插入子图
            active_submaps_.insert(pose_push_temp,point_cloud_temp,miss_point);//插入子图
            pose_best_last = pose_push_temp;//仅在插入时更新上一次的位姿

           // constraint_cloud_data_->push(constraint{pose_push_temp,active_submaps_.submaps_[0].id,scan_node_count,constraint::Tag::FRONT_SUBMAP});//前端约束//在插入之前获取id   
 
        }
        else if( ((pose_best_last.pose - pose_push_temp.pose).squaredNorm() > translate_insert_filter_SquaredValue_) || (std::abs(compute::normalize_angle(pose_best_last.yaw-pose_push_temp.yaw)) >= rotation_insert_filter_value_) ) 
        { //运动滤波  如果是刚开始也不需要进行运动滤波
            if (active_submaps_.submaps_.size() <= 1)
            {
                constraint_cloud_data_->push(constraint{active_submaps_.submaps_[0].Get_world2localPose(pose_push_temp) ,active_submaps_.submaps_[0].id,scan_node_count,constraint::Tag::FRONT_SUBMAP});//前端约束
                node_data_->push(std::make_shared<node_scan>(pose_push_temp,scan_node_count,std::move(point_cloud_local),0,0 ));//给节点的是局部点云
            }
            else
            { //这里1进2的时候可能会漏一条约束，不过其实无关紧要@TODO
                constraint_cloud_data_->push(constraint{active_submaps_.submaps_[0].Get_world2localPose(pose_push_temp),active_submaps_.submaps_[0].id,scan_node_count,constraint::Tag::FRONT_SUBMAP});//前端约束
                constraint_cloud_data_->push(constraint{active_submaps_.submaps_[1].Get_world2localPose(pose_push_temp),active_submaps_.submaps_[1].id,scan_node_count,constraint::Tag::FRONT_SUBMAP});//前端约束
                //为了方便后续进行图优化，这里我们约定存入节点对子图的相对位姿
                node_data_->push(std::make_shared<node_scan>(pose_push_temp,scan_node_count,std::move(point_cloud_local), active_submaps_.GetActiveSubmapMatchingPtr()->id,active_submaps_.GetActiveSubmapbuildingPtr()->id));//给节点的是局部点云
            }

            ++scan_node_count;

            //转为子图局部点云后插入子图
            active_submaps_.insert(pose_push_temp,point_cloud_temp,miss_point);//插入子图
            //向姿态外推器推入当前位姿
            pose_best_last = pose_push_temp;
        }
        if (scan_end > extrapolator_.pose_data_.back().stamp)
            extrapolator_.add_pose(pose_push_temp.pose, pose_push_temp.yaw, scan_end);//检查时间

        //向后端传输节点与前端约束 扫描是相对于扫描位姿的局部点云
        //发布前端地图
        active_submaps_.Publish_active_map();
    
        point_cloud_temp.clear();
        miss_point.clear();
    }//while
}


}//namespace