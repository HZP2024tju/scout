#include "pose_graph.hpp"

namespace scout
{
namespace graph
{
    //@todo 各个下属的类应该减少对option的引用，应该把数据存在本地以减少可能的伪共享  减少对shared_ptr的按值传递
optimizen_builder::optimizen_builder(rclcpp::executors::SingleThreadedExecutor::SharedPtr& exec,scout::Options* option,std::shared_ptr<std::vector<float>> uint15tofloat_table,
    std::shared_ptr<boost::lockfree::spsc_queue<
    scout::constraint, 
    boost::lockfree::capacity<30>
    >>& constraint_cloud_data,
    const std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<scout::node_scan>, 
    boost::lockfree::capacity<30>
    >>&node_data,
    std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<scout::submap_back>, 
    boost::lockfree::capacity<30>
    >>& submap_data):constraint_cloud_data_(constraint_cloud_data),node_data_(node_data),submap_data_(submap_data),exec_(exec),
    publisher(std::make_shared<back_map_publisher>(option,option->Back_topicname)),back_branch_depth_(option->back_branch_depth),
back_brachmatch_window_linear_(option->back_brachmatch_window_linear) , back_brachmatch_window_angle_step_(option->back_brachmatch_window_angle_step >= (2*M_PI-1e-6) ? 2*M_PI :option->back_brachmatch_window_angle_step  ), 
back_ceres_max_time_(option->back_ceres_max_time), back_ceres_max_step_(option->back_ceres_max_step),
back_submap_sample_(option->back_submap_sample),back_nodescan_sample_(option->back_nodescan_sample),back_buildconstraint_Squared_distance_(option->back_buildconstraint_distance*option->back_buildconstraint_distance),
resolution_(option->resolution),inv_resolution_(1.0/option->resolution),back_brachmatch_score_min_(option->back_brachmatch_score_min),uint15tofloat_table_(uint15tofloat_table),
back_ceres_fix_local_step_(option->back_ceres_fix_local_step),back_ceres_fix_local_time_(option->back_ceres_fix_local_time),
back_Rotation_weight_(option->back_Rotation_weight),back_Translate_weight_(option->back_Translate_weight),back_ceres_weight_(option->back_ceres_weight),
back_graph_weight_Trans_(option->back_Translate_weight),back_graph_weight_roll_(option->back_Rotation_weight)
{
    submaps_.reserve(30);//@TODO改成option设定
    nodes_.reserve(3000);
    exec_->add_node(publisher);//加入发布节点
    uint32_t angle_step_count = compute::fast_floor((2*M_PI)/back_brachmatch_window_angle_step_);//根据窗口角度步长计算要生成几个位姿
    linear_bounds_temp_.resize(angle_step_count);
}

//将点云集合的一部分抽出来并使用子图局部偏移偏移进行计算得分 当然也可以进行常规点云的计算 
float optimizen_builder::Score_by_branch_IndexAndOffset(std::vector<Eigen::Vector2f>& point_clouds,uint32_t index,Eigen::Vector2f node_offset, size_t point_cloud_size,Submap_graph& submap,uint8_t stack_depth)
{
    if(point_cloud_size == 0)
    {
        return 0;
    }
    if (stack_depth==0)
    {//深度为0就是访问原本的子图
        float score=0;
        uint32_t point_cloud_offset = index * point_cloud_size;
        for(size_t i=0; i<point_cloud_size;++i )
        {
            score += (*uint15tofloat_table_)[submap.submap.GetLocalFlatValue(Eigen::Vector2i(compute::fast_floor(node_offset.x()+ point_clouds[point_cloud_offset + i].x()),
                                                                                    compute::fast_floor(node_offset.y()+ point_clouds[point_cloud_offset + i].y()) ) )];
        } 
        return score/static_cast<float>(point_cloud_size);
    }
    else
    {//访问分支子图
        float score=0;
        uint32_t point_cloud_offset = index * point_cloud_size;
        for(size_t i=0; i<point_cloud_size;++i )
        {
            score += (*uint15tofloat_table_)[submap.Get_BranchMap_value((Eigen::Vector2i(compute::fast_floor(node_offset.x()+ point_clouds[point_cloud_offset + i].x()),
                                                                                    compute::fast_floor(node_offset.y()+ point_clouds[point_cloud_offset + i].y()) ) ) ,stack_depth)];
        } 
        return score/static_cast<float>(point_cloud_size);
    }
}

//输入多个角度点云 带分数位姿 累计子图局部偏移 点云大小 子图 当前搜索深度 搜索限制    返回最佳偏移
Eigen::Vector2f optimizen_builder::BranchAndBound(std::vector<Eigen::Vector2f>& point_clouds,pose_score& pose,Eigen::Vector2f node_offset,size_t point_cloud_size,Submap_graph& submap,uint16_t depth,Eigen::Vector4f& linear_bound)
{

    Eigen::Vector2f best_pose_offset = node_offset;
    float best_offset_score = 0;

    const int half_step = 1 << depth;//半步长
    for (int x_offset : {0, -half_step}) 
    { //由于我们构建分支定界窗口的时候是向左下构建 所以这里也是向左下搜索
        if ( x_offset > linear_bound[2]) 
        { //防止超出平移旋转窗口
            break;
        }
        for (int y_offset : {0, -half_step}) 
        {
            if ( y_offset > linear_bound[3]) 
            {
                break;
            }
            Eigen::Vector2f current_offset(node_offset.x()+ x_offset,node_offset.y() + y_offset);
            float score_temp = Score_by_branch_IndexAndOffset(point_clouds,pose.point_cloud_index,current_offset,point_cloud_size,submap,depth);//计算当前偏移的分数
            Eigen::Vector2f branch_result_offset;
            if (score_temp > back_brachmatch_score_min_ && depth != 0)
            {//只要大于了设定值就可以继续向下搜索
                branch_result_offset = BranchAndBound(point_clouds,pose,current_offset,point_cloud_size,submap,depth-1,linear_bound);//向下一层搜索
            }
            else
            {
                continue;//截断
            }

            if (branch_result_offset != current_offset)
            {//在后面发生了优化
                score_temp = Score_by_branch_IndexAndOffset(point_clouds,pose.point_cloud_index,branch_result_offset,point_cloud_size,submap,0);//计算当前偏移的实际分数
            }

            if (score_temp > best_offset_score)
            {
                best_pose_offset = branch_result_offset;//更新最佳偏移
                best_offset_score = score_temp;
            }
        }
    }//生成更细窗口的四个候选位姿
   
    if (best_offset_score < back_brachmatch_score_min_)
    {
        return node_offset;//截断
    }
    else
    {
        return best_pose_offset;
    }
}


void optimizen_builder::build_backward_constraint(Submap_graph& submap,node_scan& node)
{
    uint32_t angle_step_count = compute::fast_floor((2*M_PI)/back_brachmatch_window_angle_step_);//根据窗口角度步长计算要生成几个位姿
    node_scan_point_temp_.clear();
    size_t node_point_cloud_size = node.point_cloud_local.size();
    node_scan_point_temp_.reserve(angle_step_count * node_point_cloud_size);//一共会生成这么多个按角度扩增的点
    

    Eigen::Rotation2Df R_world2submap(-submap.submap.Pose_origin.yaw);
    linear_bounds_temp_.resize(angle_step_count);
    //下面开始进行粗扫的边界计算
    for (size_t i = 0; i < angle_step_count; ++i)
    {
        Eigen::Rotation2Df R_node2submap(node.pose.yaw + i * back_brachmatch_window_angle_step_ - submap.submap.Pose_origin.yaw);//node->submap 逆时针旋转
        Eigen::Vector2f offset_node2submap = R_world2submap*(node.pose.pose - submap.submap.Pose_origin.pose);//转到子图坐标系的偏移

        Eigen::Vector2f min_bound = Eigen::Vector2f::Zero();
        Eigen::Vector2f max_bound = Eigen::Vector2f::Zero();

        Eigen::Vector2f point_submap_local ;
        for(auto& point : node.point_cloud_local)
        {
            point_submap_local = ((R_node2submap*point + offset_node2submap) * inv_resolution_);
    
            node_scan_point_temp_.emplace_back(point_submap_local);//把转换为子图局部的扫描点存入数组,并且是栅格化的 @TODO这里怎么存进去的到底
            
            min_bound = min_bound.cwiseMin(point_submap_local);
            max_bound = max_bound.cwiseMax(point_submap_local);//根据观测点和地图大小计算上下界
        }

        Eigen::Vector2f max_bound_temp = max_bound;
        max_bound = Eigen::Vector2f(submap.submap.min_cell.x()+static_cast<float>(submap.submap.length),submap.submap.min_cell.y()+static_cast<float>(submap.submap.wide)) -  min_bound;
        min_bound = submap.submap.min_cell.cast<float>() -  Eigen::Vector2f(max_bound_temp);

        linear_bounds_temp_[i][0] = std::max(min_bound.x(),-back_brachmatch_window_linear_*inv_resolution_);
        linear_bounds_temp_[i][1] = std::max(min_bound.y(),-back_brachmatch_window_linear_*inv_resolution_);
        linear_bounds_temp_[i][2] = std::min(max_bound.x(),back_brachmatch_window_linear_*inv_resolution_);
        linear_bounds_temp_[i][3] = std::min(max_bound.y(),back_brachmatch_window_linear_*inv_resolution_);//min x y , max x y
    }

    //下面进行粗扫描
    uint32_t low_scan_step = 1<<back_branch_depth_; 
    low_scan_pose_and_offset_temp_.clear();
    for (size_t i = 0; i < angle_step_count; ++i)
    {//对每一个角进行含边界粗扫 
        float node_yaw_local = node.pose.yaw + i * back_brachmatch_window_angle_step_ - submap.submap.Pose_origin.yaw;
        Eigen::Rotation2Df R_node2submap(node_yaw_local);//node->submap 逆时针旋转
        pose_score pose_this_angle(Pose_anglef(R_world2submap*(node.pose.pose-submap.submap.Pose_origin.pose)*inv_resolution_ ,node_yaw_local),0,i);//记录当前角度的位姿，我们以offset分辨位姿的不同
        for (int x =linear_bounds_temp_[i][2] ; x >= linear_bounds_temp_[i][0] ; x-=low_scan_step)
        {
            for (int y = linear_bounds_temp_[i][3]; y >= linear_bounds_temp_[i][1] ; y-=low_scan_step)
            {
                Eigen::Vector2f offset_map(x,y);
                pose_this_angle.score = Score_by_branch_IndexAndOffset(node_scan_point_temp_,i,offset_map,node_point_cloud_size,submap,back_branch_depth_);//这里使用最大深度粗扫
                low_scan_pose_and_offset_temp_.emplace_back(std::make_pair(pose_this_angle,offset_map));//保存粗扫的子图局部位姿和相应分数 并记录自己使用的点云
            }
        }   
    }//这里虽然记录了不同偏移下重复的位姿,但同时也省下了内存申请的开销
  
    //ok进行分支定界扫描来确定位姿
    Eigen::Vector2f best_branch_offset;
    float best_branch_score = 0;
    uint32_t best_index = 0;
    for(auto& pose_offset_pair : low_scan_pose_and_offset_temp_)
    {
        if (pose_offset_pair.first.score < back_brachmatch_score_min_)
        {//分数太低就跳过
            continue;
        }
        
        Eigen::Vector2f current_offset =  BranchAndBound(node_scan_point_temp_,pose_offset_pair.first,pose_offset_pair.second,
                                    node_point_cloud_size,submap,back_branch_depth_-1,linear_bounds_temp_[pose_offset_pair.first.point_cloud_index]);//对每个候选位姿进行分支定界扫描

        float current_score =   Score_by_branch_IndexAndOffset(node_scan_point_temp_,pose_offset_pair.first.point_cloud_index,current_offset,node_point_cloud_size,submap,0);
        if(best_branch_score < current_score)
        {
            best_branch_score = current_score;
            best_branch_offset = current_offset;//获取最优位姿
            best_index = pose_offset_pair.first.point_cloud_index;
        }
    }

    if (best_branch_score < back_brachmatch_score_min_)
    {//如果所有分支都找不到合适的
        return;
    }

    /* 再进行一次 ceres 优化*/
    ceres::Problem problem;
    
    if (node_point_cloud_size == 0) return;
    const Eigen::Vector2d local = (R_world2submap * (node.pose.pose - submap.submap.Pose_origin.pose)
                                + best_branch_offset * resolution_).cast<double>();//实际局部位姿
    double pose_ceres[3] = {local.x(), local.y(),
        compute::normalize_angle(node.pose.yaw + back_brachmatch_window_angle_step_*best_index - submap.submap.Pose_origin.yaw)};
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Back_Fix_Cost_Function2D,ceres::DYNAMIC ,3>(
    new Back_Fix_Cost_Function2D(submap.submap,node.point_cloud_local,node.pose,*uint15tofloat_table_,
        back_ceres_weight_/std::sqrt(node_point_cloud_size),inv_resolution_)
    ,node_point_cloud_size)
    ,nullptr,pose_ceres);
    
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<RotationDeltaCostFunctor2D,1 ,3>(
    new RotationDeltaCostFunctor2D(pose_ceres[2],back_Rotation_weight_ )),nullptr,pose_ceres);

    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<TranslationDeltaCostFunctor2D,2 ,3>(
    new TranslationDeltaCostFunctor2D(pose_ceres[0],pose_ceres[1] ,back_Translate_weight_) ),nullptr,pose_ceres);
    

    ceres::Solver::Options option_ceres;
    option_ceres.linear_solver_type = ceres::DENSE_QR;   // 
    option_ceres.max_num_iterations = back_ceres_fix_local_step_;
    option_ceres.max_solver_time_in_seconds = back_ceres_fix_local_time_;      // 单帧最多 80ms，超了就用当前结果
    option_ceres.num_threads = 1;                        // @TODO 确定此处的线程 小问题多线程反而有开销
    option_ceres.minimizer_progress_to_stdout = false;   // 别打印

    ceres::Solver::Summary summary;
    ceres::Solve(option_ceres, &problem, &summary);//@TODO这里需要测试运行时间

    if (!summary.IsSolutionUsable()) 
    {
        return;   //不变，用初值
    }

    //下面构建回环约束      
    constraints_.emplace_back(Pose_anglef( pose_ceres[0],pose_ceres[1],compute::normalize_angle(pose_ceres[2]))
    ,submap.submap.id,node.id,constraint::Tag::BACKWARD_SUBMAP); // 记录节点相对于子图的局部位姿 也就是得分最高的位姿

    linear_bounds_temp_.clear();
}

void optimizen_builder::add_node(std::shared_ptr<node_scan>& node_ptr)
{
    node_data_->pop(node_ptr);
    auto pair_ptr =  nodes_.try_emplace(node_ptr->id, node_ptr);
    auto& node = pair_ptr.first->second;

    std::array<double, 3> node_pose{node.pose.pose.x(),node.pose.pose.y(),node.pose.yaw};
    auto pair_ptr_ceres =  ceres_nodes_pose.try_emplace(node_ptr->id,node_pose);
    graph_problem.AddParameterBlock(pair_ptr_ceres.first->second.data() , 3);//进行节点实际位姿参数块的注册

    for (auto& submap_hash_pair : submaps_)
    {
        auto& submap = submap_hash_pair.second;
        if ((node.Active_submap_ids.array() == submap.submap.id).any())
        {
            continue;
        }
        
        Eigen::Rotation2Df R(submap.submap.Pose_origin.yaw);
        Eigen::Vector2f submap_center_position = submap.submap.min_cell.cast<float>();
        submap_center_position[0] += submap.submap.length /2.0;
        submap_center_position[1] += submap.submap.wide /2.0;//获取子图中心 min_cell是剪切后的左下角
        submap_center_position = R *submap_center_position * resolution_ + submap.submap.Pose_origin.pose;//子图中心的世界坐标

        if((node.pose.pose - submap_center_position).squaredNorm() <= back_buildconstraint_Squared_distance_)
        {
            ++submap.visit_count;
            if ((submap.sample_count/static_cast<float>(submap.visit_count)) <= back_submap_sample_ )
            {//如果低于采样率且距离够近
                ++submap.sample_count;
                build_backward_constraint(submap,node);//尝试建立约束
            }
        }

    }
    
}

void optimizen_builder::add_submap(std::shared_ptr<submap_back>& submap_ptr)
{
    publisher->MakeMapData(submap_ptr);
    auto pair_ptr = submaps_.try_emplace(submap_ptr->id,submap_ptr,back_branch_depth_);//注意这里会移走元数据;
    auto& submap = pair_ptr.first->second;//全程不会造成深拷贝

    Eigen::Rotation2Df R_submap2world(submap.submap.Pose_origin.yaw);
    Eigen::Vector2f submap_center_position = submap.submap.min_cell.cast<float>();
    submap_center_position[0] += submap.submap.length /2.0;
    submap_center_position[1] += submap.submap.wide /2.0;//获取子图中心 min_cell是剪切后的左下角
    submap_center_position = R_submap2world *submap_center_position * resolution_ + submap.submap.Pose_origin.pose;//子图中心的世界位姿

    std::array<double, 3> submap_zero_pose{
    submap.submap.Pose_origin.pose.x(),
    submap.submap.Pose_origin.pose.y(),
    submap.submap.Pose_origin.yaw };
    auto pair_ptr_ceres = ceres_submaps_pose.try_emplace(submap.submap.id,submap_zero_pose);//零点全局位姿
        
    graph_problem.AddParameterBlock(pair_ptr_ceres.first->second.data() , 3);//进行子图零点实际位姿参数块的注册 
    if (submap.submap.id == 0)
    {
        graph_problem.SetParameterBlockConstant(pair_ptr_ceres.first->second.data());//第一张子图要固定
    }

    for (auto& node_hash_pair : nodes_)
    {//反向匹配
        auto& node = node_hash_pair.second;
        if ((node.Active_submap_ids.array() == submap.submap.id).any())
        {
            continue;
        }

        if((node.pose.pose - submap_center_position).squaredNorm() <= back_buildconstraint_Squared_distance_)
        {
            ++submap.visit_count;
            if ((submap.sample_count/static_cast<float>(submap.visit_count)) <= back_submap_sample_ )
            {//如果低于采样率且距离够近
                ++submap.sample_count;
                build_backward_constraint(submap,node);
            }
        }
    }
    //看看要不要进行回环优化 只要有子图就反向进行有概率的约束构建
}

void optimizen_builder::Build_constraint_ResidualBlock()
{
    //首先在已收到的子图中寻找本次的子图

    for (size_t remaining = constraints_.size(); remaining > 0; --remaining)
    {
        const auto constraint_res = constraints_.front();
        constraints_.pop_front();
        auto submap = ceres_submaps_pose.find(constraint_res.submap_id);
        auto node = ceres_nodes_pose.find(constraint_res.node_id);
        if (submap == ceres_submaps_pose.end() || node == ceres_nodes_pose.end())
        {
            constraints_.push_back(constraint_res);
            continue;
        }

        //前端和回环优化用的代价核函数不同
        graph_problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Back_Constraint_Cost_Function2D,3,3,3>(
        new Back_Constraint_Cost_Function2D(constraint_res.pose,back_graph_weight_Trans_,back_graph_weight_roll_)),
        constraint_res.tag == constraint::Tag::FRONT_SUBMAP? nullptr : new ceres::HuberLoss(1.0),
        submap->second.data(),node->second.data());
    }
}
//进行图优化
void optimizen_builder::graph_optimizen()
{
    if (graph_problem.NumResidualBlocks() == 0 || !ceres_submaps_pose.contains(0)) return;
    ceres::Solver::Options option_ceres;
    option_ceres.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;   // 稀疏求解
    option_ceres.max_num_iterations = back_ceres_max_step_;
    option_ceres.max_solver_time_in_seconds = back_ceres_max_time_;      // 单帧最多 50ms，超了就用当前结果
    option_ceres.num_threads = SCOUT_OMP_THREAD_NUM_BACK;                        // @TODO 确定此处的线程 小问题多线程反而有开销
    option_ceres.minimizer_progress_to_stdout = false;   // 别打印

    ceres::Solver::Summary summary;
    ceres::Solve(option_ceres, &graph_problem, &summary);//@TODO这里需要测试运行时间

    if (!summary.IsSolutionUsable()) 
    {
        return;   //不变，用初值
    }

    //写回 未完成
    for(auto& pub_submap : publisher->submap_pub_list_.submaps )
    {
        const auto& pose = ceres_submaps_pose.at(pub_submap.id); //这里应该必定能搜得到子图，因为是同步建立的
        pub_submap.x = pose[0];
        pub_submap.y = pose[1];
        pub_submap.yaw = pose[2];
    }
    //对所有的当前 submaps_和nodes_进行写回 写回的是全局绝对坐标
    
}


//接受数据并进行后续工作 我们是事件驱动的 这里是单开一个线程进行recv
void optimizen_builder::recv_submap()
{
    bool back_renew=false;
    //取出数据
    while (node_data_->read_available())
    {
        std::shared_ptr<node_scan> node_ptr_temp;
        add_node(node_ptr_temp);
    }
    
    while (submap_data_->read_available())
    {
        std::shared_ptr<submap_back> submap_ptr_temp;
        submap_data_->pop(submap_ptr_temp);
        add_submap(submap_ptr_temp);
        //收到子图就进行回环优化
        back_renew = true;
    }

    while (constraint_cloud_data_->read_available())
    {
        constraint constraint_temp;
        constraint_cloud_data_->pop(constraint_temp);
        constraints_.emplace_back(constraint_temp);//推入位姿
    }
    Build_constraint_ResidualBlock();
    if (back_renew)
    {//只有收到新地图或者回环优化时才进行后端地图传输
        graph_optimizen();//运行图优化并写回子图位姿
        publisher->Map_publish();
        back_renew = false;
    }
    //发布地图
}
}//namespace
}