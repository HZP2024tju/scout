#include <vector>
#include "submap.hpp"
#include "compute.hpp"
#include "value_tables.hpp"
namespace scout{
Submap2D::Submap2D(const Pose_anglef& world_origin,const std::shared_ptr<std::vector<float>> uint15tofloat_table,
    const std::shared_ptr<std::vector<uint16_t>> odd_hit_table,
  const std::shared_ptr<std::vector<uint16_t>> odd_miss_table,uint32_t id ,std::shared_ptr<Front_map_publisher> front_map_publisher_node,
  const Options* option)
           :Pose_origin(world_origin),uint15tofloat_table_(uint15tofloat_table),resolution_(option->resolution),
           grid_(option->submap_lenth/option->resolution,option->submap_wide/option->resolution),kSubpixelScale_(option->kSubpixelScale),option_(option),
    cos_yaw_(std::cos(world_origin.yaw)),
    sin_yaw_(std::sin(world_origin.yaw)),
    inv_resolution_(1.0f / option->resolution),
    odd_hit_table_(odd_hit_table),odd_miss_table_(odd_miss_table),id(id),front_map_publisher_node_(front_map_publisher_node)
{
    front_map_publisher_node->ResetBySubmap(this);//我们希望在构建时就直接进行发布节点的注入与重置;
};

ActiveSubmaps2D::ActiveSubmaps2D(Options* option,const std::shared_ptr<std::vector<float>> uint15tofloat_table,std::shared_ptr<boost::lockfree::spsc_queue<
    std::shared_ptr<submap_back>, 
    boost::lockfree::capacity<30>
    >>& submap_data,std::shared_ptr<Front_map_publisher> front_map_publisher_node_0,std::shared_ptr<Front_map_publisher> front_map_publisher_node_1)
:
uint15tofloat_table_(uint15tofloat_table),insert_count_building_max_(option->insert_count_building_max),option_(option),submap_data_(submap_data),
front_map_publisher_node_0_(front_map_publisher_node_0),front_map_publisher_node_1_(front_map_publisher_node_1),
odd_hit_table_(make_odd_table(option->hit_value,uint15tofloat_table)),
odd_miss_table_(make_odd_table(option->miss_value,uint15tofloat_table))
{
    insert_count_building_=0;
    insert_count_matching_=0;
    map_num_id_=0;
    matching_map_=0;
    
}
Front_map_publisher::Front_map_publisher(std::string topic_name="Front_publish_map") : Node(topic_name) 
{
    auto qos = rclcpp::QoS(1).transient_local();//@TODO搞明白qos是干嘛的 保证订阅者能收到最后一条消息
    // 创建 Publisher 
    grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(topic_name, qos);//好像并不需要qos       
}

void Front_map_publisher::UpdateCell(std::vector<uint32_t>& renew_arr,Submap2D * submap) 
{
    auto& grid = submap->grid_;
    for (auto& index : renew_arr)
    {
        grid_msg_.data[grid_indexToOccu_index(index,grid)] = compute::Uint15ToOccupancy(submap->grid_.probability_cells_[index]) ;//这真的兼容吗 uint15->int8
    }
    
}

    //子图进行扩张/重置时必须要调整消息
void Front_map_publisher::AdjustMapMsg(Submap2D * submap)
{
    grid_msg_.info.width = submap->grid_.lenth_;
    grid_msg_.info.height = submap->grid_.wide_;

    Eigen::Rotation2Df R(submap->Pose_origin.yaw);
    Eigen::Vector2f origin_world = R * Eigen::Vector2f(submap->grid_.min_.x() * submap->resolution_,
                                                        submap->grid_.min_.y() * submap->resolution_) 
                                            + submap->Pose_origin.pose;//获取栅格左下角点的世界位姿
    grid_msg_.info.origin.position.x = origin_world.x();
    grid_msg_.info.origin.position.y = origin_world.y();

}
//根据grid拓展
void Front_map_publisher::extend(Submap2D * submap)
{
    auto& grid = submap->grid_;
    grid_msg_.data.resize(grid.probability_cells_.size());//直接原地扩张
    
    for (size_t i = 0; i < grid.probability_cells_.size(); ++i)
    {//填入数据
        grid_msg_.data[grid_indexToOccu_index(i,grid)] = compute::Uint15ToOccupancy(grid.probability_cells_[i]);
    }
    AdjustMapMsg(submap);
}

    //切换子图数据 在子图初始化时进行
void Front_map_publisher::ResetBySubmap(Submap2D * submap) 
{
        // 初始化子图 把grid搬过来   
    grid_msg_.header.frame_id = "map";
    grid_msg_.info.resolution = submap->resolution_;

    Eigen::Quaterniond q(Eigen::AngleAxisd(submap->Pose_origin.yaw, Eigen::Vector3d::UnitZ()));
    grid_msg_.info.origin.orientation.x = q.x();
    grid_msg_.info.origin.orientation.y = q.y();
    grid_msg_.info.origin.orientation.z = q.z();
    grid_msg_.info.origin.orientation.w = q.w();
    
    extend(submap);//起始扩张
}


//按全局坐标获取概率
uint16_t ActiveSubmaps2D::GetProbability_global(float x,float y) const
{
    return  submaps_[matching_map_].GetProbability_global(x,y);
}

uint16_t ActiveSubmaps2D::GetProbability_local(float x,float y)
{
    return  submaps_[matching_map_].GetProbability_local(x,y);
}


//用世界位姿来拿取概率值 先转到子图的局部位姿再计算概率
uint16_t Submap2D::GetProbability_global(float x,float y)
{
    return grid_.Get_Probability(
    compute::fast_floor(( (x-Pose_origin.pose.x())* cos_yaw_+(y-Pose_origin.pose.y())*sin_yaw_)*inv_resolution_),
    compute::fast_floor((  (y-Pose_origin.pose.y())*cos_yaw_- (x-Pose_origin.pose.x())*sin_yaw_)*inv_resolution_));
}

uint16_t Submap2D::GetProbability_local(float x,float y)
{
    return grid_.Get_Probability(x*inv_resolution_,y*inv_resolution_);
}

void ActiveSubmaps2D::insert(Pose_anglef& pose_best_global,std::vector<Eigen::Vector2f>& point_cloud_global,const std::vector<Eigen::Vector2f>& miss_points)
{//主要是处理插入逻辑           点云是全局点云
    if(submaps_.size() == 0)
    {//如果是刚开始 分配一个子图
        submaps_.emplace_back(pose_best_global,uint15tofloat_table_,odd_hit_table_,odd_miss_table_,map_num_id_,front_map_publisher_node_0_,option_);
        submaps_[0].insert(pose_best_global,point_cloud_global,miss_points);
        ++map_num_id_;
        ++insert_count_building_;//计算已插入扫描
    }
    else if(submaps_.size() == 1)
    {
        if(insert_count_building_ >= insert_count_building_max_/2)
        {//过半 分配一个新子图
            matching_map_ = 0;

            submaps_.emplace_back(pose_best_global,uint15tofloat_table_,odd_hit_table_,odd_miss_table_,map_num_id_,front_map_publisher_node_1_,option_);
            //创建新子图
            submaps_[0].insert(pose_best_global,point_cloud_global,miss_points);
            submaps_[1].insert(pose_best_global,point_cloud_global,miss_points);

            ++map_num_id_;
            insert_count_matching_ = 1+insert_count_building_;
            insert_count_building_ = 1; //现在建新图然后切换match
        }
        else
        {
            submaps_[0].insert(pose_best_global,point_cloud_global,miss_points);
            ++insert_count_building_;//只更新图一
        }
    }
    else
    {//双子图  这里需要处理冻结子图的逻辑
        if (insert_count_matching_ >= insert_count_building_max_-1)
        {//如果可以冻结子图了   再分配一个新子图
            auto& submap_freezee= submaps_[matching_map_];
            submap_freezee.insert(pose_best_global,point_cloud_global,miss_points);//最后插入这一帧后冻结

            //下面进行对子图的裁剪
            Eigen::Vector2i max_know = submap_freezee.grid_.known_cells_box_.max();
            Eigen::Vector2i min_know = submap_freezee.grid_.known_cells_box_.min();
            uint32_t lenth_freeze = max_know.x() - min_know.x() + 1;
            uint32_t wide_freeze  = max_know.y() - min_know.y() + 1;
            std::vector<uint16_t> grid_data;
            grid_data.reserve(lenth_freeze*wide_freeze);
            for (size_t i = 0; i <wide_freeze; ++i)
            {
                for (size_t j = 0; j <  lenth_freeze; ++j)
                {
                    grid_data.emplace_back(submap_freezee.grid_.Get_ProbabilityUncheck(min_know.x()+j,max_know.y()-i) );
                }
            }
            submap_data_->push(std::make_shared<submap_back>(submap_freezee.Pose_origin,submap_freezee.id,std::move(grid_data),min_know,lenth_freeze,wide_freeze) );
            //数据传入后端  没招了

            //创建新子图 可以反复利用空间
            submaps_[matching_map_].Reset(pose_best_global,map_num_id_);

            submaps_[0].insert(pose_best_global,point_cloud_global,miss_points);
            submaps_[1].insert(pose_best_global,point_cloud_global,miss_points);//先插入扫描

            ++map_num_id_;
            insert_count_matching_ = 1+insert_count_building_;
            insert_count_building_ = 1;
            matching_map_ ^= 1;

        }
        else
        {
            submaps_[0].insert(pose_best_global,point_cloud_global,miss_points);
            submaps_[1].insert(pose_best_global,point_cloud_global,miss_points);//两个都插入扫描
            ++insert_count_building_;
            ++insert_count_matching_;
        }
    }
}

//输入的是局部点云 全局位姿
void Submap2D::insert(Pose_anglef& pose_best_global,std::vector<Eigen::Vector2f>& point_cloud_global,const std::vector<Eigen::Vector2f>& miss_points)
{                     //@TODO这里需要ai核查一下                                                        //局部点云

    //插入前必须先转为子图局部点云
    point_cloud_local.resize(point_cloud_global.size());

    Eigen::Rotation2Df R_submap_inv(-Pose_origin.yaw);//从全局到子图局部

    for (size_t i = 0; i < point_cloud_global.size(); ++i)
    {
        point_cloud_local[i] = R_submap_inv * (point_cloud_global[i] - Pose_origin.pose);
    }
    
    Eigen::AlignedBox2i box_extend;
    for (auto& point : point_cloud_local)
    {
        box_extend.extend(Eigen::Vector2i{compute::fast_floor(point.x()*inv_resolution_),compute::fast_floor(point.y()*inv_resolution_)});//看看需不需要扩增        
    }
    if (!grid_.max_cells_box_.contains(box_extend.max()) || !grid_.max_cells_box_.contains(box_extend.min()))
    {//看来是需要   可能会有少量的点在外面，但其实不影响
       grid_.extend(box_extend.min(),box_extend.max());
       front_map_publisher_node_->extend(this);//在这里扩增发布地图
    }
    //好了开始用超采样计算得分  使用多个点多次访问尝试更新
    
    //std::vector<std::pair<Eigen::Vector2i,uint16_t>> renew;//记录需要更新的点 我说实话不如原地更新
    //ends.reserve(range_data.returns.size());
    const double superscaled_resolution = resolution_ / kSubpixelScale_;//亚精度因子 提高精度 大概是1000左右 我们降为10~100就行了
    const uint32_t inv_superscaled_resolution = 1.0/superscaled_resolution + 1;
    const double inv_kSubpixelScale = 1.0/kSubpixelScale_; //1/100
  
    Eigen::Rotation2D beginToSubmap(-Pose_origin.yaw);//子图旋转角
    const Eigen::Vector2f origin_local = beginToSubmap * (pose_best_global.pose - Pose_origin.pose);
    const Eigen::Vector2i super_begin(
        compute::fast_floor(origin_local.x() * inv_superscaled_resolution),
        compute::fast_floor(origin_local.y() * inv_superscaled_resolution));
    // 计算起始点

  //  std::function get_index([super_min,super_max,super_lenth_]
   //     (int x,int y){ return (y-super_min.y()) *super_lenth_ + x-super_min.x();});//计算超采样的index
    std::vector<uint32_t> hit_points_renew;
    std::vector<uint32_t> miss_points_renew;
    for (const Eigen::Vector2f& hit_point : point_cloud_local) 
    {
        grid_.ApplyLookupTable(hit_point.x(),hit_point.y(),odd_hit_table_,hit_points_renew);//还原整数截断  更新占据 放入命中数组
    }

    Eigen::Vector2i point_temp;
  //下面使用超采样的射线更新栅格

    for (const Eigen::Vector2f& hit_point : point_cloud_local) 
    {
        point_temp[0]  = compute::fast_floor(hit_point.x()* inv_superscaled_resolution); 
        point_temp[1]  = compute::fast_floor(hit_point.y()* inv_superscaled_resolution); 
        RayToRenewGrid(super_begin,point_temp, odd_miss_table_,miss_points_renew,inv_kSubpixelScale);
    }

    point_cloud_local.resize(miss_points.size());//复用一下
    for (size_t i = 0; i < miss_points.size(); ++i)
    {
        point_cloud_local[i] = R_submap_inv * (miss_points[i] - Pose_origin.pose);
    }
    
    for (const Eigen::Vector2f& miss_point : point_cloud_local) 
    {
        point_temp[0]  = compute::fast_floor(miss_point.x()* inv_superscaled_resolution); 
        point_temp[1]  = compute::fast_floor(miss_point.y()* inv_superscaled_resolution); 
        RayToRenewGrid(super_begin,point_temp , odd_miss_table_,miss_points_renew,inv_kSubpixelScale);
    }

    front_map_publisher_node_->UpdateCell(miss_points_renew,this);
    front_map_publisher_node_->UpdateCell(hit_points_renew,this);//更新发布消息

    grid_.clearFlag(miss_points_renew);
    grid_.clearFlag(hit_points_renew);//更新完后根据数组清除标志位
    //更新发布消息
    return;
}

//根据超采样的开始与结束点更新栅格 都是局部
void Submap2D::RayToRenewGrid(const Eigen::Vector2i& point_begin,
                              const Eigen::Vector2i& point_end,
                            std::shared_ptr<std::vector<uint16_t>>table,std::vector<uint32_t>& renew_point,const double& inv_kSubpixelScale_)
{                                               //@todo vector2d在超采样下会爆炸吗  实际上传入的是vector2i 引用真的合法吗
    if (point_begin.x() > point_end.x()) 
    {
        return RayToRenewGrid(point_end, point_begin, table,renew_point,inv_kSubpixelScale_);//end的x值一定会大于begin 但能不能别这样写
    }
    
    if (compute::fast_floor(point_begin.x() * inv_kSubpixelScale_) ==compute::fast_floor(point_end.x() * inv_kSubpixelScale_)) 
    {
        //对于垂直线段  当还原成正常栅格后在同一条直线时
        Eigen::Array2i current( compute::fast_floor(point_begin.x() * inv_kSubpixelScale_) ,
                    compute::fast_floor( std::min(point_begin.y(), point_end.y())  * inv_kSubpixelScale_) );

        grid_.ApplyLookupTable(current.x(),current.y(),table,renew_point);
        const int end_y = compute::fast_floor(std::max(point_begin.y(), point_end.y()) *inv_kSubpixelScale_);
        for (; current.y() <= end_y; ++current.y()) 
        {
            if ( renew_point.back() !=  grid_.Get_index(current.x(),current.y())) 
            {
                grid_.ApplyLookupTable(current.x(),current.y(),table,renew_point);//尝试直接推入更新并标记
            }
        }
        return;
    }
    const uint32_t super_scale = 1.0/inv_kSubpixelScale_;
    const int64_t dx = point_end.x() - point_begin.x();//居然还有这种
    const int64_t dy = point_end.y() - point_begin.y();
    const int64_t denominator = 2 * dx *super_scale;//x轴步长

    // The current full pixel coordinates. We scaled_begin at 'scaled_begin'.
    Eigen::Vector2i current(point_begin.x() * inv_kSubpixelScale_,point_begin.y() * inv_kSubpixelScale_);//第一步默认是起始格的实际栅格
    grid_.ApplyLookupTable(current.x(),current.y(),table,renew_point);
    //传入的是超采样的点
    // To represent subpixel centers, we use a factor of 2 * 'subpixel_scale' in
    // the denominator.
    // +-+-+-+ -- 1 = (2 * subpixel_scale) / (2 * subpixel_scale)
    // | | | |
    // +-+-+-+
    // | | | |
    // +-+-+-+ -- top edge of first subpixel = 2 / (2 * subpixel_scale)
    // | | | | -- center of first subpixel = 1 / (2 * subpixel_scale)
    // +-+-+-+ -- 0 = 0 / (2 * subpixel_scale)

    // The center of the subpixel part of 'scaled_begin.y()' assuming the
    // 'denominator', i.e., sub_y / denominator is in (0, 1).
    int64_t sub_y = (2 * (point_begin.y() % super_scale) + 1) * dx;//sub_y / denominator 就是在一个格子内的归一化y偏移的中心化表示 +0.5就是中心化  而且是tm的整数  你到底要干嘛  舍弃了低位  呃也行吧
        //这里*2是要避免浮点    sub_y就是起始点在那个栅格内到下边界的距离
    // The distance from the from 'scaled_begin' to the right pixel border, to be
    // divided by 2 * 'subpixel_scale'.
    const int first_pixel = 2 * super_scale - 2 * (point_begin.x() % super_scale) - 1;//一个格子内右边界到发射点中心的实际栅格距离   当然实际上还要除以2
    // The same from the left pixel border to 'scaled_end'.
    const int last_pixel = 2 * (point_end.x() % super_scale) + 1;//结束格中心

    // The full pixel x coordinate of 'scaled_end'.
    const int end_x = std::max(point_begin.x(), point_end.x()) * inv_kSubpixelScale_;//计算实际结束点 整数截断
    //用整数模拟浮点精度的来了你们聊 
    // Move from 'scaled_begin' to the next pixel border to the right.
    sub_y += dy * first_pixel;//计算首个格子内到达边界后y偏移
    if (dy > 0) 
    {
        while (true) 
        {
            //current 就是正常栅格下起始点
            if (renew_point.back() !=  grid_.Get_index(current.x(),current.y()) )
            {//尝试更新概率栅格
                grid_.ApplyLookupTable(current.x(),current.y(),table,renew_point);
            }
            while (sub_y > denominator) 
            {//这里要两边同除den才好看 实际就是检测偏移超出一格实际栅格没有
                sub_y -= denominator;//超出就 -1  计算下一格
                ++current.y();
                if (renew_point.back() !=  grid_.Get_index(current.x(),current.y()) )
                {//尝试更新概率栅格
                    grid_.ApplyLookupTable(current.x(),current.y(),table,renew_point);
                }
            }
            ++current.x();//这一格检查完了， 移动到下一列
            if (sub_y == denominator) 
            {
                sub_y -= denominator;//正好到达边界(一定是格子右上角)的话，算下一格的
                ++current.y();//推进
            }
            if (current.x() == end_x)
            {
                break;//到达终点列时退出
            }
            // Move from one pixel border to the next.
            sub_y += dy * 2 * super_scale;//计算经过一整个完整格子的y偏移
        }
         // Move from the pixel border on the right to 'scaled_end'.
        sub_y += dy * last_pixel;//最后再计算最后一个格子的
        if (renew_point.back() !=  grid_.Get_index(current.x(),current.y()) )
        {//尝试更新概率栅格
            grid_.ApplyLookupTable(current.x(),current.y(),table,renew_point);
        }
        while (sub_y > denominator) 
        {
            sub_y -= denominator;
            ++current.y();
            if (renew_point.back() !=  grid_.Get_index(current.x(),current.y()) )
            {//尝试更新概率栅格
                grid_.ApplyLookupTable(current.x(),current.y(),table,renew_point);
            }
        }
    }
    else
    {//dy<0的情况
        //与上面相同  
        while (true) 
        {
            if (renew_point.back() !=  grid_.Get_index(current.x(),current.y()) )
            {//尝试更新概率栅格
                grid_.ApplyLookupTable(current.x(),current.y(),table,renew_point);
            }
            while (sub_y < 0) 
            {
                sub_y += denominator;
                --current.y();
                if (renew_point.back() !=  grid_.Get_index(current.x(),current.y()) )
                {//尝试更新概率栅格
                    grid_.ApplyLookupTable(current.x(),current.y(),table,renew_point);
                }
            }
            ++current.x();
            if (sub_y == 0) 
            {
                sub_y += denominator;
                --current.y();
            }
            if (current.x() == end_x) 
            {
                 break;
            }
            sub_y += dy * 2 * super_scale;
        }
        sub_y += dy * last_pixel;
        if (renew_point.back() !=  grid_.Get_index(current.x(),current.y()) )
        {//尝试更新概率栅格
            grid_.ApplyLookupTable(current.x(),current.y(),table,renew_point);
        }
        while (sub_y < 0) 
        {
            sub_y += denominator;
            --current.y();
            if (renew_point.back() !=  grid_.Get_index(current.x(),current.y()) )
            {//尝试更新概率栅格
                grid_.ApplyLookupTable(current.x(),current.y(),table,renew_point);
            }
        }
    }
}

}//space