#include "client.hpp"
namespace scout
{
scout_client_node::scout_client_node(client_options* options,std::string Sub_topicname,std::string Pub_topicname) : Node("client")
{
    auto qos = rclcpp::QoS(1).transient_local();
    pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(Pub_topicname, qos);//@TODO QOS能保留10条数据吗

    sub_ = this->create_subscription<scout_msg::msg::SubmapList>(Sub_topicname,qos,
        [this]( scout_msg::msg::SubmapList::SharedPtr msg){scout_client_node::back_recv_callback(msg);} ); //传入的回调函数必须是一个实例

         // 两个订阅 → 同一个 mpmc 队列
    sub_active0_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "active_grid_0", qos,
        [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg){ this->front_active0_recv_callback(msg); });
    sub_active1_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "active_grid_1", qos,
        [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg){ this->front_active1_recv_callback(msg); });

        
    resolution_ = options->resolution;
    inv_resolution_ = 1.0/resolution_;
    min_cell[1] = - options->wide/options->resolution/2.0;
    min_cell[0] = - options->lenth/options->resolution/2.0;

    max_cell[1] =  options->wide/options->resolution/2.0;
    max_cell[0] =  options->lenth/options->resolution/2.0;//计算最大最小栅格坐标

    lenth_ = max_cell[0] - min_cell[0] +1 ;
    wide_ = max_cell[1] - min_cell[1] +1 ;

    map_.header.frame_id = "map";
    map_.header.stamp = now();
    map_.info.resolution = options->resolution;      // 米/格
    map_.info.width  = lenth_;
    map_.info.height = wide_;
    map_.info.origin.position.x = (min_cell.x())* resolution_;   // 左下角世界坐标 这里是约定说点都是角点所以不需要+0.5
    map_.info.origin.position.y = (min_cell.y())* resolution_;
    Eigen::Quaterniond q(Eigen::AngleAxisd(0, Eigen::Vector3d::UnitZ()));
    map_.info.origin.orientation.x = q.x();
    map_.info.origin.orientation.y = q.y();
    map_.info.origin.orientation.z = q.z();
    map_.info.origin.orientation.w = q.w();
    
    max_grid_box_.extend(max_cell);
    max_grid_box_.extend(min_cell);
    map_.data.resize(lenth_*wide_,-1) ;  // int8，row-major，左下角开始
    
}

//放在主循环里面来对消息进行处理 这个函数是线程安全的
void scout_client_node::check_and_insert_front_msg()
{
    nav_msgs::msg::OccupancyGrid::SharedPtr msg;

    boost::mutex::scoped_lock lock(map_mutex_);//rall写法 上锁

    while (front_active0_msgs_.pop(msg) || front_active1_msgs_.pop(msg))
    {
        Eigen::Vector2i map_min(fast_floor(msg->info.origin.position.x * inv_resolution_),
                                fast_floor(msg->info.origin.position.y*inv_resolution_));

        double resolution = msg->info.resolution;//该子图的分辨率
        double yaw =  tf2::getYaw(msg->info.origin.orientation);//从四元数变为子图位姿yaw角
        Eigen::Rotation2Dd R(yaw);

        Eigen::Vector2d submap_origin(msg->info.origin.position.x, msg->info.origin.position.y);//左下角

        Eigen::AlignedBox2i current_box;
        
        double W = msg->info.width  * resolution;   // 米
        double H = msg->info.height * resolution;   // 米
        for (double cx : {0.0, W})
            for (double cy : {0.0, H})
            {
                Eigen::Vector2d corner = submap_origin + R * Eigen::Vector2d(cx, cy);
                current_box.extend(Eigen::Vector2i(
                    fast_floor(corner.x() * inv_resolution_),
                    fast_floor(corner.y() * inv_resolution_)));
            }

        if (!max_grid_box_.contains(current_box.max()) || !max_grid_box_.contains(current_box.min()))
        {
            msg_grid_extend(current_box);
        }

        uint32_t width =  msg->info.width;
        for (size_t i = 0; i < msg->data.size(); ++i)
        {
            if(msg->data[i] != -1)
            {
                Eigen::Vector2d point_world=  ((R* Eigen::Vector2d{ (i % width)*resolution,i/width*resolution})
                                        +  submap_origin) * inv_resolution_ ;//先计算相对坐标然后换为世界坐标最后转为我们的栅格
                Eigen::Vector2i point_grid(fast_floor(point_world.x()),fast_floor(point_world.y()));
                if ( max_grid_box_.contains(point_grid))
                {
                    point_grid -= min_cell;
                    int8_t& cell = map_.data[point_grid.x() + point_grid.y() * lenth_]; //把栅格坐标换为map坐标
                    if (msg->data[i] >= 0 )   //只写占据不写未知
                        cell = msg->data[i];
                }
            }
        }
        RCLCPP_INFO(this->get_logger(),"已收到前端map");
    }

    map_.header.stamp = this->now();
    pub_->publish(map_);//发布
    
}
}//namespace
