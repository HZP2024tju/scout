#include "compute.hpp"
#include "imu.hpp"

namespace  sense
{
    //构造函数
Imu_node::Imu_node(std::string name,std::shared_ptr<boost::lockfree::spsc_queue<ImuMsg,boost::lockfree::capacity<50>>>quene ,std::string topic )
        :Node(name),quene_(quene)
{
    sub_ = this->create_subscription<sensor_msgs::msg::Imu>(topic,10,
    [this](sensor_msgs::msg::Imu::SharedPtr imu_data){this->imu_callback(imu_data);} ); //传入的回调函数必须是一个实例
}

void Imu_node::imu_callback(const sensor_msgs::msg::Imu::SharedPtr& imu_data ) //ros2习惯写法
{//话题回调函数   基于标准消息
    quene_->push( ImuMsg(imu_data->header.stamp,imu_data->angular_velocity.z));

}

odom_node::odom_node(std::string name,std::shared_ptr<boost::lockfree::spsc_queue<OdomMsg,boost::lockfree::capacity<50>>>quene ,std::string topic )
        :Node(name),quene_(quene)
{
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    sub_ = this->create_subscription<nav_msgs::msg::Odometry>(topic,10,
    [this](nav_msgs::msg::Odometry::SharedPtr odom_data){this->odom_callback(odom_data);} ); //传入的回调函数必须是一个实例
}

void odom_node::odom_callback(const nav_msgs::msg::Odometry::SharedPtr& odom_data ) //ros2习惯写法
{//话题回调函数   基于标准消息
    const rclcpp::Time stamp(odom_data->header.stamp);

    auto& pose = odom_data->pose.pose;
    OdomMsg msg(stamp, Eigen::Vector2f(pose.position.x, pose.position.y), pose.orientation);
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        odom_msg_newest_ = msg;
    }
    quene_->push(msg);
}

void odom_node::publishMapToOdom(const scout::Pose_anglef& Pose_best_map) 
{
    // 提取旋转 (Rotation) 并转为四元数
    OdomMsg odom_msg_newest_temp;
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (!odom_msg_newest_) return;
        odom_msg_newest_temp = *odom_msg_newest_;
    }
    float yaw_odom = 2.0f * std::atan2(odom_msg_newest_temp.yaw_q.z, odom_msg_newest_temp.yaw_q.w);
    
    map_to_odom_yaw_ = Pose_best_map.yaw - yaw_odom;//即刻获取当前时间下的坐标系差值
    Eigen::Rotation2Df R(map_to_odom_yaw_);
    Eigen::Vector2f translation = Pose_best_map.pose - R*odom_msg_newest_temp.pose;

    Eigen::Quaternionf q(Eigen::AngleAxisf(Pose_best_map.yaw - yaw_odom, Eigen::Vector3f::UnitZ()));
    tf_map_to_odom_.transform.rotation.x = q.x();
    tf_map_to_odom_.transform.rotation.y = q.y();
    tf_map_to_odom_.transform.rotation.z = q.z();
    tf_map_to_odom_.transform.rotation.w = q.w();

    // 填充 Header 信息
    tf_map_to_odom_.header.stamp = odom_msg_newest_temp.stamp;         // 时间戳（必须与传感器数据时间戳一致）
    tf_map_to_odom_.header.frame_id = "map";      // 父坐标系
    tf_map_to_odom_.child_frame_id = "odom";      // 子坐标系

    // 提取平移 (Translation)
    tf_map_to_odom_.transform.translation.x = translation.x();
    tf_map_to_odom_.transform.translation.y = translation.y();

    // 5. 发送 TF
    tf_broadcaster_->sendTransform(tf_map_to_odom_);
}

pose_extrapolator::pose_extrapolator(rclcpp::executors::SingleThreadedExecutor::SharedPtr exec, scout::Options* options):
exec_(exec),imu_trust_time_(options->imu_trust_time),odom_trust_time_(options->odom_trust_time),
pose_trust_time_(options->pose_trust_time),
imu_time_newest_(0),imu_time_push_(0),
angle_velocity_from_imu_(0),velocity_from_odom_(0,0),velocity_from_poses_(0,0),
angle_velocity_from_poses_(0)
{                                                       //@todo 解耦

}


void pose_extrapolator::add_pose(Eigen::Vector2f &new_pose,float& angle, rclcpp::Time stamp)
{                                                                   //一般与laser共用一个stamp

    if (!pose_data_.empty() && stamp.seconds() <= pose_data_.back().stamp.seconds()) 
    {
        RCLCPP_ERROR(odom_node_->get_logger(), "时间戳未递增，忽略此位姿");
        return; 
    }

    pose_data_.emplace_back(stamp,new_pose,angle);
    double time_now = stamp.seconds();
    imu_time_push_ = time_now;
    odom_push_time_last = time_now;
    if(pose_data_.size()<=1)
    {//大概是第一次开始
        return;
    }

    while (pose_data_.size() >2&&  ((stamp - pose_data_[0].stamp).seconds()) >= pose_trust_time_)
    {                                       //嵌入式平台算double很费时间
        pose_data_.pop_front();
    }

    double delta_time = (stamp- pose_data_.front().stamp).seconds(); 
    delta_time = delta_time > 1e-7 ? delta_time :1e-7;
    velocity_from_poses_= (new_pose -pose_data_.front().pose )/delta_time;
    angle_velocity_from_poses_ = compute::normalize_angle(angle - pose_data_.front().yaw)/delta_time;
}

//按时间进行姿态外推 不能倒着推
void pose_extrapolator::extrapolator(const double& time_push,scout::Pose_anglef& pose_push)
{//time:需要推进到的时间
    if (pose_data_.empty()) return;
    double base_pose_time = pose_data_.back().stamp.seconds();//上一次最佳位姿的时间

    if (base_pose_time > time_push || imu_time_push_ > time_push || odom_push_time_last>time_push)
    {//这种情况应该不会发生吧
       RCLCPP_ERROR(odom_node_->get_logger(),
     "外推错误 base=%.6f imu_push=%.6f odom_renew=%.6f target=%.6f",
    base_pose_time, imu_time_push_, odom_push_time_last, time_push);//ERROR 报外推错误了 长时间静止概率发生 @TODO解决一下
        pose_push.pose = pose_data_.back().pose;
        pose_push.yaw = pose_data_.back().yaw;
        return;
    }

    //仅积分到这一束为止，将后续样本保留在队列中
    sense::Imu_node::ImuMsg imu_msg;
    while (angle_velocityer_->read_available() &&
           angle_velocityer_->front().stamp.seconds() <= time_push)
    {
        //const auto sample = angle_velocityer_->front();
        angle_velocityer_->pop(imu_msg);
        const double msg_time = imu_msg.stamp.seconds();
        if (msg_time < imu_time_newest_) continue; //防止发来的消息逆推 上一次的消息
        if (msg_time > imu_time_push_)  //倒掉在最新位姿前面的数据
        {
            pose_push.yaw += (msg_time - imu_time_push_) *(imu_msg.angular_velocity + angle_velocity_from_imu_)/2.0;
            imu_time_push_ = msg_time;
        }
        imu_time_newest_ = msg_time;
        angle_velocity_from_imu_ = imu_msg.angular_velocity;
    }

    
    if (angle_velocityer_->read_available() && angle_velocityer_->front().stamp.seconds() > time_push)
    {
        const auto& next = angle_velocityer_->front();//下一个
        const double dt = time_push - imu_time_push_;
        const double remaining = next.stamp.seconds() - imu_time_push_;//还差多少时间到下一个
        const float prev = angle_velocity_from_imu_;
        angle_velocity_from_imu_ += (next.angular_velocity - prev) * (dt / remaining);
        pose_push.yaw += dt * (prev + angle_velocity_from_imu_) * 0.5;//梯形积分
    }
    else if(time_push - imu_time_newest_ <= imu_trust_time_)
    {
        pose_push.yaw += (time_push - imu_time_push_) * angle_velocity_from_imu_;
    }
    else
    {
        pose_push.yaw += (time_push - imu_time_push_) * angle_velocity_from_poses_;
    }

    imu_time_push_ = time_push;



    Eigen::Vector2f velocity ;
    if (time_push - odom_push_time_new <= odom_trust_time_ && has_odom_)
    {   
        velocity = Eigen::Rotation2Df(odom_node_->getMapToOdomAngle()) * velocity_from_odom_;
    }
    else if(odom_data_->read_available())
    {
        if (has_odom_ ==false)
        {
            odom_msg_last = odom_data_->front();
            has_odom_ = true;
        }

        // 在多次扫描之间保留上一个里程计样本
        while (odom_data_->read_available() != 1)
        {
            odom_data_->pop();//直接推到底
        }
        odom_node::OdomMsg odom_msg;
        odom_data_->pop(odom_msg);

        const double msg_time = odom_msg.stamp.seconds();
        odom_push_time_new = msg_time;
        velocity_from_odom_ = (odom_msg.pose - odom_msg_last.pose) / (msg_time - odom_msg_last.stamp.seconds() + 1e-6);
        odom_msg_last = odom_msg;

        velocity = Eigen::Rotation2Df(odom_node_->getMapToOdomAngle()) * velocity_from_odom_;
    }
    else
    {
        velocity = velocity_from_poses_;
    }
    pose_push.pose += velocity * (time_push - odom_push_time_last);
    odom_push_time_last = time_push;
}


}//namespace