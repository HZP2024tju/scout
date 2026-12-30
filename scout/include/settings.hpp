#ifndef _SETTINGS_HPP_
#define _SETTINGS_HPP_
#define cache_line_lenth 64 //缓存行字节长 防止发生伪共享
#define unknow_value 0  //我们设计点最低的可信度为1，也就是说值为0的时候是未知点
#define SCOUT_DEBUG_MODE 1
#define SCOUT_OMP_THREAD_NUM_FRONT 2//前端线程数，不建议太多
#define SCOUT_OMP_THREAD_NUM_BACK 2//后端线程数，不建议太多

#define Point_Unknow Eigen::Vector2f{NAN, NAN}

constexpr uint16_t kUpdateFlag = 1u << 15;//carto也是这么写的  会不会有更好的方法?

#endif