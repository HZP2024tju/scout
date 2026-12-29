#include "compute.hpp"
#include "math.h"

namespace compute
{
    
float normalize_angle(float angle) 
{
    // 如果角度在正常范围内（绝大多数情况），直接返回
    if (angle >= -M_PI && angle <= M_PI) {
        return angle;
    }
    
    // 超出范围才进入循环
    while (angle > M_PI)  angle -= 2.0f * M_PI;
    while (angle < -M_PI) angle += 2.0f * M_PI;
    
    return angle;
}


}