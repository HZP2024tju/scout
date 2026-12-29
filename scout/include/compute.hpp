#ifndef _COMPUTE_HPP_
#define _COMPUTE_HPP_
#include <stdint.h>
#include <algorithm> 
#include "ceres/jet.h"

#include "settings.hpp"
namespace compute
{
//用p计算odds
inline float Odds(float p)
{//float精度足够
    return p/(1.f-p);
}

inline float Odds2P(float odds)
{
    return odds / (odds + 1.f);
} 
//0.1~0.9浮点转到[1,32767]
inline uint16_t BoundFloat2Uint15(float input)//到时候实际概率就这么算
{
    std::clamp(input,0.1f,0.9f);//规范到这之间
    return  std::clamp( static_cast<int>(((input-0.1f)/0.8f)*32766 +1),1,32767 );//防止浮点误差
} 
inline float BoundUint15tofloat(uint16_t input)//[1,32767]
{
    return  std::clamp( static_cast<float>((   (input-1)/32766.0)*0.8f+ 0.1) ,0.1f,0.9f);//防止浮点误差
} 

inline int fast_floor(float x)
{
    // 利用 C++ 默认的向零截断特性，对负数做特殊处理
    int i = static_cast<int>(x);
    return (x < 0 && i != x) ? i - 1 : i;
}
inline int8_t Uint15ToOccupancy(uint16_t v) 
{
    if (v == unknow_value) return -1;                       // unknown
    return static_cast<int8_t>(std::lround(v / 32767.0 * 100.0));    
}

//处理负数取余情况 dest%src
inline int64_t floor_mod(int64_t dest, int64_t src) 
{
    int64_t r = dest % src;
    return r < 0 ? r + src : r;
}

float normalize_angle(float angle) ;

}//namespace
#endif