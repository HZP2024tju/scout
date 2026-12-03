#ifndef _GRID2D_HPP_
#define _GRID2D_HPP_
#include <vector>
#include <algorithm>
#include <Eigen/Dense>
#include <memory>

#include "settings.hpp"
#include "base_struct.hpp"
#include "compute.hpp"
namespace scout
{

//我们认为栅格的点向左下角对齐
class grid2d
{
public:
    grid2d(int lenth , int wide);//这里确定子图的栅格的大小
    ~grid2d();

    // @todo 这里inline真的好吗
inline uint16_t Get_Probability(int x,int y) const
{
    if(known_cells_box_.contains(Eigen::Vector2i(x, y)))
    {
        return probability_cells_[Get_index(x,y)];
    }
    else return unknow_value;
}

//给ceres用的
inline uint16_t Get_ProbabilityUncheck(int x,int y) const
{
    return probability_cells_[Get_index(x,y)];

}

//不进行溢出检查 请首先检查know_box
inline uint32_t Get_index(int x,int y) const
{
    return (y-min_.y()) *lenth_ + x-min_.x();
}


inline void clearFlag(std::vector<uint32_t>& renew_point)
{
    for (auto& index : renew_point)
    {
        probability_cells_[index] &= ~kUpdateFlag ;
    }
    
}
    void extend(Eigen::Vector2i& min,Eigen::Vector2i& max);
    //使用局部点更新概率栅格
    void ApplyLookupTable(int x,int y,const std::shared_ptr<std::vector<uint16_t>>table,std::vector<uint32_t>& renew_point);

    void Reset(uint32_t lenth,uint32_t wide) 
    {//按新的长和重建grid
        known_cells_box_.setEmpty();
        max_cells_box_.setEmpty();
        
        max_ = Eigen::Vector2i(compute::fast_floor(0.5f*lenth),compute::fast_floor(0.5f*wide));
        min_ = Eigen::Vector2i(compute::fast_floor(-0.5f*lenth),compute::fast_floor(-0.5f*wide));
        
        lenth_=max_.x()-min_.x()+1;
        wide_=max_.y()-min_.y()+1;

        max_cells_box_.extend(max_);
        max_cells_box_.extend(min_);

        probability_cells_.resize(lenth_ * wide_, unknow_value); 
    }
    
    Eigen::AlignedBox2i max_cells_box_;//最大边界
    uint32_t lenth_;
    uint32_t wide_;
    Eigen::Vector2i max_;//地图的最大囊括范围
    Eigen::Vector2i min_;//地图的最小囊括范围  同时也是获取index的索引
    std::vector<uint16_t> probability_cells_;//本体
    Eigen::AlignedBox2i known_cells_box_;//已探索边界
private:
 // MapLimits limits_;
    
    std::vector<int> update_indices_;//本次更新的栅格 已扁平化   为了在高速搜索时加快效率
    
    float min_probability_;
    float max_probability_;//概率上下界
    
    
    const std::vector<float>* uint15toflaot_table_;
};
}
#endif