#include "grid2d.hpp"

#include "settings.hpp"
namespace scout
{

grid2d::grid2d(int lenth , int wide):
max_(compute::fast_floor(0.5f*lenth),compute::fast_floor(0.5f*wide)),
min_(compute::fast_floor(-0.5f*lenth),compute::fast_floor(-0.5f*wide))
{
    lenth_=max_.x()-min_.x()+1;
    wide_=max_.y()-min_.y()+1;
    probability_cells_.resize(lenth_*wide_,unknow_value);
    max_cells_box_.extend(max_);
    max_cells_box_.extend(min_);
}


//扩张之前一定要想清楚 这里会按传入的点每次扩张2倍
void grid2d::extend(Eigen::Vector2i& min,Eigen::Vector2i& max)
{
   // constexpr static float edge_offset = 1e-6;//@TODO 这里到底是怎么边界判断
   // min += edge_offset;
   // max += edge_offset;

    if( !max_cells_box_.contains(min)|| !max_cells_box_.contains(max))
    {

        Eigen::Vector2i current_min(-lenth_,-wide_);//自动先乘2
        Eigen::Vector2i current_max(lenth_,wide_);
        
        while (current_max.x() < max.x() || current_max.y() < max.y() || 
               current_min.x() > min.x() || current_min.y() > min.y()) 
        {
            current_max = current_max.array() * 2;
            current_min = current_min.array() * 2;  //我们可以保证min点都是负的所以可以这样倍增
        }
        uint32_t new_lenth = current_max.x()- current_min.x()+1;
        uint32_t new_wide = current_max.y()- current_min.y()+1;
        std::vector<uint16_t> new_grid;
        
        const int x_offset = min_.x() - current_min.x(); //倍增以后的偏移
        const int y_offset = min_.y() - current_min.y(); //倍增以后的偏移  请避免除2

        new_grid.resize(new_lenth*new_wide,unknow_value);
        for (size_t i = 0; i < wide_; ++i)
        {
            memcpy( &(new_grid[(y_offset+i)*new_lenth + x_offset]),&(probability_cells_[i*lenth_]),lenth_*sizeof(uint16_t));//这样可以保证前后get index的一致性
        }
        
        probability_cells_ = std::move(new_grid);
        lenth_ = new_lenth;
        wide_ = new_wide;
        max_ = current_max;
        min_ = current_min;
        max_cells_box_.extend(max_);
        max_cells_box_.extend(min_);
    }
}

void grid2d::ApplyLookupTable(int x,int y,const std::shared_ptr<std::vector<uint16_t>>table,std::vector<uint32_t>& renew_point)
{
    if(max_cells_box_.contains(Eigen::Vector2i(x,y)))
    {
        uint32_t index = Get_index(x,y);
        auto& cell_ = probability_cells_[index];

        if(cell_ & kUpdateFlag)
        {//如果已更新    这样也可以防止无端地更新墙后的东西
            return;
        }
        else
        {
            cell_ = (*table)[probability_cells_[index]] ;//用odd进行更新
            cell_ = cell_ | kUpdateFlag;
            renew_point.emplace_back(index);
            known_cells_box_.extend(Eigen::Vector2i(x,y));
        } 
    }
}


}//space