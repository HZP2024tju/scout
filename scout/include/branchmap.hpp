#ifndef _BRANCHMAP_HPP_
#define _BRANCHMAP_HPP_
#include <vector>
#include <deque>
#include "Eigen/Dense"
#include <omp.h>

#include "settings.hpp"
#include "base_struct.hpp"
#include "compute.hpp"

namespace scout
{
class BranchMaps
{//每个子图一个的分支定界图
public:
    BranchMaps(submap_back& submap,uint8_t branch_depth);
    void Makebranchmap(const submap_back& submap,const uint32_t window_length,std::vector<uint16_t>& branch_map,std::vector<std::deque<uint16_t>>& max_queues_);//回环时候的分支定界预计算

private:
    void Addmax_queueValue(const uint16_t value,std::deque<uint16_t>& max_queue) ;
    void RemoveValue(const uint16_t value,std::deque<uint16_t>& max_queue);
    std::vector<std::vector<uint16_t>> BranchmapStack;
};


}//namespace
#endif