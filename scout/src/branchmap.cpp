#include "branchmap.hpp"

namespace scout
{

BranchMaps::BranchMaps(submap_back& submap,uint8_t branch_depth)
{
    if(branch_depth <= 1)
    {//窗口太小
        return;
    }
    std::vector<std::deque<uint16_t>> max_queues_;//最值队列
    max_queues_.resize(SCOUT_OMP_THREAD_NUM_BACK);//给多个线程的最值队列 防反复申请内存 @TODO这里会导致伪共享吗;

    BranchmapStack.resize(branch_depth-1);
    for (int i = 0; i != branch_depth-1; ++i) 
    {
        const int width = 1 << (i+1);//分支定界窗口宽 
        Makebranchmap(submap,width,BranchmapStack[i],max_queues_);//直接开始构建
    }
}

//维护最大队列
void BranchMaps::Addmax_queueValue(const uint16_t value,std::deque<uint16_t>& max_queue) 
{
    while (!max_queue.empty() && value > max_queue.back()) 
    {
        max_queue.pop_back();//如果比前面的大就把前面的踢了,直到不能踢为止
    }
    max_queue.emplace_back(value);//这里就保证了队列的第一个一定是最大的
}

void BranchMaps::RemoveValue(const uint16_t value,std::deque<uint16_t>& max_queue) 
{
    if (value == max_queue.front()) 
    {
        //仅在是最大值时移除 carto的一种很巧妙的想法
        max_queue.pop_front();
    }
}

void BranchMaps::Makebranchmap(const submap_back& submap,const uint32_t window_length,std::vector<uint16_t>& branch_map,std::vector<std::deque<uint16_t>>& max_queues_)//回环时候的分支定界预计算
{
   // uint32_t branchmap_length = submap.length + window_length-1;
   // uint32_t branchmap_wide = submap.wide + window_length-1;
    branch_map.resize( submap.length* submap.wide ,unknow_value);

    #pragma omp parallel num_threads(SCOUT_OMP_THREAD_NUM_BACK) 
    {
        const uint32_t thread_num = omp_get_thread_num();
        auto& max_queue_ = max_queues_[thread_num];
        #pragma omp for schedule(static)
        for (int y = 0; y < submap.wide; ++y) 
        {//求每个窗口行最大值
            max_queue_.clear();
            Addmax_queueValue(submap.GetLocalFlatValue(Eigen::Vector2i(0,y)) ,max_queue_);//先填入该点下的实际得分 (0,0)
            for (int x = 0; ;) 
            {//这里窗口还没有完全进入地图,  仍然填入最大值
                branch_map[x + y * submap.length] = max_queue_.front();//放入基准点相应的最大值 

                ++x;
                if (x <  window_length && x < submap.length) 
                {
                    Addmax_queueValue(submap.GetLocalFlatValue(Eigen::Vector2i(x,y)) ,max_queue_);//先填入该点下的实际得分 (0,0)
                }
                else
                {
                    break;
                }
            //这里是窗口从起始点向右滑动
            }

            if (submap.length > window_length)
            {
                for (int x = window_length; x < submap.length; ++x) 
                {//这里窗口完全进入原始栅格图了
                    Addmax_queueValue(submap.GetLocalFlatValue(Eigen::Vector2i(x,y)) ,max_queue_);
                    RemoveValue(submap.GetLocalFlatValue(Eigen::Vector2i(x-window_length,y)) ,max_queue_);//尝试先移除基准点对应的值

                    branch_map[x + y * submap.length] = max_queue_.front();
                }
            }
        }
        //for结尾会自动同步

        
        #pragma omp for schedule(static)
        for (int x = 0; x < submap.length; ++x) 
        {//嗯从预计算网格的最左边开始
            max_queue_.clear();
            Addmax_queueValue(branch_map[x] ,max_queue_);//直接拿取基准点的最大值
            for (int y = 0; ;) 
            {//这里窗口还没有完全进入地图,  仍然填入最大值  向上扫描
                branch_map[x + y * submap.length] = max_queue_.front();//放入基准点相应的最大值 

                ++y;
                if (y <  window_length && y < submap.wide) 
                {
                    Addmax_queueValue(branch_map[x + y * submap.length] ,max_queue_);//先填入该点下的实际得分 (0,0)
                }
                else
                {
                    break;
                }
            //这里是窗口从起始点依次向上滑动
            }

            if (submap.wide > window_length)
            {
                for (int y = window_length; y < submap.wide; ++y) 
                {//这里窗口完全进入原始栅格图了
                    Addmax_queueValue(branch_map[x + y * submap.length] ,max_queue_);
                    RemoveValue(branch_map[x + (y - window_length) * submap.length],max_queue_);//尝试先移除基准点对应的值

                    branch_map[x + y * submap.length] = max_queue_.front();
                }
            }
        }
        //一共扫描了两次
    }

}


}//namespace