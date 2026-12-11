#ifndef _SCOUT_VALUE_TABLES_HPP_
#define _SCOUT_VALUE_TABLES_HPP_
#include <memory>
#include "compute.hpp"
#include <vector>
namespace scout{
std::shared_ptr<std::vector<uint16_t>> make_odd_table(float change,const std::shared_ptr<std::vector<float>>& uint15tofloat_table);
std::shared_ptr<std::vector<float>> make_Uint15tofloat_table();
inline float Uint15Table_to_probability(uint16_t src,std::shared_ptr<std::vector<float>>& table)
{
    return (*table)[src];
}

}
#endif