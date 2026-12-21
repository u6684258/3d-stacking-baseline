#include "BlockOrder.h"
namespace STANA{
void order_by_pair_wise_support(std::list<Block_3*>& block_l)
{
    Partial_Support_Comparator partial_support_comparator;
    block_l.sort(partial_support_comparator);
}
void order_by_pair_wise_support_new(std::list<Block_3*>& block_l)
{

}
}
