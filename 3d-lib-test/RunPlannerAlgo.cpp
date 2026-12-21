#include "RunStackingPlanner.h"

void RunStackingPlanner::run(std::vector<Block_3*>& block_vo, Vector_3& ground_normal, Point_3& table_position, const double& tilt_angle)
{
    clock_t start = clock();

    StackingPlanner sp(block_vo, ground_normal, table_position, tilt_angle, &this->best_placement_l, 10);
    clock_t end = clock();
    time_consumption = ((double)(end - start))/CLOCKS_PER_SEC;
    solution_found = sp.sol;
// /    placed_blocks = sp.placed_blocks;
//    best_placement_l = sp.best_placement_l;
}
void RunStackingPlanner::lock_placement()
{this->lock=true;
}
