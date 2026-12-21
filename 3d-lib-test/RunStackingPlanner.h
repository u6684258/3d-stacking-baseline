#ifndef RUN_STACKING_PLANNER_H
#define RUN_STACKING_PLANNER_H
#include <ctime>
#include <boost/shared_ptr.hpp>
#include "basic.h"
#include "Block_3.h"
#include "Pose.h"
#include "NewStacker/StackingPlanner.h"

class RunStackingPlanner{
public:
    bool solution_found;
    double time_consumption;
    std::list<StackingPlanner::Placement> best_placement_l;
    bool lock;

    RunStackingPlanner(){
        this->solution_found = false;
        time_consumption = 1e10;
        lock = false;
    }
    void run(std::vector<Block_3*>& block_v, Vector_3& ground_normal, Point_3& table_position, const double& tilt_angle);
    void lock_placement();
};
#endif
