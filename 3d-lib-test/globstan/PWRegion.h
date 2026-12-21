#ifndef PWREGION_H
#define PWREGION_H

#ifndef WEAKSPOT_H
#include "Weakspot.h"
#endif
#ifndef BLOCK_3_H
#include "../Block_3.h"
#endif
class PWRegion //potential weak region
{
private:
    std::vector<Weakspot> weakspot_v;
    std::vector<Point_3> weakspot_pt_v;
    std::vector<int> weakspot_pt_idx;
public:
    const Facet* facet;
    const Block_3* block;
    PWRegion(){}
    PWRegion(const Facet* facet);
    PWRegion(const Facet* facet, const Block_3* block);
    void set_maximum_pts();
    void add_weakspot(Weakspot& weakspot);
    void add_merge_weakspot(Weakspot& weakspot);
    void find_weak_points(const std::vector<Point_3>& uncovered_pts);
    const std::vector<Weakspot>& getWeakspot_v() const ;
    const std::vector<Point_3>& getWeakspot_pt_v() const;
     std::vector<Weakspot>& getWeakspot_v() ;
     std::vector<Point_3>& getWeakspot_pt_v();

};
#endif
