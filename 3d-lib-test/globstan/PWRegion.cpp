#include "PWRegion.h"

PWRegion::PWRegion(const Facet* facet):facet(facet)
{}
PWRegion::PWRegion(const Facet* facet, const Block_3* block):facet(facet), block(block)
{}
void PWRegion::add_merge_weakspot(Weakspot& weakspot)
{
    //std::cout << " index " << weakspot.index << "  " << weakspot_pt_idx[weakspot.index] << std::endl;
        if (weakspot_pt_idx[weakspot.index] == 0)
        {
            this->weakspot_v.push_back(weakspot);
            weakspot_pt_idx[weakspot.index] = 1;
        }
    //std::cout << " add merge weak spot size: " << weakspot_v.size() << std::endl;
}
void PWRegion::add_weakspot(Weakspot& weakspot)
{
        this->weakspot_v.push_back(weakspot);
}
void PWRegion::set_maximum_pts()
{
    this->weakspot_pt_idx.resize(10);
    std::fill(weakspot_pt_idx.begin(), weakspot_pt_idx.end(), 0);
}
void PWRegion::find_weak_points(const std::vector<Point_3>& uncovered_pts)
{
    //std::cout << " weak spot size: " << weakspot_v.size() << std::endl;
    for (std::vector<Weakspot>::iterator _weakspot_it = weakspot_v.begin(); _weakspot_it != weakspot_v.end(); ++_weakspot_it)
    {
            _weakspot_it->weak_point = uncovered_pts[_weakspot_it->index];
            //std::cout << "weak point " << _weakspot_it->weak_point << std::endl;
            this->weakspot_pt_v.push_back(_weakspot_it->weak_point);
    }
}
const std::vector<Weakspot>& PWRegion::getWeakspot_v() const
{
    return this->weakspot_v;
}
const std::vector<Point_3>& PWRegion::getWeakspot_pt_v() const
{
    return this->weakspot_pt_v;
}
std::vector<Weakspot>& PWRegion::getWeakspot_v()
{
    return this->weakspot_v;
}
std::vector<Point_3>& PWRegion::getWeakspot_pt_v()
{
    return this->weakspot_pt_v;
}
