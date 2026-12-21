#ifndef STABILITY_ANALYSIS_H
#define STABILITY_ANALYSIS_H

#ifndef CP_BASIC_TYPES_H
#include "cp_basic.h"
#endif

namespace STANA
{
typedef  SMeshLib::PropertyMap<const Facet*, Block_3*> FacetBlockPM;

struct facet_comparator
{
public:
        const FacetDoublePM* f_h_map;
        bool descending;
        facet_comparator(const FacetDoublePM* f_h_map, const bool& descending = true) : f_h_map(f_h_map), descending(descending)
        {
        }
        bool operator() (const Facet *f1, const Facet *f2)
        {
                if (descending)
                        return f_h_map->value(&*f1) > f_h_map->value(&*f2);
                else
                        return f_h_map->value(&*f2) <= f_h_map->value(&*f1);
        }
};
// Computer the raidus of the disk given a specific angle.
inline double comp_radius_by_angle(const double& topple_angle, const double& c_op){
    return c_op * tan(topple_angle);
}

inline double comp_maximum_topple_angle_facet(const Facet* f, Point_3& centroid)
{

    Point_3 cop = f->plane().projection(centroid);
    HalfEdgeConstCirculator _begin = f->facet_begin();
	HalfEdgeConstCirculator _end = _begin;
    Point_3 begin_pt = (_begin->vertex())->point();
    Point_3 current_pt = begin_pt;
    double min_distance = 999999;
    ++_begin;
	CGAL_For_all(_begin, _end)
	{
        Point_3 pt = _begin->vertex()->point();
        Segment_3 seg(current_pt, pt);
        //calculate distance
        double _distance = CGAL::squared_distance(seg, cop);
        if (min_distance > _distance)
        {
            min_distance = _distance;
        }
        current_pt = pt;
	}
    Segment_3 seg(current_pt, begin_pt);

    double _distance = CGAL::squared_distance(seg, cop);
    if (min_distance > _distance)
    {
        min_distance = _distance;
    }

    double cop_d = CGAL::squared_distance(centroid, cop);
    //std::cout << " cop_d " << cop_d << " min distance " << min_distance << " atan: " <<  atan(min_distance/cop_d) << std::endl;
    return atan(sqrt(min_distance/cop_d));


}

inline double comp_maximum_radius_facet(const Facet* f, const Point_3& centroid)
{
    Point_3 cop = f->plane().projection(centroid);
    HalfEdgeConstCirculator _begin = f->facet_begin();
    HalfEdgeConstCirculator _end = _begin;
    Point_3 begin_pt = (_begin->vertex())->point();
    Point_3 current_pt = begin_pt;
    double min_distance = 1e6;
    ++_begin;
    CGAL_For_all(_begin, _end)
    {
        Point_3 pt = _begin->vertex()->point();
        Segment_3 seg(current_pt, pt);
        //calculate distance
        double _distance = CGAL::squared_distance(seg, cop);
        if (min_distance > _distance)
        {
            min_distance = _distance;
        }
        current_pt = pt;
    }
    Segment_3 seg(current_pt, begin_pt);

    double _distance = CGAL::squared_distance(seg, cop);
    if (min_distance > _distance)
    {
        min_distance = _distance;
    }

    return min_distance;
}

// find blocks that cannot stand by themself
inline void find_unstable_blocks(std::list<Block_3*>& block_l, const double& tilt_angle)
{
    for (std::list<Block_3*>::iterator bit = block_l.begin(); bit != block_l.end(); ++bit){

        const Facet* f = (*bit)->facet_sorted.front(); //cannot use get most stable, at this time, unstable objects have not been set yet.
        Point_3& centroid = (*bit)->comp_centroid();
        double cop_d = (*bit)->centroid_facet_distance(f);
        double r = comp_radius_by_angle(tilt_angle, cop_d);
        //std::cout << "Point cop " << cop << "cop_d " << cop_d << " r " << r << std::endl;

        const double& maxr = (*bit)->facet_maxr(f);
        //std::cout << "maxr " << (*bit)->model_name << " " << maxr << std::endl;
        if (maxr < r){
            std::list<const Facet*> reqspted_f_l;
            const Facet* reqspted_f = NULL;
            int min_spted_num_facets = 1e2;
            (*bit)->mark_required_support(true);
            for (std::vector<const Facet*>::iterator fit =(*bit)->facet_sorted.begin(); fit !=(*bit)->facet_sorted.end(); ++fit){
                std::list<const Facet*> _reqspted_facet_l;
                const Facet* f = *fit;
                HalfEdgeConstCirculator _begin = f->facet_begin();
                HalfEdgeConstCirculator _end = _begin;
                Point_3 begin_pt = (_begin->vertex())->point();
                Point_3 current_pt = begin_pt;
                ++_begin;
                HalfEdgeConstCirculator _mark;
                int cylinder_side_counter = 0;
                Point_3 cop = f->plane().projection(centroid);
                CGAL_For_all(_begin, _end)
                {
                    Point_3 pt = _begin->vertex()->point();
                    Segment_3 seg(current_pt, pt);
                    //calculate distance
                    double _distance = sqrt(CGAL::squared_distance(seg, cop));

                    if (r > _distance){
                        if ((*bit)->type == 1)
                            _reqspted_facet_l.push_back(&*(_begin->opposite()->facet()));
                        if ((*bit)->type == 2){
                            cylinder_side_counter ++;
                       }
                    }
                    current_pt = pt;
                    _mark = _begin;
                }
                Segment_3 seg(current_pt, begin_pt);

                double _distance = sqrt(CGAL::squared_distance(seg, cop));
                if (r > _distance){
                    if ((*bit)->type == 1)
                        _reqspted_facet_l.push_back(&*(_mark->opposite()->facet()));
                    else if ((*bit)->type == 2){
                        cylinder_side_counter ++;
                    }
                }
                int _size;
                if  ((*bit)->type == 1)
                    _size = _reqspted_facet_l.size();
                else
                    _size = cylinder_side_counter;

                if (min_spted_num_facets > _size){
                    if ((*bit)->type == 1)
                        std::copy(_reqspted_facet_l.begin(), _reqspted_facet_l.end(), std::back_inserter(reqspted_f_l));
                    reqspted_f = f;
                    min_spted_num_facets = _size;
                }

            }

            if ((*bit)->type == 2)
            {    std::copy((*bit)->cyl_side_map.value(reqspted_f).begin(), (*bit)->cyl_side_map.value(reqspted_f).end(),    std::back_inserter(reqspted_f_l));

            }
//                std::cout << "unstable obj found " << (*bit)->type << std::endl;
//                std::cout << "reqspted f l size " << reqspted_f_l.size() << std::endl;
//                std::cout << "found facet " << reqspted_f->plane() << std::endl;
                (*bit)->set_reqspted_facet_l(reqspted_f_l);
                (*bit)->set_most_stable_facet(reqspted_f);
//                std::cout << "most stable facet " << (*bit)->get_most_stable_facet()->plane() << std::endl;
        }
        else
            (*bit)->mark_required_support(false);
    }
}

inline double sort_facet_maximum_radius(Block_3* block){
    FacetDoublePM facet_mta_map;
    facet_comparator f_comparator_func(&facet_mta_map);

    FacetConstIterator _begin = (block->P).facets_begin();
    FacetConstIterator _end = (block->P).facets_end();
    Point_3 centroid = block->comp_centroid();
    double maximum_radius = -9999;
    CGAL_For_all(_begin, _end)
    {
        double _maxium_radius_facet = STANA::comp_maximum_radius_facet(&(*_begin), centroid);
        if (block->type == 2 && _maxium_radius_facet > block->r)
            _maxium_radius_facet = block->r;

        if (_maxium_radius_facet > maximum_radius)
        {
            maximum_radius = _maxium_radius_facet;
        }
        facet_mta_map.setValue(&*_begin, _maxium_radius_facet);
    }
    std::sort((block->facet_sorted).begin(), (block->facet_sorted).end(), f_comparator_func);
    return maximum_radius;
}


//facet_block_mo: store mappings between facets and their block. This could be decoupled from this function. By doing so takes an extra n^2 time to go through all blocks and their facets again.
inline double sort_facet_topple_angle(Block_3* block, FacetBlockPM* facet_block_mo)
{
    FacetDoublePM facet_mta_map;
    facet_comparator f_comparator_func(&facet_mta_map);

    FacetConstIterator _begin = (block->P).facets_begin();
    FacetConstIterator _end = (block->P).facets_end();
    Point_3 centroid = block->comp_centroid();
    double maximum_topple_angle = -9999;
//    std::cout << "block : " << block->model_name << std::endl;
    CGAL_For_all(_begin, _end){
        double _maxium_topple_angle_facet = STANA::comp_maximum_topple_angle_facet(&(*_begin), centroid);
        if (_maxium_topple_angle_facet > maximum_topple_angle)
        {
            maximum_topple_angle = _maxium_topple_angle_facet;
        }
        facet_mta_map.setValue(&*_begin, _maxium_topple_angle_facet);


//        std::cout << "facet " << _begin->plane() << std::endl;
        facet_block_mo->setValue(&*_begin, block);
    }
    std::sort((block->facet_sorted).begin(), (block->facet_sorted).end(), f_comparator_func);
    return maximum_topple_angle;
}

inline double comp_maximum_topple_angle_block(Block_3* block, const Facet*& f_out)
{

    FacetConstIterator _begin = (block->P).facets_begin();
    FacetConstIterator _end = (block->P).facets_end();
    Point_3 centroid = block->comp_centroid();
    double maximum_topple_angle = -9999;


    CGAL_For_all(_begin, _end)
    {
        double _maxium_topple_angle_facet = STANA::comp_maximum_topple_angle_facet(&(*_begin), centroid);
        if (_maxium_topple_angle_facet > maximum_topple_angle)
        {
            maximum_topple_angle = _maxium_topple_angle_facet;
            f_out = &*_begin;
        }
    }


    return maximum_topple_angle;
}




// find maximum height of the structure under the rotations.
inline double maximum_centroid_height(const Facet* f, Vector_3& supporting_normal, double initial_height, double maximum_height, double tilt_angle)
{
    double tilt_angle_x = tilt_angle;
    double tilt_angle_y = tilt_angle;

    double d0[] = {tilt_angle_y, 0};
    double d1[] = {0, tilt_angle_x};
    double d2[] = {0, -tilt_angle_x};
    double d3[] = {-tilt_angle_y, 0};
    std::vector<double*> tilt_settings;
    tilt_settings.push_back(d0);
    tilt_settings.push_back(d1);
    tilt_settings.push_back(d2);
    tilt_settings.push_back(d3);

    //double d4[] = {tilt_angle_y, tilt_angle_x};
    //double d5[] = {-tilt_angle_y, -tilt_angle_x};
    //double *tilt_settings[] = {d0, d1, d2, d3, d4, d5};

    bool result = false;
    double current_height = initial_height;
    double last_height;
    double last_doable_height = initial_height, last_undoable_height = maximum_height;

    do
    {
        last_height = current_height;
        Vector_3 centroid_vec_diff = supporting_normal * current_height;
        // std::cout << centroid_vec_diff << std::endl;
        Polygon_with_holes_2_EE poly;

        result = GEOUTIL::comp_critical_area(f, centroid_vec_diff, tilt_settings,poly);
        if (result)
        {
            last_doable_height = current_height;
            current_height = (current_height + last_undoable_height)/2;
        }
        else
        {
            last_undoable_height = current_height;
            current_height = (last_doable_height + current_height)/2;
        }
        //std::cout << "result :" << result << "current height " << current_height << " last height " << last_height << std::endl;
    } while(std::fabs(current_height - last_height) > 1);
    return current_height;

}
};

#endif
