#ifndef STACKINGPLANNER_H
#define STACKINGPLANNER_H
#ifndef BASIC_TYPES_H
#include "../basic.h"
#endif

#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Bbox_3.h>
#include <iostream>
#include <string>
#include <list>
#include <vector>
#include <queue>
#include <cmath>
#include <algorithm>
#include <ctime>
#include <CGAL/IO/Geomview_stream.h>
#include <CGAL/IO/Polyhedron_geomview_ostream.h>

#include "../Block_3.h"
#include "../GeoUtil.h"
#include "../Pose.h"

#include "../globstan/GlobalStabilityS.h"
#include "../globstan/Weakspot.h"
#include "../globstan/PWRegion.h"

#include "../CP/StabilityAnalysis.h"
#include "../CP/FGraph.h"
#include "../CP/FPair.h"

#include "../CP/SGraph.h" //supporting graph. use to replace FGraph.h
#include "../IO/Visual.h"
#include "../IO/GeoIO.h"
#include "StateCache.h"

class StackingPlanner
{
public:
typedef CGAL::Geomview_stream GVS;
typedef  Polyhedron::Halfedge_const_handle HalfedgeConstHandle;
typedef CGAL::Bbox_3 Bbox_3;
typedef  std::vector<Block_3 *>::const_iterator BlockVecsItr;
typedef  std::vector<Block_3 *>::const_iterator BlockVecsConstItr;
typedef  std::vector<Facet *>::const_iterator FacetVecItr;
typedef  std::vector<const Facet *>::const_iterator ConstFacetVecItr;
typedef  std::list<Facet *>::const_iterator FacetListItr;
typedef  std::list<const Facet *>::const_iterator ConstFacetListItr;


typedef  SMeshLib::PropertyMap<const Block_3*, double> BlockDoublePM;
typedef  SMeshLib::PropertyMap<const Facet*, Block_3*> FacetBlockPM;
typedef  SMeshLib::PropertyMap<const Facet*, std::vector<Point_3> > FacetPointVecPM;
typedef  SMeshLib::PropertyMap<const Facet*, PWRegion> FacetPWRPM;
typedef  SMeshLib::PropertyMap<const Block_3*, bool> BlockBooleanPM;

typedef FacetPointVecPM::MapType::const_iterator FacetPointVecPMItr;
typedef FacetPWRPM::MapType::iterator FacetPWRPMItr;

FacetPointVecPM facet_uncovered_points_map;
BlockDoublePM block_mta_map;
FacetBlockPM facet_block_map;
BlockBooleanPM frozen_block_map;

std::vector<Block_3 *>* block_vec_ptr;

std::vector<double>  possible_orientation_vec;

GEOUTIL::SamplePointFromFacet sample_point_func;
GEOUTIL::ComputeQFromTwoVectors computeQ_func;

bool sol;
double tilt_angle;
//std::vector<double*> tilt_settings; //risky. double array cannot be destroyed if out of scope.
std::vector<std::vector<double> > tilt_settings;
int num_of_sampled_points;
int max_friction;
double maximum_support_force;

Block_3* last_conflict;
Block_3* dummy_block_ptr;
Block_3* ground_ptr;
Block_3* tray_ptr;
FGraph* g_ptr;
SGraph* sg_ptr;
std::list<Block_3*> placed_blocks;



private:
    std::list<ContactInfoPtr> contact_info_list;
struct Result
{
    bool sol_found;
    bool saboteur_found;
    bool self_unstable_backtrack;
    Block_3* self_unstable_object;
    PWRegion pwr;//bottom pwr.
    std::list<PWRegion> pwr_l;
    const StateCache* state;
    Result(bool sol_found, bool saboteur_found=false, bool self_unstable_backtrack=false):sol_found(sol_found), saboteur_found(saboteur_found), self_unstable_backtrack(self_unstable_backtrack){}

    Result(bool sol_found, bool saboteur_found, const std::list<PWRegion> pwr_l):sol_found(sol_found), saboteur_found(saboteur_found), pwr_l(pwr_l)
    {
        pwr = pwr_l.front();
        self_unstable_backtrack = false;
    }
    Result(bool sol_found, bool saboteur_found, const std::list<PWRegion> pwr_l, const StateCache* state):sol_found(sol_found), saboteur_found(saboteur_found), pwr_l(pwr_l), state(state)
    {
        pwr = pwr_l.front();
        self_unstable_backtrack = false;
    }
    inline void cache_state(const StateCache* _cached_state)
    {
        this->state = _cached_state;
    }
    inline void setSelfUnstableObject(Block_3* obj){
        self_unstable_object = obj;
    }
    ~Result()
    {
        delete state;
    }

};

const Result* sol_not_found;
const Result* sol_found;
Result* sol_self_untable_not_found;
void possible_placements(const std::list<const Facet *> &required_supported_faces, const std::list<const Facet *> &supporting_faces, std::list<FPair>& pp_out);
void create_contact(const Facet* spted_f, const Facet* spting_f, std::vector<Point_3>& manifold, bool is_side_contact=false);
bool create_contact(FPair& spted_f_pair, FPair& spting_f_pair);
bool remove_contact(FPair& spted_f_pair, FPair& spting_f_pair);

bool place_next_block(std::list<Block_3*>& awblocks,
                      const std::list<const Facet *> &required_supported_faces,
                      const std::list<const Facet *> &supporting_faces);
int is_stable_pts(std::list<const Facet*>& test_support_f_list,  std::list<PWRegion>& pwr_lo);
void create_dummy_block();
void initialize_tilt_settings();
bool is_feasible_geometry(const Block_3 *awb);

//used by stacking planner 3.
bool adjust(std::list<PWRegion>& pwr_l);
void sort_pwr_list(std::list<PWRegion>& pwr_l);
const Result* place_next_block_result(std::list<Block_3*>& awblocks,
                      const std::list<const Facet *> &required_supported_faces,
                      const std::list<const Facet *> &supporting_faces);

struct mmh_comparator
{
    public:
            const BlockDoublePM* mmh_map;
            bool descending;
            mmh_comparator(const BlockDoublePM* mmh_map, const bool& descending = true) : mmh_map(mmh_map), descending(descending)
            {
            }
            bool operator() (const Block_3* b1, const Block_3* b2)
            {
                    if (descending)
                            return mmh_map->value(b1) > mmh_map->value(b2); //TODO: remove addressing sign;
                    else
                            return mmh_map->value(b1) <= mmh_map->value(b2);
            }
};

inline void rotate_surface_list(std::list<ContactInfoPtr> &contact_info_list,
                         double yaw, double pitch, double roll,
                         std::list<ContactInfoPtr> &return_list) {

        Matrix mat = GEOUTIL::getRotMat(yaw, pitch, roll);
        for (std::list<ContactInfoPtr>::iterator it = contact_info_list.begin();
             it != contact_info_list.end(); ++it) {
                return_list.push_back(rotate_surface(*it, mat));
        }

        return;
}

inline ContactInfoPtr rotate_surface(ContactInfoPtr cinfo, Matrix &rot_mat)
{
        std::vector<Point_3> manifold = cinfo->manifold;
        std::vector<Vector_3> b1vecs = cinfo->b1vecs; //TODO: it already copies the vector. so do not copy again in the following part.
        std::vector<Vector_3> b2vecs = cinfo->b2vecs;
        std::vector<Vector_3> b1vecs_copy, b2vecs_copy;
        std::vector<Point_3> manifold_copy;

        // ContactInfoPtr r_cinfo = ContactInfoPtr(new ContactInfo(cinfo->awb,
        // cinfo->b2));
        ContactInfoPtr r_cinfo = new ContactInfo(cinfo->b1, cinfo->b2, cinfo->is_side_contact);
        //recoard facet information for dummy support.
        if (cinfo->f1 != NULL)
                r_cinfo->f1 = cinfo->f1;
        AffTransformation affine_mat(rot_mat(0, 0), rot_mat(0, 1), rot_mat(0, 2), 0,
                                     rot_mat(1, 0), rot_mat(1, 1), rot_mat(1, 2), 0,
                                     rot_mat(2, 0), rot_mat(2, 1), rot_mat(2, 2),
                                     0);

        std::transform(
                b1vecs.begin(), b1vecs.end(),
                std::back_insert_iterator<std::vector<Vector_3> >(b1vecs_copy),
                affine_mat);
        std::transform(
                b2vecs.begin(), b2vecs.end(),
                std::back_insert_iterator<std::vector<Vector_3> >(b2vecs_copy),
                affine_mat);
        std::transform(
                manifold.begin(), manifold.end(),
                std::back_insert_iterator<std::vector<Point_3> >(manifold_copy),
                affine_mat);

        r_cinfo->b1_centroid = affine_mat.transform(cinfo->b1_centroid);
        r_cinfo->b2_centroid = affine_mat.transform(cinfo->b2_centroid);

        r_cinfo->b1vecs = b1vecs_copy;
        r_cinfo->b2vecs = b2vecs_copy;
        r_cinfo->manifold = manifold_copy;

        //vvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvv ==========//
        /*
           std::cout << " b2_id before " << cinfo->b2->id << std::endl;
           std::cout << " b2_id after " << r_cinfo->b2->id << std::endl;
         */
        /*
           std::cout << " awb centroid: " << awbvecs[0] << std::endl;
           std::cout << " b2 centroid: " << b2vecs[0] << std::endl;
           std::cout << " awb normal: " << awbvecs[1] << std::endl;
           std::cout << " b2 normal: " << b2vecs[1] << std::endl;
           std::cout << " awb normal after rotation: " << awbvecs_copy[1] << std::endl;
           std::cout << " b2 normal after rotation: " << b2vecs_copy[1] << std::endl;
         */

        // Debug Zone End =======//

        return r_cinfo;
}

inline bool is_intersecting(const Polyhedron *P1, const Polyhedron *P2) {

        GEOUTIL::ComputeBBox compute_box;
        Bbox_3 _box1 = compute_box(P1);
        Bbox_3 _box2 = compute_box(P2);
        return CGAL::do_overlap(_box1, _box2);
}


public:
    struct Placement
    {
        EAffine rot_aff;
        Vector_3 transvec;
        Block_3* block;
        Placement(Block_3* block):block(block){
            this->rot_aff = block->rot_aff;
            this->transvec = block->transvec;
        }
        Placement(Block_3* block, Vector_3 v, EAffine affine):block(block), transvec(v), rot_aff(affine){

        }
    };
    std::list<Placement>* best_placement_l;
    clock_t start;
    double time_limit;
//    StackingPlanner(std::vector<Block_3 *>&block_vec, Vector_3& ground_normal, double tilt_angle);
    StackingPlanner(std::vector<Block_3 *>&block_vec,
                                     Vector_3& ground_normal, Point_3& table_position, double tilt_angle,     std::list<Placement>* best_placement_l, double time_limit);

};

#endif
