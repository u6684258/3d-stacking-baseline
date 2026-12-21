
#ifndef BASIC_TYPES_H
#include "basic.h"
#endif

#ifndef BLOCK_3_H
#define BLOCK_3_H

#include <CGAL/aff_transformation_tags.h>
#include <CGAL/squared_distance_3.h>
#include <string>
#include <math.h>

#include "ComputeFacetArea.h"
#include "ComputeFacetNormalG.h"
#include "CreateObject.h"
#include "Pose.h"
#include "PropertyMap.h"

//TODO use CGAL::centroid() to compute the centroid of object.
typedef CGAL::Aff_transformation_3<Kernel> AffTransformation;

// OBJECT
class Block_3
{

private:
    Point_3 centroid;
    FacetDoublePM facet_maxr_m;
    FacetDoublePM facet_distance_map;
    SMeshLib::PropertyMap<const Facet*, const Facet*>  facet_opposite_map;
    // std::vector<const Facet *> facet_sorted_stability;
    void comp_facet_maxr_m(const Polyhedron &polyhedron);
    void comp_facet_maxr(const Facet* f, const Point_3& centroid, double& r_o);
    float stability_score(const Facet &facet);
    const Facet* most_stable_facet = NULL; //facet with the maxium raidus.
    std::list<const Facet*> reqspted_facet_l; //empty if the block can stand byitself on most_stable_facet.
    bool required_support;

public:
  Polyhedron P;
  int id;
  std::string model_name;
  int type; //type 1: box, type 2: cylinder
  const Pose p;

  Vector_3 transvec;
  EAffine rot_aff;

  double w, l, h; //box
  double tw, th, tl; //bottle
  double r; //cylinder
  const double mass; // actuall weight
  double mu;

  typedef SMeshLib::PropertyMap<const Facet*, Vector_3>
      FacetNormalPM;

  FacetDoublePM facet_area_map;
  FacetNormalPM facet_normal_map;

  std::vector<const Facet *> facet_sorted_area;
  std::vector<const Facet *> facet_sorted_h; //REVIEW: sorted by the facet's maximum_supporting_height. Used in Old Version before LCS1
  std::vector<const Facet *> facet_sorted;

  std::vector<Point_3> original_points;
  SMeshLib::PropertyMap<const Facet*, std::vector<const Facet*> > facet_neighbor_map, cyl_side_map;

  Block_3(double r, double h, const Pose &p, const double mass=1000, double mu=0.7);
//  Block_3(double w, double l, double h, const Pose &p, double density=1, double mu=0.7);
  Block_3(double w, double l, double h, double tw, double tl, double th, const Pose &p, const double mass=1000, double mu=0.7);
  Block_3(double w, double l, double h, const Pose &p, const double mass=1000, double mu=0.7);


  void comp_opposite_facets_map();
  void comp_neighbor_facets_map();
  void cyl_comp_neighbor_facets_map();
  const std::vector<const Facet*>* find_neighbors(const Facet* query_f);

  void reset();
  void rotate_directly(const EAffine &R);
//  void rotate(const Matrix &R);
  void aff_transformation(const Pose &p);
  void translate(const Vector_3 &translvec);

  // compute the magnititude of the orthgraphic projection of the centriod to
  // the facet.

  void computeFacetDistance(const Polyhedron &polyhedron,
                          FacetDoublePM *facet_distance_map) const;
  void computeFacetNormals(const Polyhedron &polyhedron,
                           FacetNormalPM *facetNormals);
  void computeFacetAreas(const Polyhedron &polyhedron, FacetDoublePM *facetAreas,
                         const FacetNormalPM &facetNormals);


  const Polyhedron* get_polyhedron() const { return &P; }

  double comp_volume();
  // TODO: use CGAL::barycenter() to compute the centroid.
  Point_3 comp_centroid() const;
  Point_3& comp_centroid();
  void print_points() const;
  void print_size() const;
  // vvvvvvvvvvvvvvvvvvv Accessors vvvvvvvvvvvvvvvvvvv
  const double& facet_maxr(const Facet* f) const;
  Vector_3& facet_normal(const Facet* f);
  const Vector_3& facet_normal(const Facet* f) const;
  inline const double& block_wight() const {return this->mass;}
  const Facet *find_high_flat_facet(); // TODO: Improve. Erroreous when the facet is not flat;
  const Facet* find_low_flat_facet();
  const Facet* find_opposite_facet(const Facet* f) const;
  const double& centroid_facet_distance(const Facet* f) const;
  inline const Facet*  get_most_stable_facet() const {
      if (!required_support)
        return this->facet_sorted.front();
    else
        return most_stable_facet;
  } //facet with the maxium raidus.
//^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
  inline void set_most_stable_facet(const Facet*& f){this->most_stable_facet = f;}
  inline void set_reqspted_facet_l(std::list<const Facet*>& _reqspted_facet_l){std::copy(_reqspted_facet_l.begin(), _reqspted_facet_l.end(), std::back_inserter(this->reqspted_facet_l));}
  inline const std::list<const Facet*>& get_reqspted_facet_l() const {return this->reqspted_facet_l;} //empty if the block can stand byitself on most_stable_facet.
  inline const bool is_required_support() const {return this->required_support;}
  inline void mark_required_support(bool is_required_support){ this->required_support = is_required_support;}
  template <typename ValueMap> struct FacetPropertyComparatorDs {
    // FacetAreaPM* facet_area_map_pt;
    ValueMap *map_pt;
    FacetPropertyComparatorDs(ValueMap *map_pt) : map_pt(map_pt) {}
    bool operator()(const Polyhedron::Facet *facet1,
                    const Polyhedron::Facet *facet2) {
      // facet_area_map_pt->value(facet1);
      return map_pt->value(facet1) > map_pt->value(facet2);
    }
  };

  template <typename ValueMap> struct FacetPropertyComparatorAs {
    // FacetAreaPM* facet_area_map_pt;
    ValueMap *map_pt;
    FacetPropertyComparatorAs(ValueMap *map_pt) : map_pt(map_pt) {}
    bool operator()(const Polyhedron::Facet *facet1,
                    const Polyhedron::Facet *facet2) {
      // facet_area_map_pt->value(facet1);
      return map_pt->value(facet1) < map_pt->value(facet2);
    }
  };

  private:
      void init();
};

typedef  std::list<Block_3 *>::const_iterator BlockListConstItr;
typedef  std::list<Block_3 *>::iterator BlockListItr;

#endif
