#include "Block_3.h"


Block_3::Block_3(double w, double l, double h, double tw, double tl, double th, const Pose& p, double mass, double mu): w(w), l(l), h(h), tw(tw), tl(l), th(th), p(p), mass(mass), mu(mu)
{
    P = CreateObject::CrBottle(w, l, h, tw, tl, th);
    type = 1;
    init();
}
Block_3::Block_3(double r, double h, const Pose &p, double mass, double mu): r(r), h(h), p(p), mass(mass), mu(mu)
{
    //Approximate cylinder as polyhedron;
    this->w = r * 2;
    this->l = this->w;
    P = CreateObject::CrCylinder(r,h);
    this->transvec = ZERO_TRANSL; // indicates the change
    this->rot_aff = ZERO_AFF;
    type = 2;
    computeFacetNormals(P, &facet_normal_map);
    computeFacetDistance(P, &facet_distance_map);
    // compute the area of each face
    computeFacetAreas(P, &facet_area_map, facet_normal_map);
    // compute stability score
    comp_facet_maxr_m(P);

    typedef FacetDoublePM::MapType::const_iterator it_type;
    //TODO use std::copy instead.
    for (it_type iterator = facet_area_map.begin();
         iterator != facet_area_map.end(); iterator++)
    {
      facet_sorted_area.push_back(iterator->first);
     // facet_sorted_stability.push_back(iterator->first);
      facet_sorted_h.push_back(iterator->first);
      facet_sorted.push_back(iterator->first);
    }

    //for cylinder comp_opposite_facets_map has to been done before comp_neighbor_facets_map
    comp_opposite_facets_map();
    cyl_comp_neighbor_facets_map();

    FacetPropertyComparatorAs<FacetDoublePM> compare_stability(
        &facet_maxr_m);
    // std::sort(facet_sorted_stability.begin(), facet_sorted_stability.end(), compare_stability);

    aff_transformation(p);

    Polyhedron::Point_iterator _begin = P.points_begin();
    Polyhedron::Point_iterator _end = P.points_end();
    CGAL_For_all(_begin, _end) //TODO: this copy process could be optimized.
    {
      original_points.push_back(*_begin);
    }

}

Block_3::Block_3(double w, double l, double h, const Pose &p, double mass, double mu) : w(w), l(l), h(h), p(p), mass(mass), mu(mu)
{
  // std::cout << "initialize block w " << w << " l " << l << " h " << h << std::endl;
   // CGAL::set_pretty_mode(std::cout);
   // create a block based on the dimensions.
   type = 1;
   P = CreateObject::CrBlock(w, l, h);
   init();
 }
const Facet* Block_3::find_high_flat_facet()
{
   Polyhedron::Facet_const_iterator _begin = P.facets_begin();
   Polyhedron::Facet_const_iterator _end = P.facets_end();
   const Facet *facet;
   double max_value = -999999999;
   double _value = max_value;
   CGAL_For_all(_begin, _end) {

     Vector_3 normal = facet_normal_map.value(&*_begin);
     // std::cout << "Block_3: find_high_flat_facet: " << normal  << std::endl;
     if (fabs(normal[2]) > 0.5) {
       const Plane_3 &plane = _begin->plane();
       _value = -plane.d() / plane.c();
       if (_value > max_value) {
         max_value = _value;
         facet = &(*_begin);
         // std::cout << "  facet normal : " << normal << std::endl;
       }
     }
   }
   return facet;
 }
 void Block_3::comp_opposite_facets_map()
 {
   	for (std::vector<const Facet*>::iterator f1_it = facet_sorted.begin(); f1_it != facet_sorted.end(); ++f1_it)
   	{
         for (std::vector<const Facet*>::iterator f2_it = f1_it; f2_it != facet_sorted.end(); ++f2_it)
         {
             if (*f1_it == *f2_it)
                 continue;
             if (fabs(facet_normal_map.value(*f1_it) * ( - facet_normal_map.value(*f2_it))) >= 0.9) //REVIEW: should change to: find the one with the reverse direction.
             {
                 facet_opposite_map.setValue(*f1_it, *f2_it);
                 facet_opposite_map.setValue(*f2_it, *f1_it);
                 break;
             }
         }
   	}

}
void Block_3::cyl_comp_neighbor_facets_map()
{
    //assertion: opposite facets have been computed.
    Polyhedron::Facet_const_iterator _begin = P.facets_begin();
    Polyhedron::Facet_const_iterator _end = P.facets_end();

    for (std::vector<const Facet*>::iterator _fit = facet_sorted.begin(); _fit != facet_sorted.end(); ++_fit)
    {
        const Facet* _facet = *_fit;
        std::vector<const Facet*> _facet_v;
        std::vector<const Facet*> _facet_side_v;
        for (std::vector<const Facet*>::iterator __fit = facet_sorted.begin(); __fit != facet_sorted.end(); ++__fit)
        {

            const Facet* _opposite_facet = find_opposite_facet(_facet);
            if (*__fit == _facet || *__fit == _opposite_facet)
                continue;
            _facet_v.push_back(*__fit);
            // std::cout << "facet normal " <<  facet_normal(_facet) << " next facet " << std::endl;
             //NOTE: quick dirty fix.
            if ( fabs((fabs(facet_normal(_facet)[2]) - 1)) > .5 && fabs((fabs(facet_normal(*__fit)[2]) - 1)) > .5){
                _facet_side_v.push_back(*__fit);
            }
        }
        //std::cout << "number of neighbor facets " << _facet_v.size() << std::endl;
        facet_neighbor_map.setValue(_facet, _facet_v);
        //std::cout << "faect side " << _facet->plane() << "_facet_side_v " << _facet_side_v.size() << std::endl;
        cyl_side_map.setValue(_facet, _facet_side_v);
    }
}

void Block_3::comp_neighbor_facets_map()
{
    Polyhedron::Facet_const_iterator _begin = P.facets_begin();
    Polyhedron::Facet_const_iterator _end = P.facets_end();
    CGAL_For_all(_begin, _end)
    {
        Polyhedron::Facet::Halfedge_around_facet_const_circulator _half_edge_begin = _begin->facet_begin();
        Polyhedron::Facet::Halfedge_around_facet_const_circulator _half_edge_end = _half_edge_begin;
        std::vector<const Facet*> _facet_vec;
        CGAL_For_all(_half_edge_begin, _half_edge_end)
        {
           Polyhedron::Halfedge_const_handle _neighbor_half_edge = _half_edge_begin->opposite();
           Polyhedron::Facet_const_handle _facet_handle = _neighbor_half_edge->facet();
          _facet_vec.push_back(&(*_facet_handle));
        }
      facet_neighbor_map.setValue(&(*_begin), _facet_vec);
    }
 }
 const Facet* Block_3::find_low_flat_facet() {
     Polyhedron::Facet_const_iterator _begin = P.facets_begin();
     Polyhedron::Facet_const_iterator _end = P.facets_end();
     const Facet *facet;
      float min_value = 1e10;
      float _value = min_value;
     CGAL_For_all(_begin, _end) {

       Vector_3 normal = facet_normal_map.value(&*_begin);
       if (fabs(normal[2]) > 0.5) {
         const Plane_3 &plane = _begin->plane();
         _value = -plane.d() / plane.c();
         if (_value < min_value) {
           min_value = _value;
           facet = &(*_begin);
         }
       }
     }
     return facet;
   }
 void Block_3::reset() {

       std::copy(original_points.begin(), original_points.end(), P.points_begin());
       // std::copy(original_points.begin(), original_points.end(),
       // std::back_inserter(P.))

       std::transform(P.facets_begin(), P.facets_end(), P.planes_begin(),
                      Plane_equation());

       computeFacetNormals(P, &facet_normal_map);

       this->transvec = ZERO_TRANSL;
       this->rot_aff =  ZERO_AFF;
      // this->transvec = Vector_3(0, 0, 0); // indicates the change

      // this->rot_mat << 1, 0, 0, 0, 1, 0, 0, 0, 1;

     }
 void Block_3::rotate_directly(const EAffine &R)
 {
         this->rot_aff = R;
         Matrix _R = R.matrix();
         AffTransformation affine_mat(_R(0, 0), _R(0, 1), _R(0, 2), _R(0,3), _R(1, 0), _R(1, 1),
                                      _R(1, 2), _R(1,3), _R(2, 0), _R(2, 1), _R(2, 2), _R(2,3));

         std::transform(P.points_begin(), P.points_end(), P.points_begin(),
                        affine_mat);

         std::transform(P.facets_begin(), P.facets_end(), P.planes_begin(),
                        Plane_equation());

         computeFacetNormals(P, &facet_normal_map);
 }
 /*
 void Block_3::rotate(const Matrix &R) { //TODO: maybe problematic
  this->rot_mat = R;
  AffTransformation affine_mat_0(1, 0, 0, -p.x, 0, 1, 0, -p.y, 0, 0, 1, -p.z);
  std::transform(P.points_begin(), P.points_end(), P.points_begin(),
                 affine_mat_0);
  AffTransformation affine_mat(R(0, 0), R(0, 1), R(0, 2), 0, R(1, 0), R(1, 1),
                               R(1, 2), 0, R(2, 0), R(2, 1), R(2, 2), 0);
  std::transform(P.points_begin(), P.points_end(), P.points_begin(),
                 affine_mat);

  AffTransformation affine_mat_1(1, 0, 0, p.x, 0, 1, 0, p.y, 0, 0, 1, p.z);

  std::transform(P.points_begin(), P.points_end(), P.points_begin(),
                 affine_mat_1);

  std::transform(P.facets_begin(), P.facets_end(), P.planes_begin(),
                 Plane_equation());
  // std::cout << "before compute normal " << std::endl;
  // std::cout << "after compute normal " << std::endl;
  computeFacetNormals(P, &facet_normal_map);
}
*/

void Block_3::aff_transformation(const Pose &p)
{

  AffTransformation affine_mat(
      p.rot_mat(0, 0), p.rot_mat(0, 1), p.rot_mat(0, 2), p.x, p.rot_mat(1, 0),
      p.rot_mat(1, 1), p.rot_mat(1, 2), p.y, p.rot_mat(2, 0), p.rot_mat(2, 1),
      p.rot_mat(2, 2), p.z);

  std::transform(P.points_begin(), P.points_end(), P.points_begin(),
                 affine_mat);

  std::transform(P.facets_begin(), P.facets_end(), P.planes_begin(),
                 Plane_equation());
  computeFacetNormals(P, &facet_normal_map);
}

void Block_3::translate(const Vector_3 &translvec)
{
  this->transvec = translvec;
  AffTransformation affine_mat_1(1, 0, 0, translvec[0], 0, 1, 0, translvec[1],
                                 0, 0, 1, translvec[2]);
  std::transform(P.points_begin(), P.points_end(), P.points_begin(),
                 affine_mat_1);

  std::transform(P.facets_begin(), P.facets_end(), P.planes_begin(),
                 Plane_equation());
  computeFacetNormals(P, &facet_normal_map);
}

void Block_3::comp_facet_maxr_m(const Polyhedron &polyhedron)
{
  Point_3& centroid = comp_centroid();
  Polyhedron::Facet_const_iterator _begin =
      polyhedron.facets_begin();
  Polyhedron::Facet_const_iterator _end = polyhedron.facets_end();
  CGAL_For_all(_begin, _end)
  {
     double r_o;
     this->comp_facet_maxr(&(*_begin), centroid, r_o);
     if (this->type == 2 && r_o > this->r)
        r_o = this->r;
     facet_maxr_m.setValue(&(*_begin), r_o);
  }
}
void Block_3::comp_facet_maxr(const Facet* f, const Point_3& centroid, double& r_o) //NOTE: duplicated from StabilityAnalysis.h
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
        if (min_distance > _distance){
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
    r_o = sqrt(min_distance);

}

void Block_3::computeFacetDistance(const Polyhedron &polyhedron,
                          FacetDoublePM *facet_distance_map) const {
  FacetConstIterator _begin = polyhedron.facets_begin();
  FacetConstIterator _end = polyhedron.facets_end();
  CGAL_For_all(_begin, _end) {
    facet_distance_map->setValue(
        &*_begin, std::sqrt(CGAL::squared_distance(_begin->plane(), this->centroid)));
  }
}
const double& Block_3::centroid_facet_distance(const Facet* f) const{
    return this->facet_distance_map.value(f);
}
void Block_3::computeFacetNormals(const Polyhedron &polyhedron,
                         FacetNormalPM *facetNormals) {
  if (facetNormals == 0) {
    return;
  }
  FacetConstIterator _begin = polyhedron.facets_begin();
  FacetConstIterator _end = polyhedron.facets_end();

  // SMeshLib::Operations::ComputeFacetNormal<Polyhedron> _computeFacetNormal;
  SMeshLib::Operations::ComputeFacetNormalG<Polyhedron> compute_facet_normal(
      comp_centroid());
  CGAL_For_all(_begin, _end) {
    facetNormals->setValue(&*_begin, compute_facet_normal(*_begin));
  }
}
void Block_3::computeFacetAreas(const Polyhedron &polyhedron, FacetDoublePM *facetAreas,
                       const FacetNormalPM &facetNormals) {
  if (facetAreas == 0) {
    return;
  }

  FacetConstIterator _begin = polyhedron.facets_begin();
  FacetConstIterator _end = polyhedron.facets_end();

  SMeshLib::Operations::ComputeFacetArea<Polyhedron, FacetNormalPM>
      _computeFacetArea(facetNormals);
  CGAL_For_all(_begin, _end) {
    facetAreas->setValue(&*_begin, _computeFacetArea(*_begin));
  }
}


float Block_3::stability_score(const Facet &facet)
{

  return mass * CGAL::squared_distance(facet.plane(), centroid) /
         this->facet_area_map.value(&facet);
}

// TODO: use CGAL::barycenter() to compute the centroid.

Point_3 Block_3::comp_centroid() const {
  double x = 0, y = 0, z = 0;
  VertexConstIterator _begin = P.vertices_begin();
  VertexConstIterator _end = P.vertices_end();
  int count = 0;
  CGAL_For_all(_begin, _end) {
    ++count;
    Point_3 _p = (*_begin).point();
    x += _p[0];
    y += _p[1];
    z += _p[2];
  }
  return Point_3(x / count, y / count, z / count);
}

Point_3& Block_3::comp_centroid() {
    double x = 0, y = 0, z = 0;
    VertexConstIterator _begin = P.vertices_begin();
    VertexConstIterator _end = P.vertices_end();
    int count = 0;
    CGAL_For_all(_begin, _end)
    {
      ++count;
      Point_3 _p = (*_begin).point();
      x += _p[0];
      y += _p[1];
      z += _p[2];
    }
    centroid = Point_3(x / count, y / count, z / count);

  return centroid;
}
void Block_3::print_points() const
{
  VertexConstIterator _begin = P.vertices_begin();
  VertexConstIterator _end = P.vertices_end();
  std::cout << " print points: " << std::endl;
  CGAL_For_all(_begin, _end) { std::cout << _begin->point() << std::endl; }
}
Vector_3& Block_3::facet_normal(const Facet* f)
{
   return this->facet_normal_map.value(f);
}
const Vector_3& Block_3::facet_normal(const Facet* f) const
{
   return this->facet_normal_map.value(f);
}
const double& Block_3::facet_maxr(const Facet* f) const
{
    return this->facet_maxr_m.value(f);
}

void Block_3::print_size() const
{
  std::cout << "w " << w << " l " << l << " h " << h << std::endl;
}
double Block_3::comp_volume()
{
    return w * h * l;
}
const std::vector<const Facet*>* Block_3::find_neighbors(const Facet* query_f)
{
    if (type == 1)
        return &facet_neighbor_map.value(query_f);
    else if (type == 2)
        return &cyl_side_map.value(query_f);
    else
        std::cerr << "unrecongized type block_3::find_neighbor " << type << std::endl;
}
const Facet* Block_3::find_opposite_facet(const Facet* f) const{
    return (this->facet_opposite_map).value(f);
}
void Block_3::init()
{
    //this->transvec = Vector_3(0, 0, 0); // indicates the change
    //this->rot_mat << 1, 0, 0, 0, 1, 0, 0, 0, 1;
    this->transvec = ZERO_TRANSL;
    this->rot_aff = ZERO_AFF;
    comp_neighbor_facets_map();
    computeFacetNormals(P, &facet_normal_map);
    computeFacetDistance(P, &facet_distance_map);
    // compute the area of each face
    computeFacetAreas(P, &facet_area_map, facet_normal_map);
    // compute stability score
    comp_facet_maxr_m(P);

    typedef FacetDoublePM::MapType::const_iterator it_type;

    //TODO use std::copy instead.
    for (it_type iterator = facet_area_map.begin();
         iterator != facet_area_map.end(); ++iterator)
    {
      facet_sorted_area.push_back(iterator->first);
    //   facet_sorted_stability.push_back(iterator->first);
      facet_sorted_h.push_back(iterator->first);
      facet_sorted.push_back(iterator->first);
    }
    comp_opposite_facets_map();
    FacetPropertyComparatorAs<FacetDoublePM> compare_stability(
        &facet_maxr_m);
    // std::sort(facet_sorted_stability.begin(), facet_sorted_stability.end(), compare_stability);

    // remember the initial points
    // std::copy(P.points_begin(), P.points_end(), original_points.begin()); //
    // this caused segmentation fault.
    // std::cout << " compute centroid before affine_mat " << comp_centroid() <<
    // std::endl;
    aff_transformation(p);

    // std::cout << " compute centroid after affine_mat " << comp_centroid() << std::endl;

    Polyhedron::Point_iterator _begin = P.points_begin();
    Polyhedron::Point_iterator _end = P.points_end();
    CGAL_For_all(_begin, _end) //TODO: this copy process could be optimized.
    {
      original_points.push_back(*_begin);
    }
}
