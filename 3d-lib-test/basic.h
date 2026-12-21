#ifndef BASIC_TYPES_H
#define BASIC_TYPES_H

#include <CGAL/Polygon_2.h>
#include <CGAL/Polygon_with_holes_2.h>
#include <CGAL/Polyhedron_3.h>
#include <CGAL/Segment_2.h>
#include <CGAL/Segment_3.h>

#include <CGAL/Simple_cartesian.h>
#include <CGAL/Exact_predicates_exact_constructions_kernel.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Gps_circle_segment_traits_2.h>

#include <CGAL/Cartesian.h>
#include <CGAL/MP_Float.h>
#include <CGAL/Lazy_exact_nt.h>
#include <CGAL/Quotient.h>

//Better use this type later. For correct polygon intersection!!
#include <CGAL/Gmpzf.h>
#include <CGAL/MP_Float.h>

#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>

#include <vector>
#include <map>

#include "PropertyMap.h"

typedef  CGAL::Exact_predicates_exact_constructions_kernel Kernel_EE; //consider to switch to Lazy_exact_nt
typedef  CGAL::Polygon_2<Kernel_EE> Polygon_EE;
typedef  CGAL::Polygon_with_holes_2<Kernel_EE> Polygon_with_holes_2_EE;
typedef  Kernel_EE::Point_2 Point_2_EE;
typedef  Kernel_EE::Point_3 Point_3_EE;
typedef  Kernel_EE::Vector_2 Vector_2_EE;
typedef  CGAL::Gps_circle_segment_traits_2<Kernel_EE>::Polygon_2 Polygon_CS_EE; //GEOUTIL
typedef  CGAL::Gps_circle_segment_traits_2<Kernel_EE>::Polygon_with_holes_2 Polygon_with_holes_2_CS_EE;

//typedef CGAL::Lazy_exact_nt<CGAL::Quotient<CGAL::MP_Float> > NT;
//typedef  CGAL::Simple_cartesian<NT> Kernel;
//typedef CGAL::Cartesian<NT> K;
//typedef  CGAL::Exact_predicates_inexact_constructions_kernel Kernel;
typedef  CGAL::Simple_cartesian<double> Kernel;
//typedef  CGAL::Simple_cartesian<float> Kernel;
//typedef  CGAL::Simple_cartesian<CGAL::Gmpzf> Kernel;
//typedef  CGAL::Simple_cartesian<CGAL::MP_Float> Kernel;

typedef  CGAL::Polyhedron_3<Kernel> Polyhedron;
typedef  CGAL::Polygon_2<Kernel> Polygon;
typedef CGAL::Polygon_with_holes_2<Kernel> Polygon_with_holes_2;


typedef  Kernel::Vector_3 Vector_3;
typedef  Kernel::Vector_2 Vector_2;
typedef  Kernel::Direction_3 Direction_3;
typedef  Kernel::Point_3 Point_3;
typedef  Kernel::Point_2 Point_2;
typedef  Kernel::Plane_3 Plane_3;
typedef  Kernel::Segment_2 Segment_2; //used in GeoUtil
typedef  Kernel::Segment_3 Segment_3; //used in Stability Analysis
typedef  Kernel::RT RT;

typedef  Polyhedron::Facet Facet;
typedef  Facet::Plane_3 Plane_3;
typedef  Polyhedron::Halfedge_around_facet_const_circulator HalfEdgeConstCirculator;
typedef  Polyhedron::Vertex_const_iterator VertexConstIterator;
typedef  Polyhedron::Vertex_iterator VertexIterator;
typedef  Polyhedron::Halfedge_const_handle HalfedgeConstHandle;
typedef  Polyhedron::Facet_const_iterator FacetConstIterator;
typedef  Polyhedron::Facet_iterator FacetIterator;

typedef  Eigen::Vector3d EVector_3;
typedef  Eigen::Quaterniond Quaternion;
typedef  Eigen::MatrixXd Matrix;
typedef  Eigen::Matrix4d Matrix_4;
typedef Eigen::Transform<double, 3, Eigen::Affine> EAffine;
typedef  SMeshLib::PropertyMap<const Facet *, double> FacetDoublePM;


static Point_3 ORIGIN_3(0,0,0);
static EVector_3 EORIGIN(0,0,0);
static Vector_3 ZERO_TRANSL(0, 0, 0);
static EAffine ZERO_AFF;
//static Eigen::Matrix3d ZERO_ROT = Eigen::MatrixXd::Identity(3,3);

#endif
