#ifndef GEOUTIL_H
#define GEOUTIL_H

#ifndef CREATEOBJECT_H
#include "CreateObject.h"
#endif

#ifndef GEOIO_H
#include "./IO/GeoIO.h"
#endif

#include <CGAL/Random.h>
#include <CGAL/Bbox_3.h>
#include <cmath>
#include <CGAL/aff_transformation_tags.h>
#include <CGAL/Polygon_2_algorithms.h>
#include <CGAL/convex_hull_2.h>
#include <CGAL/intersections.h>
#include <CGAL/Boolean_set_operations_2.h>
#include <CGAL/Triangulation_2.h>
#include <CGAL/Constrained_triangulation_2.h>
#include <CGAL/Triangle_3.h>
#include <CGAL/point_generators_3.h>
#include <CGAL/squared_distance_3.h>
//#include <CGAL/Projection_traits_xy_3.h>
//#include <CGAL/Projection_traits_yz_3.h>
//Test ====================================
//#include <CGAL/Polygon_set_2.h>
#include <string>
#include <boost/lexical_cast.hpp>
//Test End ==============================
#include <boost/random/discrete_distribution.hpp>
#include <boost/random/mersenne_twister.hpp>
//inset polygon ============================
#include <CGAL/approximated_offset_2.h>
//inset poygon end ==========================
#include "basic.h"

//TODO FIXME: Separate implmentation
namespace GEOUTIL{

typedef CGAL::Bbox_3 Bbox_3;
typedef CGAL::Triangle_3<Kernel> T3;
typedef CGAL::Aff_transformation_3<Kernel>  AffTransformation;
typedef CGAL::Triangulation_2<Kernel> TRI_2;
typedef CGAL::Random_points_in_triangle_3<Point_3> Point_generator;

typedef CGAL::Constrained_triangulation_2<Kernel_EE> CONS_TRI_2_EE;
typedef CGAL::Triangulation_2<Kernel_EE> TRI_2_EE;
typedef CGAL::Triangle_3<Kernel_EE> T3_EE;

// typedef CGAL::Constrained_triangulation_2<Kernel_EE> CONS_TRI_2_EE;
// typedef CGAL::Triangulation_2<Kernel_EE> TRI_2_EE;
// typedef CGAL::Triangle_3<Kernel_EE> T3_EE;
//see http://www.boost.org/doc/libs/1_61_0/doc/html/boost_random.html for a selection of generators.
static boost::random::mt19937 rng;
//Better to be a global variable. If created with default constructor, if will always give the same random number in the same order unless you change the seed .
//In the release version, should always use random seed. In debug mode, you may need fixed seed to replicate some bugs..
static CGAL::Random random;
static Vector_3 XY_DIR(0, 0, 1);
static Vector_3 YZ_DIR(1, 0, 0);
static Vector_3 XZ_DIR(0, 1, 0);

struct ComputeQFromTwoVectors
{

	public:
	inline Quaternion operator() (const Vector_3& norm1, const Vector_3& norm2) const
	{
		EVector_3 enorm1, enorm2;
		enorm1 << norm1[0], norm1[1], norm1[2];
		enorm2 << norm2[0], norm2[1], norm2[2];
		//std::cout << "rotation vec 1" << enorm1 << std::endl;
		//std::cout << "rotation vec 2" << enorm2 << std::endl;
		Quaternion q;
		q = q.FromTwoVectors(enorm1, enorm2);

		return q;
	}
};

static ComputeQFromTwoVectors computeQ_func;

inline EAffine getRotMat(Vector_3& source_f_normal1, Vector_3& target_f_normal1, Vector_3& source_f_normal2, Vector_3& target_f_normal2)
{
	//first rotate so that source_f_1 is aligned with target_f_1.
	Quaternion Q1 = computeQ_func(-source_f_normal1, target_f_normal1);

	// source_f_2 should be aligned with target_f_2 with rotation of theta around target_f_normal1
	// NOTE: all the normal vectors should be normalized.
	EVector_3 sf2_ev, tf2_ev;
	tf2_ev << target_f_normal2[0], target_f_normal2[1], target_f_normal2[2];
	sf2_ev << source_f_normal2[0], source_f_normal2[1], source_f_normal2[2];
	sf2_ev = Q1 * sf2_ev;
	Quaternion Q2;
	Q2 = Q2.FromTwoVectors(-sf2_ev, tf2_ev);
	//double dot_product = source_f_normal2 * target_f_normal1; // NOTE: assert: source_f_normal2 * target_f_normal1 == target_f_normal2 * target_f_normal1. Otherwise, cannot be alinged.

	//Vector_3 _v1 = source_f_normal2 - dot_product * target_f_normal1;
	//Vector_3 _v2 = target_f_normal2 - dot_product * target_f_normal1;
	//Quaternion Q2 = computeQ_func(-source_f_normal2, );
	//EVector_3 target_f_normal1_evec;
	//target_f_normal1_evec << target_f_normal1[0], target_f_normal1[1], target_f_normal1[2];

	//vvvvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
	// std::cout << "s1: " << source_f_normal1 << " t1 " << target_f_normal1 << " s2 " << source_f_normal2 << " t2 " << target_f_normal2 << std::endl;
	// EVector_3 debug_s1, debug_s2;
	// debug_s1 << source_f_normal1[0], source_f_normal1[1], source_f_normal1[2];
	// debug_s2 << source_f_normal2[0], source_f_normal2[1], source_f_normal2[2];
	// //std::cout << "_v1 " << _v1 << " v2 " << _v2 << std::endl;
	// EAffine aff =  Eigen::Translation3d(EORIGIN) * Q2 * Q1 * Eigen::Translation3d(EORIGIN);
	// std::cout << "rs1 " << aff * debug_s1 << "  rs2 " << aff * debug_s2 << std::endl;
	//^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^ Debug Zone End ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
	//TODO: do not need to translate to origin
	return Eigen::Translation3d(EORIGIN) * Q2 * Q1 * Eigen::Translation3d(EORIGIN);

}
inline EAffine getRotMat(Vector_3& source_f_normal1, Vector_3& target_f_normal1)
{

	Quaternion Q1 = computeQ_func(-source_f_normal1, target_f_normal1);
	return Eigen::Translation3d(EORIGIN) * Q1 * Eigen::Translation3d(EORIGIN);
}

// rotate around the axis: normal of target_f_normal1 with respect to the centroid.
inline void getRotMatVec(Vector_3& source_f_normal1, Vector_3& target_f_normal1, Point_3& centroid, std::vector<double>& possible_orientation_vec, std::vector<EAffine>& matrix_vec_out)
{
	Quaternion Q1 = computeQ_func(-source_f_normal1, target_f_normal1);
	EVector_3 supp_f_n_evec, centroid_evec;
	centroid_evec << centroid[0], centroid[1], centroid[2];
	supp_f_n_evec << target_f_normal1[0], target_f_normal1[1], target_f_normal1[2];
	for (std::vector<double>::iterator it = possible_orientation_vec.begin(); it != possible_orientation_vec.end(); ++it)
	{
		matrix_vec_out.push_back(

				//Eigen::Translation3d(EORIGIN) * Q1 * Eigen::Translation3d(EORIGIN)
				Eigen::Translation3d(centroid_evec) * Eigen::AngleAxisd(*it, supp_f_n_evec) * Q1 * Eigen::Translation3d(-centroid_evec) //TODO after the alginment by Q1, the location of centroid changed...or, Q1 is also performed on the current centroid.

		);
	}

	}

inline Point_2 to_Simple_Cartesian_Point(Point_2_EE& pt)
{
	//std::cout << pt.cartesian(0) << "  " << pt.cartesian(1) << std::endl;
	//return Point_2(pt.cartesian(0), pt.cartesian(1));
	return Point_2(CGAL::to_double(pt.hx()), CGAL::to_double(pt.hy()));
}

inline Eigen::Quaternion<double> getRotQ(double yaw, double pitch, double roll)
{
		Eigen::AngleAxisd yawAngle(yaw, Eigen::Vector3d::UnitY());
	    Eigen::AngleAxisd pitchAngle(pitch, Eigen::Vector3d::UnitX());
    	Eigen::AngleAxisd rollAngle(roll, Eigen::Vector3d::UnitZ());

		//Matrix3f m = AngleAxisf(0.25*M_PI, Vector3f::UnitX()) * AngleAxisf(0.5*M_PI,  Vector3f::UnitY())* AngleAxisf(0.33*M_PI, Vector3f::UnitZ()); // maybe better
		return rollAngle * yawAngle * pitchAngle;
}

inline Matrix getRotMat(double yaw, double pitch, double roll)
{
		Eigen::AngleAxisd rollAngle(roll, Eigen::Vector3d::UnitZ());
		Eigen::AngleAxisd yawAngle(yaw, Eigen::Vector3d::UnitY());
		Eigen::AngleAxisd pitchAngle(pitch, Eigen::Vector3d::UnitX());
		Eigen::Quaternion<double> q = rollAngle * yawAngle * pitchAngle;
		return q.matrix();
}
//REVIEW: do not use pointer to store the return value, either use *& or &
inline void get_projection_direction(const Facet* f, Vector_3*& proj_dir_out, int& i, int&j)
{
	Vector_3 normal = (f->plane()).orthogonal_vector();
	//double cos_theta = (normal * normal) / normal.squared_length();
	double normal_len = std::sqrt(normal.squared_length());
	//normal = normal / std::sqrt(normal * normal);//REVIEW: since normalization (sqrt) is erroreous, can replace it with the method in LabelRealScene.


	if ( fabs(normal * XY_DIR/normal_len) > 1e-1)
	{
		proj_dir_out = &XY_DIR;
		i = 0; j=1;
	}
	else if ( fabs(normal * YZ_DIR/normal_len) > 1e-1)
	{
		proj_dir_out = &YZ_DIR;
		i=1; j=2;
	}
	else if ( fabs(normal * XZ_DIR/normal_len) > 1e-1)
	{
		proj_dir_out = &XZ_DIR;
		i=0; j=2;
	}
	else
	std::cerr << "ERROR: " << " get projection direction failed with vector " << normal << std::endl;

	//vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
	/*
	std::cout << " XY_DIR " <<  normal * XY_DIR/normal_len << std::endl;
	std::cout << " YZ_DIR " <<  normal * YZ_DIR/normal_len << std::endl;
	std::cout << " XZ_DIR " <<  normal * XZ_DIR/normal_len << std::endl;
	std::cout << " projection direction " << *proj_dir_out << std::endl;
	*/
	/*
	std::cout << " XY_DIR " << normal * XY_DIR << " !=? " << (normal * XY_DIR != 0) << std::endl;
	std::cout << " YZ_DIR " << normal * YZ_DIR << " !=? " << (normal * YZ_DIR != 0) << std::endl;
	std::cout << " XZ_DIR " << normal * XZ_DIR << " !=? " << (normal * XZ_DIR != 0) << std::endl;
	*/
	//^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^ Debug Zone ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
}

template<typename PT, typename RET>
inline RET ProjectXY2Plane(const PT& p, const Plane_3& plane)
{
     //std::cout << "centroid " << p << std::endl;
	double x, y, z = 0;
	RT a = plane.a();
	RT b = plane.b();
	RT c = plane.c();
	RT d = plane.d();
	x = CGAL::to_double(p[0]);
	y = CGAL::to_double(p[1]);
	if (std::fabs(c) > 0.001)
		z = (-d - a * x - b * y)/c;
	else
	{
		std::cerr << " ERROR: ProjectXY2Plane Trying to Project XY to SIDE Facet: Plane: " << plane << " Point: " << p << std::endl;
	}
	return RET(x, y, z);
};
bool is_contact(const Facet* f1, const Facet* f2, double tolerance=2);
//bool offset_polygon(Polygon_EE& poly, const double& radius, Polygon_CS_EE& polyo);
bool inset_polygon(const Facet* f, const double& radius, Polygon_EE& poly_out);

void sample_points_inside_polygon(const std::list<Point_2>::const_iterator pts_begin, const std::list<Point_2>::const_iterator pts_end, const Plane_3& plane, int number_of_pts, std::list<Point_3>& points_in_poly); //NOTE remove later.

void sample_points_inside_polygon(const Polygon_EE poly, const Plane_3& plane, int number_of_pts, std::list<Point_3>& points_in_poly);

void sample_points_inside_polygon_with_holes(const Polygon_with_holes_2_EE& poly_hole, const Plane_3& plane, int number_of_pts, std::list<Point_3>& points_in_poly);

bool sample_from_plausible_area(const Facet* target_f, const double& radius, int num_of_sampled_points, std::list<Point_3>& sampled_pt_lo);
/*
* base_f: the horizontal plane where the to-be placed objects contacts another object.
* side_F: the vertical plane where the to-be placed objects contacts another object.
* cop_side_base: the vector from point A [the orthogonal projection of the centroid to the base plane] to the orthogonal projection of A to the side plane.
*/
bool sample_from_plausible_area(const Facet* base_f, const Facet* side_f, const double& radius, Vector_3& cop_side_base, int num_of_sampled_points, std::list<Point_3>& sampled_pt_lo);

template<typename PT, typename RET>
RET project_2dpt_to_plane(const PT& pt2d, const Vector_3* dir, const Plane_3& plane);

struct ComputeBBox
{
	public:
		double shell_size;
		ComputeBBox(double shell_size= -0.1):shell_size(shell_size)
		{}
		inline Bbox_3 operator()(const Polyhedron* P) const
		{
			//Bbox_3 box(P.vertices_begin(), P.vertices_end());
			double min_x = 9999999, min_y = 9999999, min_z = 9999999;
			double max_x = -min_x, max_y = -min_y, max_z = - min_z;
			//CGAL::Bbox_3::bbox_3(P.vertices_begin(), P.vertices_end());
			VertexConstIterator _begin = P->vertices_begin();
			VertexConstIterator _end = P->vertices_end();

			CGAL_For_all(_begin, _end)
			{
				//std::cout << "point p " <<  std::endl;
				Point_3 _p = _begin->point();
				//std::cout << "point p " << _p << std::endl;
				if (_p[0] < min_x)
					min_x = _p[0];
				if (_p[1] < min_y)
					min_y = _p[1];
				if (_p[2] < min_z)
					min_z = _p[2];

				if (_p[0] > max_x)
					max_x = _p[0];
				if (_p[1] > max_y)
					max_y = _p[1];
				if (_p[2] > max_z)
					max_z = _p[2];
			}
			//make the box smaller for practical intersection test
			Bbox_3 box(min_x - shell_size, min_y - shell_size, min_z - shell_size, max_x + shell_size, max_y + shell_size, max_z + shell_size);
			return box;

	}

};

struct ComputeRFromTwoVectors
{

	public:
	inline Matrix operator() (const Vector_3& norm1, const Vector_3& norm2) const
	{
		EVector_3 enorm1, enorm2;
		enorm1 << norm1[0], norm1[1], norm1[2];
		enorm2 << norm2[0], norm2[1], norm2[2];
		//std::cout << "rotation vec 1" << enorm1 << std::endl;
		//std::cout << "rotation vec 2" << enorm2 << std::endl;
		Quaternion q;
		q = q.FromTwoVectors(enorm1, enorm2);

		return q.toRotationMatrix();
	}
};


struct PointEETo2 {
    Point_2 operator()(Point_2_EE& pt) {
		return Point_2(CGAL::to_double(pt.hx()), CGAL::to_double(pt.hy()));
    }
};


struct SamplePointFromFacet
{
	public:
		inline Point_3 operator()(const Facet* facet) const
		{
			// get plane equation
			const Plane_3& plane = facet->plane();
			//std::cout << "plane equation " << plane << std::endl;
			RT a = plane.a();
			RT b = plane.b();
			RT c = plane.c();
			RT d = plane.d();
			HalfEdgeConstCirculator s = facet->facet_begin();
			HalfEdgeConstCirculator e = s;
			std::vector<Vector_3> _vectors;
			double min_x = 9999999, min_y = 9999999, min_z = 9999999;
			double max_x = -9999999, max_y =  -9999999, max_z = -9999999;
			CGAL_For_all(s, e)
			{
				if (s->vertex()->point()[0] > max_x)
				{
					max_x = s->vertex()->point()[0];
				}
				if (s->vertex()->point()[0] < min_x)
				{
					min_x = s->vertex()->point()[0];
				}
				if (s->vertex()->point()[1] > max_y)
				{
					max_y = s->vertex()->point()[1];
				}
				if (s->vertex()->point()[1] < min_y)
				{
					min_y = s->vertex()->point()[1];
				}
				if (s->vertex()->point()[2] > max_z)
				{
					max_z = s->vertex()->point()[2];
				}
				if (s->vertex()->point()[2] < min_z)
				{
					min_z = s->vertex()->point()[2];
				}


			}

			double sample_x, sample_y, sample_z;
			if (min_x == max_x)
			{
				sample_x = min_x;
			}
			else
			{
				sample_x = random.uniform_real<double>(min_x, max_x);
			}

			if (min_y == max_y)
			{
				sample_y = min_y;
			}
			else
			{
				sample_y = random.uniform_real<double>(min_y, max_y);
			}

			if (min_z == max_z)
			{
				sample_z = min_z;
			}
			else
			{
				sample_z = random.uniform_real<double>(min_z, max_z);
			}
			//std::cout << "a " << a << " b " << b <<  " c " << c << std::endl;

			if (std::fabs(c) > 0.001)
				sample_z = (-d - a * sample_x - b * sample_y)/c;
			if (std::fabs(b) > 0.001)
				sample_y = (-d - a * sample_x - c * sample_z)/b;
		    if (std::fabs(a) > 0.001)
				sample_x = (-d - b * sample_y - c * sample_z)/a;


			return Point_3(sample_x, sample_y, sample_z);
		}
	};
inline	void facet_to_polygon_pro(const Facet* f, int i, int j, Polygon_EE& poly_out)
	{
		HalfEdgeConstCirculator _begin = f->facet_begin();
		HalfEdgeConstCirculator _end = _begin;
		CGAL_For_all(_begin, _end)
		{
			//NOTE: convert to float to prevent the Intersection Error (see the todo in this file)
	 		poly_out.push_back(Point_2_EE((float)_begin->vertex()->point()[i],(float) _begin->vertex()->point()[j]));
		}
	}
inline void ptv_to_polygon_pro(const std::vector<Point_3> ptv, int i, int j, Polygon_EE& poly_out)
{
	for (int idx = 0; idx < ptv.size(); ++idx)
	{
		//NOTE: convert to float to prevent the Intersection Error (see the todo in this file)
 		poly_out.push_back(Point_2_EE((float)ptv[idx][i], (float)ptv[idx][j]));
	}
}

inline bool is_intersecting(const Polyhedron *P1, const Polyhedron *P2)
{

        GEOUTIL::ComputeBBox compute_box;
        Bbox_3 _box1 = compute_box(P1);
        Bbox_3 _box2 = compute_box(P2);
        return CGAL::do_overlap(_box1, _box2);
}

bool sample_from_plausible_area_side(const Facet* base_f, const Facet* side_f, const double& radius, Vector_3& cop_side_base, int num_of_sampled_points, std::list<Point_3>& sampled_pt_lo);

inline bool sample_from_plausible_area(const Facet* spting_f, const double& min_radius, const double& tilt_radius, std::list<const Facet*>& existed_f_l, int num_of_sampled_points, std::list<Point_3>& sampled_pt_lo)
{
	Vector_3* projection_direction;
	int pt_i, pt_j;
	get_projection_direction(spting_f, projection_direction, pt_i, pt_j);
	Polygon_EE poly;
	facet_to_polygon_pro(spting_f, pt_i, pt_j, poly);
 	std::list<Polygon_CS_EE> inset_polygons;
	approximated_inset_2(poly, tilt_radius + 1e-5, 1e-5, std::back_inserter(inset_polygons)); //radius = 0 will cause the function returns null;
	Polygon_EE poly_inset;
	Polygon_CS_EE poly_inset_cs;

	if (inset_polygons.size() > 0)
	{
		poly_inset_cs = inset_polygons.front(); //Insetting a convex polygon will always produce one convex polygon.
		Polygon_CS_EE::Curve_iterator _cbegin = poly_inset_cs.curves_begin();
		Polygon_CS_EE::Curve_iterator _cend = poly_inset_cs.curves_end();

		CGAL_For_all(_cbegin, _cend)
		{

			Point_2_EE p(CGAL::to_double(_cbegin->source().x()), CGAL::to_double(_cbegin->source().y())); // strange
			poly_inset.push_back(p);
		}

		if (poly_inset.orientation() == -1)
			poly_inset.reverse_orientation();
	 	//sample_points_inside_polygon(_pts.begin(), _pts.end(), target_f->plane(), num_of_sampled_points,  sampled_pt_lo);
		//std::cout << "poly inset " << poly_inset << std::endl;
	}
	else
		return false;

	if (existed_f_l.empty())
	{
		sample_points_inside_polygon(poly_inset, spting_f->plane(), num_of_sampled_points,  sampled_pt_lo);
		return true;
	}
	std::list<Polygon_with_holes_2_EE> polyI;
	//std::list<Polygon_with_holes_2_CS_EE> polyI_CS;
	for (std::list<const Facet*>::iterator fit = existed_f_l.begin(); fit != existed_f_l.end(); ++fit)
	{
		Polygon_EE _poly, _poly2;
		facet_to_polygon_pro(*fit, pt_i, pt_j, _poly);
        //Polygon_CS_EE poly_hole_o;
		Polygon_with_holes_2_CS_EE offset_poly = approximated_offset_2(_poly, min_radius, 1e-5);
		Polygon_CS_EE::Curve_iterator _cbegin = offset_poly.outer_boundary().curves_begin();
		Polygon_CS_EE::Curve_iterator _cend = offset_poly.outer_boundary().curves_end();
		CGAL_For_all(_cbegin, _cend){
			Point_2_EE p(CGAL::to_double(_cbegin->source().x()), CGAL::to_double(_cbegin->source().y())); // strange
			//std::cout << " point " << p << std::endl;
			//std::cout << _cbegin->
			_poly2.push_back(p);
		}
		if (_poly2.orientation() == -1)
			_poly2.reverse_orientation();
		//std::cout << "poly_2 size " << _poly2.size() << std::endl;
		//offset_polygon(_poly, min_radius, poly_hole_o);
		// CGAL::intersection(inset_polygons.front(), poly_hole_o, std::back_inserter(polyI_CS));
		//std::cout << "intersection " << std::endl;
		CGAL::intersection(poly_inset, _poly2, std::back_inserter(polyI));
		//std::cout << "intersection finished " << std::endl;
	}
	std::list<Polygon_with_holes_2_EE> polyD;
	//std::list<Polygon_with_holes_2_CS_EE> polyD_CS;
	bool _first_diff = true;
	// std::cout << "poly I size " << polyI.size() << std::endl;
	for (std::list<Polygon_with_holes_2_EE>::iterator polyI_hole_it = polyI.begin(); polyI_hole_it != polyI.end(); ++polyI_hole_it)
	//for (std::list<Polygon_with_holes_2_CS_EE>::iterator polyI_hole_it = polyI_CS.begin(); polyI_hole_it != polyI_CS.end(); ++polyI_hole_it)
	{
		if (_first_diff){
			CGAL::difference(poly_inset, polyI_hole_it->outer_boundary(), std::back_inserter(polyD));
			//CGAL::difference(poly_inset_cs, polyI_hole_it->outer_boundary(), std::back_inserter(polyD_CS));
			//std::cout << "polyD size in first diff " << polyD.size() << std::endl;
			//std::cout << polyD.front().outer_boundary() << std::endl;
			_first_diff = false;
		}
		else{
			int _size = polyD.size();
			size_t counter = 0;
			for (std::list<Polygon_with_holes_2_EE>::iterator _polyd_hole_it = polyD.begin(); counter < _size; ++_polyd_hole_it){
			//for (std::list<Polygon_with_holes_2_CS_EE>::iterator _polyd_hole_it = polyD_CS.begin(); counter < _size; ++_polyd_hole_it){
			//	std::cout << "poly_I_hole it " <<  polyI_hole_it->outer_boundary() << std::endl;
				CGAL::difference(_polyd_hole_it->outer_boundary(), polyI_hole_it->outer_boundary(), std::back_inserter(polyD));
			//	std::cout << "after first diff " << polyD.size() << std::endl;
				counter ++;
			}
			if (polyD.empty()){
				return false;
			}
			//std::list<Polygon_with_holes_2_CS_EE>::iterator marked_begin = polyD.begin();
			std::list<Polygon_with_holes_2_EE>::iterator marked_begin = polyD.begin();
			std::advance(marked_begin, _size);
			polyD.erase(polyD.begin(), marked_begin);
		}

		if (polyD.empty()){
			return false;
		}

	}

	//int _size = polyD_CS.size();
	int _size = polyD.size();
//	std::cout << "PolyD final size " << _size << std::endl;
	int _num_sampled_pts = (int)std::ceil(num_of_sampled_points/_size);

	// Debug vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
	// std::vector<std::vector<Point_2> > _debug_pt_vv;
	// Debug End ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
	// std::cout << "polyD size " << polyD.size() << std::endl;

	for (std::list<Polygon_with_holes_2_EE>::iterator polyD_hole_it = polyD.begin(); polyD_hole_it != polyD.end(); ++polyD_hole_it)
	//for (std::list<Polygon_with_holes_2_CS_EE>::iterator polyD_hole_it = polyD_CS.begin(); polyD_hole_it != polyD_CS.end(); ++polyD_hole_it)
	{
		// Debug vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
		std::list<Point_2> _pts;
		std::transform(polyD_hole_it->outer_boundary().vertices_begin(), polyD_hole_it->outer_boundary().vertices_end(), std::back_inserter(_pts), PointEETo2());
		// Debug End ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
		// std::cout << "polygon withhole size " << polyD_hole_it->outer_boundary().size() << std::endl;

		//Polygon_with_holes_2_EE poly(*polyD_hole_it);
		sample_points_inside_polygon_with_holes(*polyD_hole_it, spting_f->plane(), _num_sampled_pts, sampled_pt_lo);
		// Debug vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
			// std::vector<Point_2> _debug_pt_v;
			// std::cout << "polygon boundary size " << _pts.size() << std::endl;
			// std::copy(_pts.begin(), _pts.end(), std::back_inserter(_debug_pt_v));
			// std::cout << "points size " << _debug_pt_v.size() << std::endl;
			// _debug_pt_vv.push_back(_debug_pt_v);
		// Debug End ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
	}
	// Debug vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
	//  std::cout << "export off file " << std::endl;
	//  std::cout << "polygons size " << _debug_pt_vv.size() << std::endl;
	//  int count = 0;
	//  std::ofstream OFF_file;
	//  std::string file_dir = "result" + boost::lexical_cast<std::string>(count++)  + ".off";
	//  OFF_file.open(file_dir.c_str());
	//  GEOIO::gen_geomview_off<Point_2>(_debug_pt_vv, OFF_file);
	//  for (std::list<Point_3>::iterator pit = sampled_pt_lo.begin(); pit != sampled_pt_lo.end(); ++pit)
	//  	std::cout << "sampled point: " << *pit << std::endl;
	// Debug End ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
	 return true;
};

// used by versions > StackingPlanner2
static Vector_2_EE far_west(-1e3, 0);
static Vector_2_EE far_west_epi(-1e3, -1e-2);
static Vector_2_EE far_east(1e3, 0);
static Vector_2_EE far_east_epi(1e3, -1e-2);
static Vector_2_EE far_north(0, 1e3);
static Vector_2_EE far_north_epi(-1e-2, 1e3);
static Vector_2_EE far_south(0, -1e3);
static Vector_2_EE far_south_epi(-1e-2, -1e3);
static EVector_3 west(-1, 0, 0);
static EVector_3 east(1, 0, 0);
static EVector_3 south(0, -1, 0);
static EVector_3 north(0, 1, 0);

void facet_to_polygon(const Facet* f, Polygon_EE& poly_ee);
bool comp_critical_area(const Facet* f, const Vector_3 centroid_vec_diff, const std::vector<double*>& tilt_settings, Polygon_with_holes_2_EE& critical_area);
bool contact_manifold_dir(const Facet* f1, const Facet* f2, std::vector<Point_3>& manifold_out);
bool contact_manifold(const Facet* f1, const Facet*f2, std::vector<Point_3>& manifold_out);
bool contact_manifold_dir(const Facet* f1, const Facet*f2, std::vector<Point_3>& manifold_out, std::vector<Point_3>& uncovered_points_out);
bool is_feasible_geometry(const Block_3* test_block, std::list<Block_3*>& block_l);
bool find_adjustment_direction_vectors(const std::vector<Point_3>& weak_pt_v, const Facet* spted_f, const Vector_3& spted_f_normal, const Facet* spting_f, std::vector<Vector_3>& dir_vec_vo);
void maximum_radius_contact(const Point_3& centroid, const std::vector<Point_3>& manifold, float& radius_o);

};


#endif
