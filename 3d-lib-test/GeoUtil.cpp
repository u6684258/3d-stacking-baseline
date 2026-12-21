#include "GeoUtil.h"


namespace GEOUTIL{

bool is_contact(const Facet* f1, const Facet* f2, double tolerance)
{
  HalfEdgeConstCirculator _begin = f2->facet_begin();
  if (CGAL::squared_distance(f1->plane(), _begin->vertex()->point()) < tolerance)
  {
     //Vector_3& f1n = (f1->plane()).orthogonal_vector();
     //Vector_3& f2n = (f2->plane()).orthogonal_vector();
     //std::cout << f1->plane() << "   " << f2->plane() << "  " << CGAL::parallel(f1->plane(), f2->plane()) << std::endl;
     if (CGAL::parallel(f1->plane(), f2->plane())) // can only works with manually input data. [otherwise the floating errors comes]
     {
            return true;
     }
  }
  return false;
}

// void facet_to_polygon_pro(const Facet* f, std::vector<Point_3_EE>& poly_o)
// Return: poly_out: the polygon as the result of projecting the facet to a certain base-plane. p_out, an arbitrary point on the plane, use to calculate distance between planes.

bool is_feasible_geometry(const Block_3* test_block, std::list<Block_3*>& block_l)
{
    for (BlockListConstItr bit = block_l.begin(); bit != block_l.end(); ++bit)
    {
        if (test_block == *bit)
        {
            continue;
        }
        if ((is_intersecting(test_block->get_polyhedron(), (*bit)->get_polyhedron())))
        {
            //std::cout << "is_feasible: Intersecting Other Blocks" << std::endl;
            return false;
        }
    }
    return true;
}
void sample_points_inside_polygon(Polygon_EE poly, const Plane_3& plane, int number_of_pts, std::list<Point_3>& points_in_poly)
{
  // Triangulate the polygon
  TRI_2_EE tri;
  std::vector<T3> triangle_list;

  tri.insert(poly.vertices_begin(), poly.vertices_end());
  TRI_2_EE::Finite_faces_iterator s = tri.finite_faces_begin();

  std::vector<double> weights;

  CGAL_For_all(s, tri.finite_faces_end())
  {

    T3 _tri
    (
    ProjectXY2Plane<Point_2_EE, Point_3>(s->vertex(0)->point(), plane), ProjectXY2Plane<Point_2_EE, Point_3>(s->vertex(1)->point(), plane), ProjectXY2Plane<Point_2_EE, Point_3>(s->vertex(2)->point(), plane)
    );
    //plane.to_3d(s->vertex(0)->point()), plane.to_3d(s->vertex(1)->point()), plane.to_3d(s->vertex(2)->point()) );
    triangle_list.push_back(_tri);
    weights.push_back(_tri.squared_area());
    //weights.push_back(2.1);
  }

  boost::random::discrete_distribution<> dist(weights.begin(), weights.end());

  int count[triangle_list.size()];
  std::fill(count, count + triangle_list.size(), 0);

  for (int i = 0; i < number_of_pts; ++i)
  {
    int index = dist(rng);
    count[index] ++;

  }

  for (int i = 0; i < triangle_list.size(); ++i)
  {
    if (count[i] > 0)
     CGAL::cpp11::copy_n(Point_generator(triangle_list[i]), count[i], std::back_inserter(points_in_poly));
  }
}
void sample_points_inside_polygon(const std::list<Point_2>::const_iterator pts_begin, const std::list<Point_2>::const_iterator pts_end, const Plane_3& plane, int number_of_pts, std::list<Point_3>& points_in_poly)
{
	//Debug Zone ==============================================================
	// for (std::list<Point_2>::const_iterator it = pts_begin; it != pts_end; ++it)
	// {
	// 	std::cout << "sample points inside polygon: " << *it << std::endl;
	// }

	//Debug Zone End ==========================================================

  // Triangulate the polygon
  TRI_2 tri;
  std::vector<T3> triangle_list;

  tri.insert(pts_begin, pts_end);
  TRI_2::Finite_faces_iterator s = tri.finite_faces_begin();

  std::vector<double> weights;

  CGAL_For_all(s, tri.finite_faces_end())
  {
  	//Debug Zone =========================================================

 //  	std::cout << " vertex: " << s->vertex(0)->point() << std::endl;
 //  	std::cout << "projected back " << plane.to_3d(s->vertex(0)->point()) << std::endl;
 //  	std::cout << "project back using GEOUTIL" << ProjectXY2Plane<Point_2>(s->vertex(0)->point(), plane) << std::endl;
 //  	std::cout << "triagulation " << *s << std::endl;

  	//Debug Zone End =====================================================
  	T3 _tri
    (
  	ProjectXY2Plane<Point_2, Point_3>(s->vertex(0)->point(), plane), ProjectXY2Plane<Point_2, Point_3>(s->vertex(1)->point(), plane), ProjectXY2Plane<Point_2, Point_3>(s->vertex(2)->point(), plane)
  	);
  	//plane.to_3d(s->vertex(0)->point()), plane.to_3d(s->vertex(1)->point()), plane.to_3d(s->vertex(2)->point()) );
  	triangle_list.push_back(_tri);
  	weights.push_back(_tri.squared_area());
  	//weights.push_back(2.1);
  }

  boost::random::discrete_distribution<> dist(weights.begin(), weights.end());

  int count[triangle_list.size()];
  std::fill(count, count + triangle_list.size(), 0);

  for (int i = 0; i < number_of_pts; ++i)
  {
  	int index = dist(rng);
  	count[index] ++;

  }

  for (int i = 0; i < triangle_list.size(); ++i)
  {
  	if (count[i] > 0)
	 CGAL::cpp11::copy_n(Point_generator(triangle_list[i]), count[i], std::back_inserter(points_in_poly));
  }

};
/*
bool offset_polygon(Polygon_EE& poly, const double& radius, Polygon_CS_EE& polyo)
{
    if (radius == 0)
    {
        return true;
    }
    //Polygon_with_holes_2 _polyo = approximated_offset_2(poly, radius, 1e-5);
    return true;

    if (!offset_polygons.empty())
    {
        Polygon_CS_EE poly_cs_ee = offset_polygons.front(); //Insetting a convex polygon will always produce one convex polygon.
        Polygon_CS_EE::Curve_iterator _cbegin = poly_cs_ee.curves_begin();
        Polygon_CS_EE::Curve_iterator _cend = poly_cs_ee.curves_end();
        CGAL_For_all(_cbegin, _cend)
        {

            poly_out.push_back(Point_2_EE(CGAL::to_double((_cbegin->source()).x()), CGAL::to_double((_cbegin->source()).y())));
        }
        return true;
    }
    else
       return false;

}*/
bool inset_polygon(const Facet* f, const double& radius, Polygon_EE& poly_out)
{

	Vector_3* projection_direction;
	int pt_i, pt_j;
	get_projection_direction(f, projection_direction, pt_i, pt_j);

    //std::cout << " plane:  " << f->plane() << std::endl;
   //std::cout << "projection direction (inset polygon): " << *projection_direction << std::endl;

    if (radius == 0) //inset polygon will cause segmentation falut wif raidus = 0;
    {
        facet_to_polygon_pro(f, pt_i, pt_j, poly_out);
        return true;
    }
	Polygon_EE poly;

	facet_to_polygon_pro(f, pt_i, pt_j, poly);

	std::list<Polygon_CS_EE> inset_polygons;
    //std::cout << "poly " << poly << "radius: " << radius << std::endl;
	approximated_inset_2(poly, radius, 1e-5, std::back_inserter(inset_polygons));
    //std::cout << " inset done " << std::endl;

    if (!inset_polygons.empty())
	{
		Polygon_CS_EE poly_cs_ee = inset_polygons.front(); //Insetting a convex polygon will always produce one convex polygon.
		Polygon_CS_EE::Curve_iterator _cbegin = poly_cs_ee.curves_begin();
		Polygon_CS_EE::Curve_iterator _cend = poly_cs_ee.curves_end();
		CGAL_For_all(_cbegin, _cend)
		{

			poly_out.push_back(Point_2_EE(CGAL::to_double((_cbegin->source()).x()), CGAL::to_double((_cbegin->source()).y())));
		}
		return true;
	}
	else
	   return false;
}

bool sample_from_plausible_area(const Facet* target_f, const double& radius, int num_of_sampled_points, std::list<Point_3>& sample_pts_out)
{
    //TODO use inset polygon function.

	Vector_3* projection_direction;
	int pt_i, pt_j;
	get_projection_direction(target_f, projection_direction, pt_i, pt_j);

	Polygon_EE poly;
    // =================== Debug Zone =============================================
    /*
    std::cout << " plane " <<  target_f->plane() << std::endl;
    std::cout << " projection direction " << projection_direction << std::endl;
    */
    // =================== Debug Zone End =========================================
	facet_to_polygon_pro(target_f, pt_i, pt_j, poly);

  	std::list<Polygon_CS_EE> inset_polygons;

    //std::cout << " test poly: " << poly << std::endl;
  	approximated_inset_2(poly, radius + 1e-5, 0.00001, std::back_inserter(inset_polygons)); //radius = 0 will cause the function returns null;
    //std::cout << " test poly end " << std::endl;

	if (inset_polygons.size() > 0)
	{
		Polygon_CS_EE poly_cs_ee = inset_polygons.front(); //Insetting a convex polygon will always produce one convex polygon.
		Polygon_CS_EE::Curve_iterator _cbegin = poly_cs_ee.curves_begin();
		Polygon_CS_EE::Curve_iterator _cend = poly_cs_ee.curves_end();
		std::list<Point_2> _pts;
		CGAL_For_all(_cbegin, _cend)
		{
			_pts.push_back(Point_2(CGAL::to_double((_cbegin->source()).x()), CGAL::to_double((_cbegin->source()).y())));
		}
		 sample_points_inside_polygon(_pts.begin(), _pts.end(), target_f->plane(), num_of_sampled_points,  sample_pts_out);
		 return true;

	}
	else
		return false;

}
/*
* base_f: the horizontal plane where the to-be placed objects contacts another object.
* side_F: the vertical plane where the to-be placed objects contacts another object.
* cop_side_base: the vector from point A [the orthogonal projection of the centroid to the base plane] to the orthogonal projection of A to the side plane.
*/
 bool sample_from_plausible_area(const Facet* base_f, const Facet* side_f, const double& radius, Vector_3& cop_side_base, int num_of_sampled_points, std::list<Point_3>& sample_pts_out)
{
	Polygon_EE poly_out;
    //std::cout << "inset " << "radius " << radius << std::endl;
	if (!inset_polygon(base_f, radius, poly_out))
		return false;
    //std::cout << "inset done " << std::endl;
	//assert: base_f is prependicular to side_f;
	Plane_3 base_p = base_f->plane();

	HalfEdgeConstCirculator hc = side_f->facet_begin();
	HalfEdgeConstCirculator he = hc;
	Polygon_EE side_base_segment;
	double _x, _y;
	CGAL_For_all(hc, he)
	{
		Point_3 cpt = (hc->vertex())->point() + cop_side_base;
		//std::cout << " point " << pt << std::endl;
		//std::cout << "distance to plane " << CGAL::squared_distance(base_p, pt) << std::endl;
		//if (base_p.has_on(pt))
		if (CGAL::squared_distance(base_p, cpt) < 1 ) //TODO: due to rounding errors of has_on function, have to use the epsilon-check.
		{
			_x = cpt[0]; _y = cpt[1]; //REVIEW: currently assuming base_p is not vertical.
			side_base_segment.push_back(Point_2_EE((float)cpt[0], (float)cpt[1]));
			//std::cout << " point on base_f " << cpt << std:: endl;
		}
	}
 	// create a dummy point for the convenience of intersection. just make it a polygon. TODO: need to project the dummy point to the line segment later. Given that the additional number is very small, this may not be necessary
	if (side_base_segment.size() <= 1)
	{
		return false; //when side_F is not touching base_f
	}
	side_base_segment.push_back(Point_2_EE(_x + 1e-5, _y + 1e-5));


	if (side_base_segment.orientation() == -1)
		side_base_segment.reverse_orientation();

	std::vector<Polygon_with_holes_2_EE> polyI;
	CGAL::intersection(side_base_segment, poly_out, std::back_inserter(polyI));
	//vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
	// std::cout << "poly " << poly_out << std::endl;
	// std::cout << "side segment " <<  side_base_segment << std::endl;
	// std::cout << "intersection size: " << polyI.size() << std::endl;
	//^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
	if (polyI.size() > 0){
		Polygon_EE int_segment = (polyI.front()).outer_boundary();
	 	Vector_3 v0 = ProjectXY2Plane<Point_2_EE, Vector_3>(int_segment[0], base_p);
		Vector_3 v1 = ProjectXY2Plane<Point_2_EE, Vector_3>(int_segment[1], base_p);
		for (int i = 0; i < num_of_sampled_points; ++i){
			// sample a point on this segment.
			double t = random.uniform_real<double>(0, 1);
			Point_3 _pt = ORIGIN_3 + (v0 * t + v1 * (1 - t));
			sample_pts_out.push_back(_pt);
		}

		return true;
	}
	else
		return false;
}

 bool comp_critical_area(const Facet* f, const Vector_3 centroid_vec_diff, const std::vector<double*>& tilt_settings, Polygon_with_holes_2_EE& critical_area)
{
	//std::cout << "comp critical area: " << f->plane() << std::endl;

	HalfEdgeConstCirculator _begin = f->facet_begin();
	HalfEdgeConstCirculator _end = _begin;
	std::vector<Polygon_EE> poly_vec, poly_centroid_vec;
	std::vector<Eigen::Quaternion<double> > q_list, q_list_inverse;
	std::vector<Plane_3> plane_vec;
	std::vector<std::vector<Point_3> > plane_pts_vec;
	for (int i = 0; i < tilt_settings.size(); ++i)
	{
		Polygon_EE poly, poly_centroid;
		poly_vec.push_back(poly);
		poly_centroid_vec.push_back(poly_centroid);
		q_list.push_back(
			getRotQ(tilt_settings[i][0], tilt_settings[i][1], 0));
		q_list_inverse.push_back(
			q_list[i].inverse());

		std::vector<Point_3> vec;
		plane_pts_vec.push_back(vec);
	}

	CGAL_For_all(_begin, _end)
	{
	 Point_3 pt = _begin->vertex()->point();

	// std::cout << "pt " << pt << std::endl;
	 Point_3 centroid_pt = pt + centroid_vec_diff;
	// std::cout << "pt + diff " << centroid_pt << std::endl;

	 EVector_3 ept1, ept2;
	 ept1 << pt[0], pt[1], pt[2];
	 ept2 << centroid_pt[0], centroid_pt[1], centroid_pt[2];

	 for (int i = 0; i < tilt_settings.size(); ++i)
	 {
	 	EVector_3 ept_q = q_list[i] * ept1;
	 	EVector_3 ept_q_centroid = q_list[i] * ept2;

	 //	std::cout << "rot supporting pt " << ept_q << std::endl;
	//	std::cout << "rot centroid pt " << ept_q_centroid << std::endl;

	 	poly_vec[i].push_back(Point_2_EE(ept_q[0], ept_q[1]));

	 	poly_centroid_vec[i].push_back(Point_2_EE(ept_q_centroid[0], ept_q_centroid[1]));

	 	plane_pts_vec[i].push_back(Point_3(ept_q_centroid[0], ept_q_centroid[1], ept_q_centroid[2]));
	 }
	}

	for (int i = 0; i < tilt_settings.size(); ++i)
	{
		//std::cout << "pt1: " << plane_pts_vec[i][0] << " pt2: " << plane_pts_vec[i][1] << " pt3: " << plane_pts_vec[i][2] << std::endl;
		Plane_3 plane(plane_pts_vec[i][0],plane_pts_vec[i][1], plane_pts_vec[i][2]);
		plane_vec.push_back(plane);
	}


	std::vector<Polygon_with_holes_2_EE> invt_polyI_vec;

	for (int i = 0; i < poly_vec.size(); i++)
	{
		std::vector<Polygon_with_holes_2_EE> polyI;
		std::list<Point_2_EE> all_polygon_pts;
		//TODO: change to if poly1 != poly2, poly1.reverse
		if (poly_vec[i].orientation() == -1)
			poly_vec[i].reverse_orientation();
		if (poly_centroid_vec[i].orientation() == -1)
			poly_centroid_vec[i].reverse_orientation();

		CGAL::intersection(poly_vec[i], poly_centroid_vec[i], std::back_inserter(polyI));

		if (polyI.size() > 0)
		{

			std::copy(polyI[0].outer_boundary().vertices_begin(),polyI[0].outer_boundary().vertices_end(),std::back_inserter(all_polygon_pts));
			Plane_3 plane = plane_vec[i];
			Polygon_EE _poly;
			for (std::list<Point_2_EE>::const_iterator pit = all_polygon_pts.begin(); pit != all_polygon_pts.end(); pit++)
			{
				//project back to the supporting plane
				Vector_3 projected_pt = ProjectXY2Plane<Point_2_EE, Vector_3>(*pit, plane);
				//tranform back to initial plane
				EVector_3 ept;
				ept << projected_pt[0], projected_pt[1], projected_pt[2];
				EVector_3 transformed_pt = q_list_inverse[i] * ept;
				_poly.push_back(Point_2_EE(transformed_pt[0], transformed_pt[1]));

				//======= debug zone =====================================

				//std::cout << " projected to plane: " << plane << std::endl;
				//std::cout << "point before projected " << *pit << std::endl;
				//std::cout << "projected pt " << projected_pt << std::endl;
				//std::cout << " inversely tranformed pt " << transformed_pt << std::endl;

				//======= debug zone end =================================


			}
			if (_poly.orientation() == -1)
				_poly.reverse_orientation();

			invt_polyI_vec.push_back(Polygon_with_holes_2_EE(_poly));
			}
		else
		{
			return false;
			//std::cout << "Warning: disjoint projections " << std::endl;
		}
	}





	std::list<Polygon_with_holes_2_EE> result_vec;
	CGAL::intersection(invt_polyI_vec.begin(), invt_polyI_vec.end(), std::back_inserter(result_vec));
	// =========================== Debug Zone ===========

	 //std::cout << "intersection size: " << result_vec.size() << std::endl;

	// ============================Debug Zone End =======
	if (result_vec.size() == 0)
		return false;
	else
	{
	   critical_area = result_vec.back();
	   return true;
	}

}

 void facet_to_polygon(const Facet* f, Polygon_EE& poly_ee)
{
	HalfEdgeConstCirculator _begin = f->facet_begin();
	HalfEdgeConstCirculator _end = _begin;
	//Polygon_EE poly;
	CGAL_For_all(_begin, _end)
	{
	 //std::cout << _begin->vertex()->point() << std::endl;
	 poly_ee.push_back(Point_2_EE(_begin->vertex()->point()[0], _begin->vertex()->point()[1]));
	}
	if (poly_ee.orientation() == -1)
		poly_ee.reverse_orientation();

};

bool contact_manifold_dir(const Facet* f1, const Facet* f2, std::vector<Point_3>& manifold_out){
	//assuming f1 and f2 are parallel.
	HalfEdgeConstCirculator _begin = f2->facet_begin(); //5, Jan, change f1->facet_begin() to f2->facet_begin();
	//vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv

	//std::cout << "distance : " << CGAL::squared_distance(f1->plane(), _begin->vertex()->point()) << std::endl;
	//std::cout << "plane 1 " << f1->plane() << std::endl;
    //GEOIO::print_facet(f1);
	//std::cout << "plane 2 " << f2->plane() << std::endl;
    //GEOIO::print_facet(f2);

	//^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^ Debug Zone ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
	if (CGAL::squared_distance(f1->plane(),  _begin->vertex()->point()) < 2)
	{
        Vector_3* projection_direction;
        int i, j;
        get_projection_direction(f1, projection_direction, i, j);
        Polygon_EE poly1, poly2;

		facet_to_polygon_pro(f1, i, j, poly1);
		facet_to_polygon_pro(f2, i, j, poly2);

		if (poly1.orientation() != poly2.orientation())
			poly1.reverse_orientation();
		std::list<Point_2_EE> all_polygon_pts;
		std::list<Polygon_with_holes_2_EE> polyI;

		//vvvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvv
		//project to one of the planes.
		//std::cout << "poly 1 " << poly1 << std::endl;
		//std::cout << "poly 2 " << poly2 << std::endl;
		//^^^^^^^^^^^^^^^^^^^^^^^^^ Debug Zone ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

		CGAL::intersection(poly1, poly2, std::back_inserter(polyI));
		std::list<Polygon_with_holes_2_EE>::iterator lit = polyI.begin();

		//vvvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvv
		//std::cout << "poly intersection size " <<  polyI.size() << std::endl;
		//^^^^^^^^^^^^^^^^^^^^^^^^^ Debug Zone ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

		//REVIEW: Intersection error, sometimes will include duplicate poitns. Tempo Fix: round double to float.
		for(lit; lit!=polyI.end(); ++lit)
		{
		 	std::copy(lit->outer_boundary().vertices_begin(),lit->outer_boundary().vertices_end(),std::back_inserter(all_polygon_pts));
		}
		//std::cout << "all point pts size: " << all_polygon_pts.size() << std::endl;
		for (std::list<Point_2_EE>::iterator it = all_polygon_pts.begin(); it != all_polygon_pts.end(); ++it)
		{
			//std::cout << "point: " << *it << " projection_direction: " << *projection_direction  << std::endl;
			//++count;
			//if (count != 2)
			manifold_out.push_back(project_2dpt_to_plane<Point_2_EE, Point_3>(*it, projection_direction, f1->plane()));
			/*
			f1.push_back(
				ProjectXY2Plane<Point_2_EE, Vector_3>(*it, co)
			);
			*/
		}

	}
	else
		return false;

	if (manifold_out.size() == 0)
		return false;
	else
		return true;
}
template<typename PT, typename RET>
RET project_2dpt_to_plane(const PT& pt2d, const Vector_3* dir, const Plane_3& plane)
{
	double i = CGAL::to_double(pt2d[0]);
	double j = CGAL::to_double(pt2d[1]);

    Point_3 q_pt = plane.projection(Point_3(0, 0, 0));

    //Point_3 q_pt = plane.point(); //not reliable. plane: 0 1.74083e-13 -477.75 2627.62 random point in plane 0 -1.50941e+16 0
	double x,y,z;
	//std::cout << " *dir " << *dir << "  XY_DIR " << XY_DIR << (*dir == XY_DIR)  << "i: " << i << " j: " << j << std::endl;
	if (*dir == XY_DIR)
	{

		x = i; y = j; z = 0;
	}
	else if (*dir == YZ_DIR)
	{
		x = 0; y = i; z = j;
	}
	else
	{
		x = i; y = 0; z = j;
	}

	Point_3 p(x, y, z);
	Point_3 r = p + (((q_pt - p) * (*dir))/(*dir * (*dir))) * (*dir);

    /*
    if (r[2] == 0){
        std::cout << "2d point " << pt2d << std::endl;
        std::cout << " plane: " << plane << std::endl;
        std::cout << "random point in plane " << q_pt << std::endl;
        std::cout << " direction " << *dir << std::endl;
        std::cout << "projected point: " << r << std::endl;;
    }
    */


	return RET(r[0], r[1], r[2]);
}

 bool contact_manifold(const Facet* f1, const Facet*f2, std::vector<Point_3>& manifold_out)
{
	Plane_3 contact_plane = f1->plane();
	Polygon_EE poly_1, poly_2;
	facet_to_polygon(f1, poly_1);
	facet_to_polygon(f2, poly_2);


	std::list<Point_2_EE> all_polygon_pts;
	std::list<Polygon_with_holes_2_EE> polyI;

	//std::cout << "poly_1 " << poly_1 << " ori " << poly_1.orientation() << " simple:  "<< poly_1.is_simple() << " convex: " << poly_1.is_convex() << std::endl;
    //std::cout << "poly_2 " << poly_2 << "ori " << poly_2.orientation() << " simple: " << poly_2.is_simple() << " convex: " << poly_2.is_convex() <<  std::endl;


	CGAL::intersection(poly_1, poly_2, std::back_inserter(polyI));


	std::list<Polygon_with_holes_2_EE>::iterator lit = polyI.begin();

	//std::cout << "test -- " << std::endl;
	for(lit; lit!=polyI.end(); ++lit)
  	{
     std::copy(lit->outer_boundary().vertices_begin(),lit->outer_boundary().vertices_end(),std::back_inserter(all_polygon_pts));
  	}

  	//cacluate vector3 and return
  	for (std::list<Point_2_EE>::iterator it = all_polygon_pts.begin(); it != all_polygon_pts.end(); ++it)
  	{
  		//std::cout << "test ++ " << std::endl;
  		manifold_out.push_back(ProjectXY2Plane<Point_2_EE, Point_3>(*it, contact_plane));

  	}
  	//sometimes it will be 5 contacting points.
	if (manifold_out.size() == 0)
		return false;
	else
  		return true;

}


bool contact_manifold_dir(const Facet* f1, const Facet*f2, std::vector<Point_3>& manifold_out, std::vector<Point_3>& uncovered_points_out)
{
    //assuming f1 and f2 are parallel.
	HalfEdgeConstCirculator _begin = f2->facet_begin(); //5, Jan, change f1->facet_begin() to f2->facet_begin();
	//vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
    /*
	std::cout << "distance : " << CGAL::squared_distance(f1->plane(), _begin->vertex()->point()) << std::endl;
	std::cout << "plane 1 " << f1->plane() << std::endl;
    print_facet::GEOIO(f1);
	std::cout << "plane 2 " << f2->plane() << std::endl;
    GEOIO::print_facet(f2);
    */
	//^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^ Debug Zone ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

	if (CGAL::squared_distance(f1->plane(),  _begin->vertex()->point()) < 2)
	{
		Vector_3 normal = (f1->plane()).orthogonal_vector(); //TODO: replace with GEOUTIL::get_projection_direction
		Vector_3* projection_direction;
		int i,j;
		//vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
        /*
        std::cout << f1->plane() << " normal: " << normal << "  " << std::endl;
        std::cout << f2->plane() << "  " << std::endl;
		std::cout << " XY_DIR " << std::fabs(normal * XY_DIR) << std::endl;
        std::cout << " YZ_DIR " << std::fabs(normal * YZ_DIR) << std::endl;
        std::cout << " XZ_DIR " << std::fabs(normal * XZ_DIR) << std::endl;
		//std::cout << " YZ_DIR " << normal * YZ_DIR << " !=? " << (normal * YZ_DIR != 0) << std::endl;
		//std::cout << " XZ_DIR " << normal * XZ_DIR << " !=? " << (normal * XZ_DIR != 0) << std::endl;
        */
		//^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^ Debug Zone ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

		if (std::fabs(normal * XY_DIR) > 1)
		{
			projection_direction = &XY_DIR;
			i = 0; j=1;
		}
		else if (std::fabs(normal * YZ_DIR) > 1)
		{
			projection_direction = &YZ_DIR;
			i=1; j=2;
		}
		else
		{
			projection_direction = &XZ_DIR;
			i=0; j=2;
		}

		Polygon_EE poly1, poly2;

		facet_to_polygon_pro(f1, i, j, poly1);
		facet_to_polygon_pro(f2, i, j, poly2);

		if (poly1.orientation() != poly2.orientation())
			poly1.reverse_orientation();

		std::list<Point_2_EE> all_polygon_pts;
		std::list<Polygon_with_holes_2_EE> polyI;

		//vvvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvv
		//project to one of the planes.
        /*
		std::cout << "poly 1 " << poly1 << std::endl;
		std::cout << "poly 2 " << poly2 << std::endl;
        */
		//^^^^^^^^^^^^^^^^^^^^^^^^^ Debug Zone ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

		CGAL::intersection(poly1, poly2, std::back_inserter(polyI));
		std::list<Polygon_with_holes_2_EE>::iterator lit = polyI.begin();

		//vvvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvv
        /*
		std::cout << "poly intersection size " <<  polyI.size() << std::endl;
        */
		//^^^^^^^^^^^^^^^^^^^^^^^^^ Debug Zone ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

		//REVIEW: Intersection error, sometimes will include duplicate poitns. Tempo Fix: round double to float.
        double test_radius = 2;
		for(lit; lit!=polyI.end(); ++lit)
		{
		 	std::copy(lit->outer_boundary().vertices_begin(),lit->outer_boundary().vertices_end(),std::back_inserter(all_polygon_pts));
            Polygon_EE& poly_test = lit->outer_boundary();

            //Polygon_CS_EE poly_hole_o;

            //offset_polygon(poly_test, test_radius, poly_hole_o);


            for (int i = 0; i < poly1.size(); ++i){
                if (
                    CGAL::bounded_side_2(poly_test.vertices_begin(), poly_test.vertices_end(), poly1[i], Kernel_EE())== CGAL::ON_UNBOUNDED_SIDE
                    )
                {
                    uncovered_points_out.push_back(project_2dpt_to_plane<Point_2_EE, Point_3>(poly1[i], projection_direction, f1->plane()));
                }
            }
    	}
        //find uncover points for poly1(supported polygons).





		//std::cout << "all point pts size: " << all_polygon_pts.size() << std::endl;
		for (std::list<Point_2_EE>::iterator it = all_polygon_pts.begin(); it != all_polygon_pts.end(); ++it)
		{
			//std::cout << "point: " << *it << " projection_direction: " << *projection_direction  << std::endl;
			//++count;
			//if (count != 2)
			manifold_out.push_back(project_2dpt_to_plane<Point_2_EE, Point_3>(*it, projection_direction, f1->plane()));
			/*
			f1.push_back(
				ProjectXY2Plane<Point_2_EE, Vector_3>(*it, co)
			);
			*/
		}

	}
	else
		return false;

	if (manifold_out.size() == 0)
		return false;
	else
		return true;

}

bool find_adjustment_direction_vectors(const std::vector<Point_3>& weak_pt_v, const Facet* spted_f, const Vector_3& spted_f_normal, const Facet* spting_f, std::vector<Vector_3>& dir_vec_vo)
{
    Polygon_EE spting_poly_o, spted_poly_o;

    facet_to_polygon_pro(spting_f, 0, 1, spting_poly_o); //project to XY-plane
    ptv_to_polygon_pro(weak_pt_v, 0, 1, spted_poly_o);

    int dir[] = {-1, -1};
    for (int i = 0; i < weak_pt_v.size(); ++i)
    {
        Polygon_EE ray_poly_s; // Using degerateed polygon to represent the ray, which is for the convience of intersecting.
        ray_poly_s.push_back(spted_poly_o[i]);
        ray_poly_s.push_back(spted_poly_o[i] + far_south);
        ray_poly_s.push_back(spted_poly_o[i] + far_south_epi);
        if (CGAL::do_intersect(ray_poly_s, spting_poly_o))
        {
            if (dir[1] == -1)
                dir[1] = 2;
            else if (dir[1] == -2)
                return false;
        }

        Polygon_EE ray_poly_n; // Using degerateed polygon to represent the ray, which is for the convience of intersecting.
        ray_poly_n.push_back(spted_poly_o[i]);
        ray_poly_n.push_back(spted_poly_o[i] + far_north);
        ray_poly_n.push_back(spted_poly_o[i] + far_north_epi);
        if (CGAL::do_intersect(ray_poly_n, spting_poly_o))
        {
            if (dir[1] == -1)
                dir[1] = -2;
            else if (dir[1] == 2)
                return false;
        }

        Polygon_EE ray_poly_w; // Using degerateed polygon to represent the ray, which is for the convience of intersecting.
        ray_poly_w.push_back(spted_poly_o[i]);
        ray_poly_w.push_back(spted_poly_o[i] + far_west);
        ray_poly_w.push_back(spted_poly_o[i] + far_west_epi);
        if (CGAL::do_intersect(ray_poly_w, spting_poly_o))
        {
            if (dir[0] == -1)
                dir[0] = 2;
            else if (dir[0] == -2)
                return false;
        }

        Polygon_EE ray_poly_e; // Using degerateed polygon to represent the ray, which is for the convience of intersecting.
        ray_poly_e.push_back(spted_poly_o[i]);
        ray_poly_e.push_back(spted_poly_o[i] + far_east);
        ray_poly_e.push_back(spted_poly_o[i] + far_east_epi);
        if (CGAL::do_intersect(ray_poly_e, spting_poly_o))
        {
            if (dir[0] == -1)
                dir[0] = -2;
            else if (dir[0] == 2)
                return false;
        }
    }
    if (dir[0] == -1 && dir[1] == -1)
        return false;
       Vector_3 v_horizatonal(0, 0, 0);
       Vector_3 v_vertical(0, 0, 0);
      // std::cout << "Direction 1: " << XY_DIR << "  spted_f_normal " << spted_f_normal;
	   Quaternion Q1 = computeQ_func(-XY_DIR, spted_f_normal);
       Matrix rot = Q1.matrix();
        if (dir[0] == 2)
        {
            //go to west
            EVector_3 v = rot * west;
            //v = west;
            v_horizatonal = Vector_3(v[0], v[1], v[2]);
            //dir_vec_vo.push_back(Vector_3(v[0], v[1], v[2]));
            //std::cout << "west after rotate: " << v_horizatonal << std::endl;

        }
        else
        if (dir[0] == -2)
        {
            EVector_3 v = rot * east;
            //v = east;
            v_horizatonal = Vector_3(v[0], v[1], v[2]);
        //    std::cout << "east after rotate: " << v_horizatonal << std::endl;
        }
        if (dir[1] == 2)
        {

            EVector_3 v = rot * south;
            //v = south;
            v_vertical = Vector_3(v[0], v[1], v[2]);
        //    std::cout << "south after rotate: " << v_vertical << std::endl;
        }
        else if (dir[1] == -2)
        {
            EVector_3 v = rot * north;
            //v = north;
            v_vertical = Vector_3(v[0], v[1], v[2]);
        //    std::cout << "north after rotate: " << v_vertical << std::endl;
        }
        Vector_3 _v = v_horizatonal + v_vertical;
        //std::cout << "adjusted vector " << v_horizatonal << "  " << " vertical " << v_vertical << " sqrt " << sqrt(_v *_v) << std::endl;
        dir_vec_vo.push_back(_v/sqrt(_v*_v));
        dir_vec_vo.push_back(v_horizatonal);
        dir_vec_vo.push_back(v_vertical);
        return true;
}

void maximum_radius_contact(const Point_3& centroid, const std::vector<Point_3>& manifold, float& radius_o)
{
//    std::cout << "radius manifold size " << std::endl;
//    std::cout << manifold.size() << std::endl;
//    std::cout << manifold[0] << "  " << manifold[1] << "  " << manifold[2] << std::endl;
    Plane_3 plane(manifold[0], manifold[1], manifold[2]);
    Point_3 cop = plane.projection(centroid);
    int last_idx;
    float min_distance = 999999;
    float _distance;
    for (int i = 0; i < manifold.size(); ++i)
    {
        if (manifold.size() == i+1)
        {
            last_idx = 0;
        }
        else
            last_idx = i + 1;

//        std::cout << "manifold i " << i << "  " << manifold[i] << std::endl;
//        std::cout << "manifold last idx " << last_idx << "  " << manifold[last_idx] << std::endl;
//        std::cout << "cop: " << cop << std::endl;
        Segment_3 seg(manifold[i], manifold[last_idx]);

        _distance = CGAL::squared_distance(seg, cop);
//        std::cout << "_distance " << _distance << std::endl;

        if (min_distance > _distance)
        {
            min_distance = _distance;
        }

    }

    radius_o = min_distance;
//    std::cout << "radius_o " << radius_o << std::endl;
}

void sample_points_inside_polygon_with_holes(const Polygon_with_holes_2_EE& poly_hole, const Plane_3& plane, int number_of_pts, std::list<Point_3>& points_in_poly)
{

  CONS_TRI_2_EE tri;
 // TRI_2 tri;
  std::vector<T3> triangle_list;

  tri.insert(poly_hole.outer_boundary().vertices_begin(), poly_hole.outer_boundary().vertices_end());
  Polygon_with_holes_2_EE::Hole_const_iterator _begin =  poly_hole.holes_begin();

  CGAL_For_all(_begin, poly_hole.holes_end())
  {
      tri.insert_constraint(_begin->vertices_begin(), _begin->vertices_end(), true);
      //for each hole, add additional constraint to remove all the triangles inside the hole.
      Polygon_EE::Vertex_const_iterator _vertex_it = _begin->vertices_begin();
      Point_2_EE _pt1 = *_vertex_it;
      _vertex_it += 2;
      if (_vertex_it != _begin->vertices_end()) //if the size of hole > 3;
      {
        Point_2_EE _pt2 = _pt1 + (*_vertex_it - _pt1) * .5;
        _vertex_it = _begin->vertices_begin();
        CGAL_For_all(_vertex_it, _begin->vertices_end())
        {
            tri.insert_constraint(_pt2, *_vertex_it);
        }
      }

    //   double x, y;
    //   x = 0; y = 0;
    //   int counter = 0;
    //   CGAL_For_all(_vertex_it, _begin->vertices_end())
    //   {
    //       x += CGAL::to_double(_vertex_it->hx());
    //       y += CGAL::to_double(_vertex_it->hy());
    //       ++counter;
    //   }
    //   Point_2_EE center(x/counter, y/counter);


  }
  CONS_TRI_2_EE::Finite_faces_iterator s = tri.finite_faces_begin();
  std::vector<double> weights;
  CGAL_For_all(s, tri.finite_faces_end())
  {
    //Debug Zone =========================================================
 //  	std::cout << " vertex: " << s->vertex(0)->point() << std::endl;
 //  	std::cout << "projected back " << plane.to_3d(s->vertex(0)->point()) << std::endl;
 //  	std::cout << "project back using GEOUTIL" << ProjectXY2Plane<Point_2>(s->vertex(0)->point(), plane) << std::endl;
 //  	std::cout << "triagulation " << *s << std::endl;
    //Debug Zone End =====================================================
    T3 _tri
    (
    ProjectXY2Plane<Point_2_EE, Point_3>(s->vertex(0)->point(), plane), ProjectXY2Plane<Point_2_EE, Point_3>(s->vertex(1)->point(), plane), ProjectXY2Plane<Point_2_EE, Point_3>(s->vertex(2)->point(), plane)
    );
    triangle_list.push_back(_tri);
    weights.push_back(_tri.squared_area());
    //weights.push_back(2.1);
  }
  boost::random::discrete_distribution<> dist(weights.begin(), weights.end());
  int count[triangle_list.size()];
  std::fill(count, count + triangle_list.size(), 0);
  for (int i = 0; i < number_of_pts; ++i){
    int index = dist(rng);
    count[index] ++;
  }
  for (int i = 0; i < triangle_list.size(); ++i) {
    if (count[i] > 0)
     CGAL::cpp11::copy_n(Point_generator(triangle_list[i]), count[i], std::back_inserter(points_in_poly));
  }
}

bool sample_from_plausible_area_side(const Facet* base_f, const Facet* side_f, const double& radius, Vector_3& cop_side_base, int num_of_sampled_points, std::list<Point_3>& sampled_pt_lo){
    Polygon_EE poly_o;

	if (!inset_polygon(base_f, radius, poly_o))
		return false;
	Plane_3 base_p = base_f->plane();
	HalfEdgeConstCirculator hc = side_f->facet_begin();
	HalfEdgeConstCirculator he = hc;
	Polygon_EE side_base_segment;
    Point_3 _pt1, _pt2;
    float _pt1_dis = 1e4;
    float _pt2_dis = 1e4;
    bool _flag = false;
	CGAL_For_all(hc, he){
		Point_3 cpt = (hc->vertex())->point() + cop_side_base;
        //TODO: due to rounding errors of has_on function, have to use the epsilon-check.
        //ASSERT: side_f is touching base_f or of the same object that touches base_f
        float to_plane_dis = CGAL::squared_distance(base_p, cpt);
//        std::cout << "hc point: " << (hc->vertex())->point() << " cop side base: " << cop_side_base << std::endl;
//        std::cout << to_plane_dis << " base_p: " << base_p << " cpt: " << cpt << std::endl;
//        std::cout << "cp point " << cpt << "  hc point " << (hc->vertex())->point() << " to plane dis " << to_plane_dis << std::endl;
        if (to_plane_dis < _pt1_dis){
            if (_flag){
                _pt2 = _pt1;
                _pt2_dis = _pt1_dis;
            }
            _pt1 = cpt;
            _pt1_dis = to_plane_dis;
        }
        else if (to_plane_dis < _pt2_dis){
            _flag = true;
            _pt2 = cpt;
            _pt2_dis = to_plane_dis;
//            std::cout << "_pt2 assigned " << _pt2 << std::endl;
        }
	}
//    std::cout << "_pt1 " << _pt1 << "  " << " _pt2 " << _pt2 << std::endl;
    _pt1 = base_f->plane().projection(_pt1);
    _pt2 = base_f->plane().projection(_pt2);
//    std::cout << "pt1 " << _pt1 << "  pt2 " << _pt2 << std::endl;
    //Assert orthongoal to the base surface
    side_base_segment.push_back(Point_2_EE((float)_pt1[0], (float)_pt1[1]));
    side_base_segment.push_back(Point_2_EE((float)_pt2[0], (float)_pt2[1]));

//    std::cout << "base f plane " << base_f->plane() << std::endl;
//    std::cout << "side f plane " << side_f->plane() << std::endl;
//    std::cout <<"side_base_segement: " << side_base_segment << std::endl;

 	// create a dummy point for the convenience of intersection. just make it a polygon. TODO: need to project the dummy point to the line segment later. Given that the additional number is very small, this may not be necessary
	if (side_base_segment.size() <= 1){
		return false; //when side_F is not touching base_f
	}
	side_base_segment.push_back(Point_2_EE(_pt1[0] + 1e-5, _pt1[1] + 1e-5));
	if (side_base_segment.orientation() == -1)
		side_base_segment.reverse_orientation();

	std::vector<Polygon_with_holes_2_EE> polyI;
	CGAL::intersection(side_base_segment, poly_o, std::back_inserter(polyI));
	//vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
	// std::cout << "poly " << poly_o << std::endl;
	// std::cout << "side segment " <<  side_base_segment << std::endl;
	// std::cout << "intersection size: " << polyI.size() << std::endl;
	//^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
	if (polyI.size() > 0){
		Polygon_EE int_segment = (polyI.front()).outer_boundary();
	 	Vector_3 v0 = ProjectXY2Plane<Point_2_EE, Vector_3>(int_segment[0], base_p);
		Vector_3 v1 = ProjectXY2Plane<Point_2_EE, Vector_3>(int_segment[1], base_p);
		for (int i = 0; i < num_of_sampled_points; ++i){
			// sample a point on this segment.
			double t = random.uniform_real<double>(0, 1);
			Point_3 _pt = ORIGIN_3 + (v0 * t + v1 * (1 - t));
			sampled_pt_lo.push_back(_pt);
		}

		return true;
	}
	else
		return false;
}

};
