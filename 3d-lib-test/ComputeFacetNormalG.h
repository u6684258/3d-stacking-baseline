#ifndef _SMESHLIB_OPERATIONS_COMPUTEFACETNORMALG_H_
#define _SMESHLIB_OPERATIONS_COMPUTEFACETNORMALG_H_

namespace SMeshLib   {
namespace Operations {
;

// The ComputeFacetNormal is a functor (delegate) to compute the normal of a facet in CGAL::Polyhdeon_3.
// ComputeFacetNormal is thread-safe.
// TPolyhedron is a type of CGAL::Polyhdeon_3.
template<class TPolyhedron>
struct ComputeFacetNormalG
{
public:

	// Redefine types from TPolyhedron for convenience.
	typedef typename TPolyhedron::Facet                 Facet;
	typedef typename TPolyhedron::Halfedge_const_handle HalfedgeConstHandle;
//	typedef typename TPolyhedron::Traits::Point_3       Point_3;
//	typedef typename TPolyhedron::Traits::Vector_3      Vector_3;

public:
	Point_3 centroid_pt;
	ComputeFacetNormalG(Point_3 centroid_pt)
	{
		this->centroid_pt = centroid_pt;
	}
	// Compute normal of the given facet.
	// Facet can be triangle, quadrilateral or a polygon as long as its planar.
	// Use first three vertices to compute the normal.

	// Normal should follow the direction of the gravity
	inline Vector_3 operator() (const Facet& f) const
	{
		HalfedgeConstHandle h  = f.halfedge();
		Point_3              p1 = h->vertex()->point();
		Point_3              p2 = h->next()->vertex()->point();
		Point_3              p3 = h->next()->next()->vertex()->point();
		Vector_3             n  = CGAL::cross_product(p2-p1, p3-p1);

		Point_3 proj = (f.plane()).projection(centroid_pt);
		Vector_3 n1(centroid_pt[0] - proj[0], centroid_pt[1] - proj[1] , centroid_pt[2] - proj[2]);

		if (n * n1 > 0)
			// normal is pointing in the opposite direction of the direction pointing to the centroid.
			return -n / std::sqrt(n*n);
		else
			return (n/std::sqrt(n*n));
	}

};

};	// End namespace Operations.
};	// End namespace SMeshLib.

#endif // _SMESHLIB_OPERATIONS_COMPUTEFACETNORMAL_H_
