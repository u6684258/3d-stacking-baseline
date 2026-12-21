#ifndef CREATEOBJECT_H
#define CREATEOBJECT_H
#ifndef BASIC_TYPES_H
#include "basic.h"
#endif
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Polygon_2.h>
#include <CGAL/Simple_cartesian.h>
#include <CGAL/Polyhedron_incremental_builder_3.h>
#include <CGAL/Polyhedron_3.h>

#include <CGAL/Aff_transformation_3.h>

#include "CreateBlock.h"
#include "CreateCylinder.h"
#include "CreateBottle.h"


typedef Polyhedron::HalfedgeDS HalfedgeDS;


struct Plane_equation {
    template <class Facet>
    typename Facet::Plane_3 operator()( Facet& f) {
        typename Facet::Halfedge_handle h = f.halfedge();
        typedef typename Facet::Plane_3  Plane;
        return Plane( h->vertex()->point(),
                      h->next()->vertex()->point(),
                      h->next()->next()->vertex()->point());
    }
};


class CreateObject {

	public:
		//create a block by its dimensions
		static Polyhedron CrBlock(double w, double l, double h);
        static Polyhedron CrCylinder(double r, double h);
        static Polyhedron CrBottle(double w, double l, double h, double tw, double tl, double th);
        /*

		static Polyhedron  CrBlock(double w, double l, double h, Pose& p);
        */

};

#endif
