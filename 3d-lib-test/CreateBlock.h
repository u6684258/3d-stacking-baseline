#ifndef CREATEBLOCK_H
#define CREATEBLOCK_H


#include <CGAL/Polyhedron_incremental_builder_3.h>

// A modifier creating a triangle with the incremental builder.
template <class HDS>
class CreateBlock : public CGAL::Modifier_base<HDS>
{
public:
double w, l, h;
double r;
CreateBlock(){
}
CreateBlock(double w, double l, double h) : w(w), l(l), h(h){
}

void operator() (HDS& hds) {
					// Postcondition: hds is a valid polyhedral surface.
					CGAL::Polyhedron_incremental_builder_3<HDS> B(hds, true);
					typedef typename HDS::Vertex Vertex;
					typedef typename Vertex::Point Point;

					B.begin_surface(8,6,24);
					B.add_vertex( Point( -w/2, -l/2, 0));         //accomodate gazebo coordinate system. otherwise translvec will be wrong.
					B.add_vertex( Point( -w/2, l/2, 0));
					B.add_vertex( Point( w/2, l/2, 0));
					B.add_vertex( Point( w/2, -l/2, 0));

					B.add_vertex( Point( -w/2, -l/2, h));
					B.add_vertex( Point( -w/2, l/2, h));
					B.add_vertex( Point( w/2, l/2, h));
					B.add_vertex( Point( w/2, -l/2, h));


					B.begin_facet();
					B.add_vertex_to_facet( 0);
					B.add_vertex_to_facet( 1);
					B.add_vertex_to_facet( 2);
					B.add_vertex_to_facet( 3);
					B.end_facet();

					B.begin_facet();
					B.add_vertex_to_facet( 5);
					B.add_vertex_to_facet( 4);
					B.add_vertex_to_facet( 7);
					B.add_vertex_to_facet( 6);
					B.end_facet();

					B.begin_facet();
					B.add_vertex_to_facet(1);
					B.add_vertex_to_facet(0);
					B.add_vertex_to_facet(4);
					B.add_vertex_to_facet(5);
					B.end_facet();


					B.begin_facet();
					B.add_vertex_to_facet(3);
					B.add_vertex_to_facet(2);
					B.add_vertex_to_facet(6);
					B.add_vertex_to_facet(7);
					B.end_facet();

					B.begin_facet();

					B.add_vertex_to_facet(2);
					B.add_vertex_to_facet(1);
					B.add_vertex_to_facet(5);
					B.add_vertex_to_facet(6);
					B.end_facet();

					B.begin_facet();
					B.add_vertex_to_facet(0);
					B.add_vertex_to_facet(3);
					B.add_vertex_to_facet(7);
					B.add_vertex_to_facet(4);
					B.end_facet();

					B.end_surface();
}
};
#endif
