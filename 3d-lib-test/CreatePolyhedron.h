#ifndef CREATEPOLYHEDRON_H
#define CREATEPOLYHEDRON_H



#include <CGAL/Polyhedron_incremental_builder_3.h>

// A modifier creating a triangle with the incremental builder.
template <class HDS>
class CreatePolyhedron : public CGAL::Modifier_base<HDS>
{
public:
std::list<std::list<Point_3> > contact_surfaces;
CreatePolyhedron(const std::list<std::list<Point_3> >& contact_surfaces)
{
    this->contact_surfaces = contact_surfaces;
}

void operator() (HDS& hds) {
				
}
};
#endif
