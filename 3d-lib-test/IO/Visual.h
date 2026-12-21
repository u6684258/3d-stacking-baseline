#ifndef VISUAL_H
#define VISUAL_H
#ifndef Block_3_H
#include "../Block_3.h"
#endif
#include <CGAL/IO/Geomview_stream.h>
#include <CGAL/IO/Polyhedron_geomview_ostream.h>
#include <CGAL/Sphere_3.h>
#ifndef WEAKSPOT_H
#include "../globstan/Weakspot.h"
#endif
#ifndef PWREGION_H
#include "../globstan/PWRegion.h"
#endif

namespace VISUAL
{

    typedef CGAL::Geomview_stream GVS;
    typedef  CGAL::Sphere_3<Kernel> Sphere;


    void visualize_blocks(std::list<Block_3*>& block_l, bool show_last=false);
    void visualize_facets(std::list<const Facet*>& facet_l);
    void visualize_blocks_pts(std::list<Block_3*>& block_vec, std::vector<Point_3>& pts);
    void visualize_blocks_pwregion(std::list<Block_3*>& block_vec, std::list<PWRegion>& regions);
    void visualize_adjustment(std::list<Block_3*>& block_vec, std::list<PWRegion>& regions, Block_3* block, const Vector_3& adjustment);



}


#endif
