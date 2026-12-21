#include "GeoIO.h"

namespace GEOIO
{

    void gen_contact_info_off(std::list<ContactInfoPtr>& contact_info_list, std::string file_dir)
    {
    	std::vector<std::vector<Point_3> > _contact_surface_vec_vec;
    	for(std::list<ContactInfoPtr>::iterator cit = contact_info_list.begin(); cit != contact_info_list.end(); ++cit)
    	{
    		// Create polyhedron
    		std::vector<Point_3> _contact_surface_vec;
    		for (int i = 0; i < ((*cit)->manifold).size(); ++i)
    		{

    			_contact_surface_vec.push_back(((*cit)->manifold)[i]);
    		}
    		_contact_surface_vec_vec.push_back(_contact_surface_vec);
    	}
    	std::ofstream OFF_file;
    	OFF_file.open(file_dir.c_str());
    	gen_geomview_off<Point_3>(_contact_surface_vec_vec, OFF_file, 3);

    }

    void print_facet(const Facet*& f)
    {
    	HalfEdgeConstCirculator _begin = f->facet_begin();
    	HalfEdgeConstCirculator _end = _begin;
    	std::cout << "facet vertices: " << std::endl;
    	CGAL_For_all(_begin, _end)
    	{
    		std::cout << _begin->vertex()->point() << std::endl;
    	}

    }

}
