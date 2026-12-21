#ifndef STABILITY_ANALYSIS_H
#define STABILITY_ANALYSIS_H

#ifndef BASIC_TYPES_H
#include "basic.h"
#endif

#include <list> 
#include <CGAL/Polygon_2_algorithms.h>
#include <CGAL/convex_hull_2.h>
#include <CGAL/intersections.h>
#include <CGAL/Boolean_set_operations_2.h>

#include "Block_3.h"
#include "GeoUtil.h"


struct StabilityAnalysis
{





	public:
	
	bool is_local_stable_cnx(Block_3* block, std::list<Facet*> suppFacets)
	{	
		/**
		 when there are multiple facets, calculate the convex hull
		**/
		return false;
	}

	bool is_local_stable(Block_3* block, const Facet* facet, const Facet* suppFacet)
	{
		
		Point_3 centroid = block->comp_centroid();

	
		Point_2_EE centroid_proj(centroid[0], centroid[1]);

		Polygon_EE poly, poly_supp;
		
		GEOUTIL::facet_to_polygon(facet, poly);

		GEOUTIL::facet_to_polygon(suppFacet, poly_supp);

		std::list<Point_2_EE> all_polygon_pts, convex_hull_pts;
		std::list<Polygon_with_holes_2_EE> polyI;

	
		CGAL::intersection(poly, poly_supp, std::back_inserter(polyI)); 

		typedef std::list<Polygon_with_holes_2_EE>::iterator LIT;

		for(LIT lit = polyI.begin(); lit!=polyI.end(); lit++)
	  	{
		 //convex hull
		  	std::copy(lit->outer_boundary().vertices_begin(),lit->outer_boundary().vertices_end(),std::back_inserter(all_polygon_pts));
	  	}


  	    CGAL::convex_hull_2(all_polygon_pts.begin(), all_polygon_pts.end(), std::back_inserter(convex_hull_pts));
  	    Polygon_EE poly_convex(convex_hull_pts.begin(), convex_hull_pts.end());
		
  	    
  	    if (poly_convex.bounded_side(centroid_proj) == 1)
  	    {	
  	    	//std::cout << " do intersection stable" << std::endl;
  	    	return true;
  	    }
  	    //std::cout << " do intersection unstable" << std::endl;
		return false;	

	}

	

};
#endif