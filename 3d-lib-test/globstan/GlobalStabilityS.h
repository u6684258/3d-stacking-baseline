#ifndef GLOBAL_STABILITY_S_H
#define GLOBAL_STABILITY_S_H

#ifndef BASIC_TYPES_H
#include "../basic.h"
#endif
#ifndef BLOCK_3_H
#include "../Block_3.h"
#endif

#ifndef _SMESHLIB_OPERATIONS_COMPUTEFACETNORMALG_H_
#include "../ComputeFacetNormalG.h"
#endif

#ifndef _SMESHLIB_PROPERTYMAP_H_
#include "../PropertyMap.h"
#endif

#include <iostream>
#include <CGAL/basic.h>
#include <CGAL/QP_models.h>
#include <CGAL/QP_functions.h>
#include <boost/array.hpp>
//#include <boost/scoped_ptr.hpp>
//#include <boost/shared_ptr.hpp>
#include <boost/tuple/tuple.hpp>
#include <boost/multi_array.hpp>
#include <boost/pool/object_pool.hpp>

#include <vector>
#include <CGAL/QP_options.h>

#include "ContactInfo.h"
#include "PWRegion.h"
// choose exact integral type
/*
   #ifdef CGAL_USE_GMP
   #include <CGAL/Gmpz.h>
   typedef CGAL::Gmpz ET;
   #else
   #include <CGAL/MP_Float.h>
   typedef CGAL::MP_Float ET;
   #endif
 */
#include <CGAL/Gmpzf.h>
#include <CGAL/Gmpz.h>
#include <CGAL/MP_Float.h>

//typedef CGAL::Gmpz ET;
typedef CGAL::Gmpzf ET;
//typedef CGAL::MP_Float ET;
//typedef CGAL::Quotient<double> ET;
//typedef double ET;
//typedef double ET;
//typedef boost::tuple<ContactInfo, ContactInfo> tuple;


static bool deleteAll(ContactInfo * cinfo ) {
        delete cinfo; return true;
}

//typedef boost::shared_ptr<ContactInfo> ContactInfoPtr;
typedef ContactInfo* ContactInfoPtr;
//typedef boost::object_pool<ContactInfo> ContactInfoPool;

//typedef CGAL::Linear_program_from_iterators
typedef CGAL::Quadratic_program_from_iterators
<
        std::vector<boost::multi_array<double, 2>::element* >::iterator, //A
        double*, //B
        //CGAL::Const_oneset_iterator<CGAL::Comparison_result>, // for r
        std::vector<CGAL::Comparison_result>::iterator,
        bool*,                                         // for fl
        double*,                                          // for l
        bool*,                                         // for fu
        double*,                                          // for u
        //double**,                                              // for D
        std::vector<boost::multi_array<double, 2>::element* >::iterator,
        double* // for c
>
Program;

typedef CGAL::Linear_program_from_iterators
<std::vector<boost::multi_array<double, 2>::element* >::iterator, //A
double*,	//B
//CGAL::Const_oneset_iterator<CGAL::Comparison_result>, // for r
std::vector<CGAL::Comparison_result>::iterator,
 bool*,                                                // for fl
 double*,                                                 // for l
 bool*,                                                // for fu
 double*,                                                 // for u
 double*>                                                 // for c
Linear_Program;

typedef CGAL::Quadratic_program_solution<ET> Solution;

class GSS
{
private:
//typedef SMeshLib::PropertyMap<std::vector<Vector_3>*, int>
typedef SMeshLib::PropertyMap<const std::vector<Point_3>*, int> VectorIntMap;


VectorIntMap dummy_manifold_map; //NOTE_(OBOSOLETED): used for the planner before StackingPlanner2.

typedef SMeshLib::PropertyMap<int, const ContactInfo*> IndexContactInfoPtrMap;
typedef SMeshLib::PropertyMap<const ContactInfo*, int> ContactInfoIndexMap;

public:
typedef boost::multi_array<double,2> AEQ;
typedef std::list<ContactInfoPtr> ContactInfoList;
typedef AEQ::index index;
typedef AEQ::element element;
typedef AEQ::size_type size_type;
bool isFeasible;
double objective_value;
//		SMeshLib::PropertyMap<int, std::vector<Vector_3> > contact_surface_map;
//		SMeshLib::PropertyMap<int, tuple> contact_blocks_map;
std::list<ContactInfoPtr> contact_info_list;
SMeshLib::PropertyMap<int, double> block_weight_map;


//SMeshLib::PropertyMap<const Block*, id> block_id_map;


int time_consumption;
int number_of_blocks;
int number_of_contact_facets;         //contact facets, although should be two facets with each from each contacted block, are taken as 1.
int number_of_contact_vertices;      // assume there are 8 vertices all together contacting each other
int number_of_contact_forces;         // force should not have direction...normal of each facet determines the direction.
int number_of_rows_Aeq;
int number_of_columns_Aeq;

GSS(std::list<Block_3*>& blocks, std::list<ContactInfoPtr>& contact_info_list,int& mu, std::list<PWRegion>& pwr_lo);
GSS(std::list<Block_3*>& blocks, std::list<ContactInfoPtr>& contact_info_list, std::list<const ContactInfo*>& rcinfo_list_out); //kept for testing with planner LCS1. Could be deleted after that.
void gen_weights_vector(double* W);
void gen_Aeq(AEQ& Aeq, IndexContactInfoPtrMap& index_cinfoptr_out);
void block_j_facet_k_column(element* Aeq_origin, const std::vector<Point_3>& manifold, const std::vector<Vector_3>& vecs, const Point_3& centroid);         //each facet_i will inclulde at most 2 contact facets
void block_j_facet_k_vertex_i_column(element* data, const Vector_3& v_ij, const std::vector<Vector_3>& vecs);        //ContactInfo cinfo);
int getTimeConsumption();


};










#endif
