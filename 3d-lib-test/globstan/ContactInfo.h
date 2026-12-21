#ifndef CONTACTINFO_H
#define CONTACTINFO_H
#ifndef BASIC_TYPES_H
#include "../basic.h"
#endif

#ifndef BLOCK_3_H
#include "../Block_3.h"
#endif

struct ContactInfo
{
        Point_3 b1_centroid;
        Point_3 b2_centroid;
        std::vector<Vector_3> b1vecs;
        std::vector<Vector_3> b2vecs;
        const Block_3* b1;
        const Block_3* b2;
        const Facet* f1; // use for recoarding which facet requires support.

        bool is_side_contact; // Indicate whether it is a side support.
        std::vector<Point_3> manifold;

        ContactInfo(){
        }
        ~ContactInfo()
        {}


        ContactInfo(const Block_3* b1, const Block_3* b2, bool is_side_contact=false);
        // size of contact manifold must be geq than 3.
        ContactInfo(const Block_3* b1, const Block_3* b2, std::vector<Point_3> manifold, bool is_side_contact=false, const Vector_3* b1_dummy_normal=NULL);


};
#endif
