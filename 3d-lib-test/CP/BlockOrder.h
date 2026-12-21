#ifndef BLOCKORDER_H
#define BLOCKORDER_H
#ifndef CP_BASIC_TYPES_H
#include "cp_basic.h"
#endif
#include "StabilityAnalysis.h"
namespace STANA
{
    struct Partial_Support_Comparator
    {
            //need to store facet map maxium radius map
            Partial_Support_Comparator(){}
            inline bool stack_2blocks(const Block_3* spting_b, const Facet* spting_f, const Block_3* spted_b, const Facet* spted_f)
            {
                //rotate, translate, contact manifold, check stability.
                //compute directly.
                // need to calculate distance from centroid to this facet.

            }

            //NOTE: should adapt to unfalt surface in the future
            bool operator()(const Block_3* b1, const Block_3* b2)
            {
                if (b1->is_required_support() && !b2->is_required_support())
                    return true;
                else if (!b1->is_required_support() && b2->is_required_support())
                    return false;

                const Facet* b1_spted_f = b1->facet_sorted.front();
                const Facet* b2_spted_f = b2->facet_sorted.front();
                const Facet* b1_spting_f = b1->find_opposite_facet(b1_spted_f);
                const Facet* b2_spting_f = b2->find_opposite_facet(b2_spted_f);
                const double& b1_cop_spting = b1->centroid_facet_distance(b1_spting_f);
                const double& b2_cop_spting = b2->centroid_facet_distance(b2_spting_f);
                const double& b1_cop_spted = b1->centroid_facet_distance(b1_spted_f);
                const double& b2_cop_spted =  b2->centroid_facet_distance(b2_spted_f);
                const double& b1_marx = b1->facet_maxr(b1_spted_f);
                const double& b2_marx = b2->facet_maxr(b2_spted_f);
                double total_mass = (b1->block_wight() + b2->block_wight());
                //
                // std::cout << "b1 weight: " << b1->block_wight() << " b2 weight " << b2->block_wight() << std::endl;
                // std::cout << "b1 cop spting " << b1_cop_spting << " b1 cop spted " << b1_cop_spted << " b1 max r " << b1_marx << std::endl;
                // std::cout << "b2 cop spting " << b2_cop_spting << " b2 cop spted " << b2_cop_spted << " b2 max r " << b2_marx << std::endl;
                // std::cout << " b1 dominator value " << (b1_cop_spted * b1->block_wight() + (b1_cop_spted + b1_cop_spting + b2_cop_spted) * b2->block_wight())
                //  << std::endl;
                //  std::cout << "b1 norminator value " << b1_marx * total_mass << std::endl;
                //  std::cout << "b1 value " << b1_marx * total_mass / (b1_cop_spted * b1->block_wight() + (b1_cop_spted + b1_cop_spting + b2_cop_spted) * b2->block_wight()) << std::endl;
                //
                //  std::cout << " b2 dominator value " << (b2_cop_spted * b2->block_wight() + (b2_cop_spted + b2_cop_spting + b1_cop_spted) * b1->block_wight()) << std::endl;
                //  std::cout << "b2 norminator value " << b2_marx * total_mass << std::endl;
                //   std::cout << "b2 value " << b2_marx * total_mass / (b2_cop_spted * b2->block_wight() + (b2_cop_spted + b2_cop_spting + b1_cop_spted) * b1->block_wight()) << std::endl;

                return b1_marx * total_mass / (b1_cop_spted * b1->block_wight() + (b1_cop_spted + b1_cop_spting + b2_cop_spted) * b2->block_wight())
                >   b2_marx * total_mass / (b2_cop_spted * b2->block_wight() + (b2_cop_spted + b2_cop_spting + b1_cop_spted) * b1->block_wight());


            }
    };

    void order_by_pair_wise_support(std::list<Block_3*>& block_l);
    void order_by_pair_wise_support_new(std::list<Block_3*>& block_l);
}



#endif
