#include "StateCache.h"
#include "../IO/Visual.h"
const int StateCache::iteration = 4;

bool StateCache::adjust(Block_3* awb, const Facet* awb_f, const Vector_3& awb_f_n, const Facet* spting_f, const PWRegion& pwr, Vector_3& adj_vec_o) const
{
        //
        int counter = 0;

        std::vector<Vector_3> dir_vec_vo;
        // test blocks
        // Only test current block.
        std::list<Block_3*> test_block_l;
        std::list<Block_3*>::iterator awb_pos_itr = std::find(this->placed_blocks_l.begin(), this->placed_blocks_l.end(), awb);
        //ASSERT: awb in placed_blocks_l
        std::copy(this->placed_blocks_l.begin(), awb_pos_itr, std::back_inserter(test_block_l));

        //maxium circle;
        bool improved = false;
        if(GEOUTIL::find_adjustment_direction_vectors(pwr.getWeakspot_pt_v(), awb_f, awb->facet_normal(awb_f), spting_f, dir_vec_vo))
        {

                Vector_3& dir_vec = dir_vec_vo.front();
                Vector_3 adj_vec = dir_vec;

                float current_maxr_o = 0;
                float maxr_o;

                Point_3& awb_centroid = awb->comp_centroid();
                ContactInfo* contact = this->block_cinfo_m.value(awb);

                Vector_3 _v = spting_f->plane().projection(contact->b2->comp_centroid()) - awb_f->plane().projection(awb_centroid);
                float max_step_size = _v * dir_vec;
                //float max_step_size = sqrt(CGAL::squared_distance(awb_f->plane().projection(awb_centroid), spting_f->plane().projection((contact->b2)->comp_centroid())));
                float step_size = max_step_size;
            //    std::cout << "step size " << step_size << " dir vec " << dir_vec << " _v " << _v << std::endl;
                float min_step_size = 0;

    //            std::cout << "find adjustment manifold size: " << std::endl;
//                std::cout << contact->manifold.size() << std::endl;
                GEOUTIL::maximum_radius_contact(awb_centroid, contact->manifold, maxr_o);

                while(counter++ < StateCache::iteration)
                {
                    adj_vec = dir_vec * step_size;
                    awb->translate(adj_vec);
                    Point_3& centroid = awb->comp_centroid();
                    if(GEOUTIL::is_feasible_geometry(awb, test_block_l))
                    {
                        std::vector<Point_3> manifold_o;

                        GEOUTIL::contact_manifold_dir(awb_f, spting_f, manifold_o); //ASSERT: manifold_o is not empty
                        /*
                        if (manifold_o.empty())
                        {
                            test_block_l.push_back(awb);
                            std::cout << "step size " << step_size << " adj vec " << adj_vec  << "dir vec " << dir_vec << std::endl;
                            VISUAL::visualize_blocks(test_block_l);
                        }
                        */
                        GEOUTIL::maximum_radius_contact(centroid, manifold_o, current_maxr_o);
                        if (current_maxr_o > maxr_o)
                        {
                            improved = true;
                            maxr_o = current_maxr_o;
                            if (step_size == max_step_size)
                            {
                                //return
                                adj_vec_o = adj_vec;
                                awb->translate(-adj_vec);
                                return improved;
                            }
                            else
                            {
                                adj_vec_o = adj_vec;
                                min_step_size = step_size;
                                step_size  = (step_size + max_step_size)/2;

                            }
                        }
                        else
                        {
                            step_size  = (min_step_size + step_size)/2; // although unlikely;
                        }
                    }
                    else
                    {
                        step_size  = (min_step_size + step_size)/2;
                    }
                    awb->translate(-adj_vec);
                }

                return improved;
        }
}
