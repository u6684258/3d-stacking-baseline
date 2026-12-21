#include "StackingPlanner.h"
#include "../CP/BlockOrder.h"
//dummy methods
bool StackingPlanner::place_next_block(std::list<Block_3*>& awblocks,
                                       const std::list<const Facet *> &reqspted_facet_l,
                                       const std::list<const Facet *> &spting_facet_l){
}
// =================================================================
void StackingPlanner::possible_placements(const std::list<const Facet *> &reqspted_facet_l, const std::list<const Facet *> &spting_facet_l, std::list<FPair>& pp_out){
        if (reqspted_facet_l.empty()){

                std::transform(spting_facet_l.begin(), spting_facet_l.end(), std::back_inserter(pp_out), transform_fpair_single);
        }
        else{
            // Places where supports are required.

            for (ConstFacetListItr reqspted_fit = reqspted_facet_l.begin(); reqspted_fit != reqspted_facet_l.end(); ++reqspted_fit){
                    const Facet* req_f = *reqspted_fit;
                    //std::cout << "find block " << std::endl;
                    //std::cout << "req_f" << req_f->plane() << std::endl;
                    Block_3* req_b = facet_block_map.value(req_f);
                    const Facet* _base_f;
                    //  std::cout << "b type " << req_b->type  << " is required support " << req_b->is_required_support() << std::endl;
                    // std::cout << "supported facet " << req_b->get_most_stable_facet()->plane() << std::endl;
                    this->sg_ptr->find_supporting_facet(req_b, req_b->get_most_stable_facet(), _base_f);
                    //  std::cout << "supporting facet found " << _base_f->plane() << std::endl;
                    pp_out.push_back(FPair(_base_f, req_f));
                }

                //Places without supporting others.
                //NOTE: do not try other position, support the block first. therefore, we comment the following line
                //std::transform(spting_facet_l.begin(), spting_facet_l.end(), std::back_inserter(pp_out), transform_fpair_single);
        }
}
void StackingPlanner::create_contact(const Facet* spted_f, const Facet* spting_f, std::vector<Point_3>& manifold, bool is_side_contact){
        Block_3* spted_b = this->facet_block_map.value(spted_f);
        Block_3* spting_b = this->facet_block_map.value(spting_f);
        if (manifold.empty())
        {
            int dir;
            std::cerr << "error: " << "manifold size empty " << std::endl;
            std::cin >> dir;
        }
        this->contact_info_list.push_back(new ContactInfo(spted_b, spting_b, manifold, is_side_contact));

        if(!is_side_contact)
        {
                this->g_ptr->create_contact(spted_f, spted_b, spting_f); // Obosoleted
                this->sg_ptr->create_contact(spted_f, spted_b, spting_f, spting_b);
        }

}
bool StackingPlanner::create_contact(FPair& spted_f_pair, FPair& spting_f_pair)
{
        std::vector<Point_3> manifold_out, manifold_out1;
        //std::cout << "cal manifold on base f plane " << std::endl;

        //vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv  find uncovered points vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
        std::vector<Point_3> uncovered_points_out;
        GEOUTIL::contact_manifold_dir(spted_f_pair.base_f, spting_f_pair.base_f, manifold_out, uncovered_points_out);
        //^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^ find uncovered points  ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

        if (manifold_out.empty()){
                return false;
        }
        if (!spted_f_pair.is_single){
                //std::cout << "cal manifold on side f plane " << std::endl;
                GEOUTIL::contact_manifold_dir(spted_f_pair.side_f, spting_f_pair.side_f, manifold_out1);
                if (manifold_out1.empty()){
                        return false;
                }
                create_contact(spted_f_pair.side_f, spting_f_pair.side_f, manifold_out1, true);
        }

        create_contact(spted_f_pair.base_f, spting_f_pair.base_f, manifold_out);

        //add uncovered points
        if (!uncovered_points_out.empty() && !this->frozen_block_map.value(this->facet_block_map.value(spted_f_pair.base_f)))
                this->facet_uncovered_points_map.setValue(spted_f_pair.base_f, uncovered_points_out);
        return true;
}
bool StackingPlanner::remove_contact(FPair& spted_f_pair, FPair& spting_f_pair) {
        //vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
        /*
           std::cout << "remove contact base_f block " << std::endl;
           std::cout << " plane: " << spted_f_pair.base_f->plane() << std::endl;
           (this->facet_block_map.value(spted_f_pair.base_f))->print_size();
           if (!spted_f_pair.is_single){
           std::cout << "remoce contact side_f block " << std::endl;
           (this->facet_block_map.value(spted_f_pair.side_f))->print_size();
           }
         */
        //^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^ Debug Zone End ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
        this->g_ptr->remove_contact(spted_f_pair.base_f, this->facet_block_map.value(spted_f_pair.base_f), spting_f_pair.base_f); //Obosoleted
        this->sg_ptr->remove_contact(spted_f_pair.base_f, this->facet_block_map.value(spted_f_pair.base_f), spting_f_pair.base_f, this->facet_block_map.value(spting_f_pair.base_f));
        this->facet_uncovered_points_map.erase(spted_f_pair.base_f);
        //std::cout << "contact_info_list size single:  " << contact_info_list.size() << std::endl;
        this->contact_info_list.pop_back();
        //std::cout << "after pop contact_info_list " << std::endl;
        if (!spted_f_pair.is_single)
        {
                //std::cout << "contact_info_list size pair:  " << contact_info_list.size() << std::endl;
                this->contact_info_list.pop_back();
                //std::cout << "after pop contact_info_list " << std::endl;
        }
        return true;
}

const StackingPlanner::Result* StackingPlanner::place_next_block_result(std::list<Block_3*>& awblocks,
                                                                        const std::list<const Facet *> &reqspted_facet_l,
                                                                        const std::list<const Facet *> &spting_facet_l){

    //    std::cout << "time limit " << time_limit << "used time " << (double)(clock() - this->start)/CLOCKS_PER_SEC << std::endl;

        if (awblocks.size() == 0 || ((double)(clock() - this->start))/CLOCKS_PER_SEC > this->time_limit)
                return this->sol_found;
        for (BlockListItr awb_it = awblocks.begin(); awb_it != awblocks.end(); ++awb_it)
        {


                Block_3* awb = *awb_it;
                std::list<Block_3 *> awblocks_next;
                std::copy(awblocks.begin(), awblocks.end(), std::back_inserter(awblocks_next));
                awblocks_next.remove(awb);
                // REVIEW: always use the most stable facet
                const Facet* awb_base_f = awb->get_most_stable_facet();
                Vector_3& awb_base_f_n = awb->facet_normal(awb_base_f);
                //vvvvvvvvvvvvvvvvvvvvv Available Supporting Faces vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
                std::list<const Facet*> spting_f_list_next;
                std::copy(spting_facet_l.begin(), spting_facet_l.end(),
                          std::back_inserter(spting_f_list_next));
                if (!awb->is_required_support())
                    spting_f_list_next.push_back(awb->find_opposite_facet(awb_base_f));
                //^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

                // Find possible placements
                std::list<FPair> pos_plc;
            //    std::cout << "find placement " << std::endl;
                possible_placements(reqspted_facet_l, spting_facet_l, pos_plc);
                //std::cout << "find placement end" << std::endl;
                // Sample k configurations from each possible placement.
                //std::cout << " find placement for " << awb->model_name << std::endl;
                for (std::list<FPair>::iterator fp_it = pos_plc.begin(); fp_it != pos_plc.end(); ++fp_it){
                        double radius = STANA::comp_radius_by_angle(this->tilt_angle, awb->centroid_facet_distance(awb_base_f));
                        FPair awb_f_pair;
                        //std::cout << "obtain normal " << std::endl;
                        Block_3* base_supp_b = facet_block_map.value(fp_it->base_f);
                        //std::cout << "base support f " << fp_it->base_f->plane() << std::endl;

                        Vector_3& base_supp_f_n = base_supp_b->facet_normal(fp_it->base_f);
                        const Facet* awb_side_supp_f;
                        EAffine rot_mat;
                        std::vector<EAffine> _pos_mat_vec;
                        std::vector<FPair>  _fpair_vec; // indexed in the same order as the rot_mat in _pos_mat_vec
                        //std::cout << "test " << std::endl;
                        if (fp_it->is_single)
                        {
                            //std::cout << "test1 " << std::endl;
                                _fpair_vec.push_back(FPair(awb_base_f));
                                GEOUTIL::getRotMatVec(awb_base_f_n, base_supp_f_n, awb->comp_centroid(), this->possible_orientation_vec, _pos_mat_vec);
                        }
                        else{
                                //std::cout << "test2 " << std::endl;
                                const std::vector<const Facet*>* neighbor_vec_ptr = awb->find_neighbors(awb_base_f);
                                //std::cout << "neighbor size: " << " type: " << awb->type << "  " << neighbor_vec_ptr->size() << std::endl;

                                for (std::vector<const Facet*>::const_iterator _side_fit = neighbor_vec_ptr->begin(); _side_fit != neighbor_vec_ptr->end(); ++_side_fit){
                                    const Facet* awb_side_supp_f = *_side_fit;
                                    _fpair_vec.push_back(FPair(awb_base_f, awb_side_supp_f));
                                    //std::cout << "awb side supp f " << awb_side_supp_f->plane() << std::endl;
                                    Vector_3& awb_side_supp_f_n = awb->facet_normal(awb_side_supp_f);

                                    EAffine rot_mat = GEOUTIL::getRotMat(awb_base_f_n, base_supp_f_n, awb_side_supp_f_n, facet_block_map.value(fp_it->side_f)->facet_normal(fp_it->side_f));
                                    _pos_mat_vec.push_back(rot_mat);
                                    //std::cout << "awb_base_f_n " << awb_base_f_n << "  base_supp_f_n " << base_supp_f_n << " awb_side_supp_f_n " <<awb_side_supp_f_n << " fp side f n " << facet_block_map.value(fp_it->side_f)->facet_normal(fp_it->side_f)
                                    //    << "fp it sidef f plane " << fp_it->side_f->plane() << std::endl;

                                    //std::cout << "obtain rot mat " << rot_mat.matrix() << std::endl;
                                }
                        }

                        for (int _rotmat_ind = 0; _rotmat_ind < _pos_mat_vec.size(); ++_rotmat_ind) {
                                EAffine rot_mat = _pos_mat_vec[_rotmat_ind];

                                // if (!fp_it->is_single){
                                //     std::cout << "plane: " <<  _fpair_vec[_rotmat_ind].side_f->plane() << std::endl;
                                //     std::cout << "rot mat " << rot_mat.rotation() << std::endl;
                                // }
                                awb->rotate_directly(rot_mat);
                                // if(!fp_it->is_single){
                                //     std::cout << " after rot plane: " <<  _fpair_vec[_rotmat_ind].side_f->plane() << std::endl;
                                // }
                                Point_3& awb_centroid = awb->comp_centroid();
                                Point_3 cop_base = awb_base_f->plane().projection(awb_centroid);
                                Vector_3 copbase_to_side_vec;

                                std::list<Point_3> pp_pts_list;
                                //std::cout << " debug point 1 " << std::endl;
                                //std::cout << " before sample point " << std::endl;
                                //std::cout << " before if plane: " <<  _fpair_vec[_rotmat_ind].side_f->plane() << std::endl;
                                if (fp_it->is_single){
                                    //GEOUTIL::sample_from_plausible_area(fp_it->base_f, radius, this->num_of_sampled_points, pp_pts_list);
                                    std::list<const Facet*> spted_facet_lo;
                                    this->sg_ptr->find_supported_facet_list(base_supp_b, fp_it->base_f, spted_facet_lo);

                                    double maxr;
                                    if (awb->type == 2) // is cylinder
                                        maxr = awb->r;
                                    else
                                        maxr = awb->facet_maxr(awb_base_f);
                                     //std::cout << "max radius " << awb->facet_maxr(awb_base_f) << " tilt radius " << radius << " spted_facet_lo size " << spted_facet_lo.size() << std::endl;
                                      if (awb->is_required_support()){
                                          radius = radius * 2 + maxr;
                                      }
                                    GEOUTIL::sample_from_plausible_area(fp_it->base_f, maxr, radius, spted_facet_lo, this->num_of_sampled_points, pp_pts_list);
                                    //std::cout << "sampled points size " << pp_pts_list.size() << std::endl;
                                    awb_f_pair = _fpair_vec[0]; // Single Contact Pair is always the same.
                                }
                                else{
                                        //std::cout << "plane: " <<  _fpair_vec[_rotmat_ind].side_f->plane() << std::endl;
                                        awb_f_pair = _fpair_vec[_rotmat_ind];
                                        copbase_to_side_vec = cop_base - (awb_f_pair.side_f->plane().projection(cop_base));
                                        // std::cout << "cop_base " << cop_base << " projection plane " << awb_f_pair.side_f->plane() <<" cop_base_side " << copbase_to_side_vec << std::endl;

                                        //std::cout<< "debug point 1.1 " << std::endl; //NOTE: frequent segmentation fault point
                                        GEOUTIL::sample_from_plausible_area_side(fp_it->base_f, fp_it->side_f, radius, copbase_to_side_vec, 2, pp_pts_list);
                                        //std::cout << "debug point 1.2 " << std::endl;

                                        // std::cout << "pp_pts_list " << pp_pts_list.size()  << std::endl;
                                        // std::cout << "copbase_to_side_vec " << copbase_to_side_vec << " test side support " << pp_pts_list.size() << std::endl;
                                }
                                //std::cout << " debug point 2 " << std::endl;
                                //vvvvvvvvvvvvvvvvvvvvvvvvvvv Place Block vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
                                if (pp_pts_list.empty()){
                                    //    std::cout << " debug point 2.1 " << std::endl;
                                        awb->reset();
                                        continue; //go to next possible placement.
                                }
                                //std::cout << "debug point 2.2 " << std::endl;
                                int sampled_counter = 0;
                                Point_3 pt_on_spting_f;
                                bool has_adjustment = false;
                                int _size = pp_pts_list.size();
                                while(sampled_counter++ < _size)
                                {
                                    if (!has_adjustment)
                                    {
                                         pt_on_spting_f = pp_pts_list.front();
                                        // frozen_block_map.setValue(awb, false);
                                    }
                                    else
                                    {
                                        frozen_block_map.setValue(awb, true);
                                    }
                                    //std::cout << "sampled point " << pt_on_spting_f << std::endl;
                                    pp_pts_list.pop_front();
                                    Vector_3 translvec = pt_on_spting_f - cop_base;
                                    awb->translate(translvec);

                                    if(!create_contact(awb_f_pair, *fp_it))
                                    {
                                            awb->translate(-translvec);
                                            continue;
                                    }
                                    this->placed_blocks.push_back(awb);
                                    if (has_adjustment){
                                        //VISUAL::visualize_blocks(this->placed_blocks);
                                        has_adjustment = false;
                                    }
                                    //if (placed_blocks.size() > 9)
                                    //VISUAL::visualize_blocks(placed_blocks, true);
                                    if (is_feasible_geometry(awb))
                                    {
                                        //std::cout << "pass geometry test " << awb->model_name << std::endl;
                                        std::list<const Facet*> reqspted_facet_lo;
                                        std::list<PWRegion> pwr_lo;
                                        int stable = 0;
                                        //std::cout << "reqspted list size " << reqspted_facet_l.size() << std::endl;
                                        if (!reqspted_facet_l.empty()){
                                            std::copy(reqspted_facet_l.begin(), reqspted_facet_l.end(), std::back_inserter(reqspted_facet_lo));
                                            reqspted_facet_lo.erase(std::find(reqspted_facet_lo.begin(), reqspted_facet_lo.end(), fp_it->side_f));

                                        }
                                        if (awb->is_required_support()){
                                            //std::cout << "awb reqspted size " << awb->get_reqspted_facet_l().size() << std::endl;
                                            std::copy(awb->get_reqspted_facet_l().begin(), awb->get_reqspted_facet_l().end(), std::back_inserter(reqspted_facet_lo));
                                            //std::cout << " get block " << awb->model_name << std::endl;
                                            //std::cout << " reqspted facet l block " << awb->get_reqspted_facet_l().front()->plane() << std::endl;
                                            //std::cout << " reqspted facet lo " << reqspted_facet_lo.front()->plane() << std::endl;
                                            if (!awb_f_pair.is_single)
                                            {
                                                //std::cout << "debug point 2.1 " << std::endl;
                                                //std::cout << "awb_f_pair side_f plane " << awb_f_pair.side_f->plane() << std::endl;
                                                //std::cout << "size: " << reqspted_facet_lo.size() << std::endl;

                                                std::list<const Facet*>::iterator remove_iter = std::find(reqspted_facet_lo.begin(), reqspted_facet_lo.end(), awb_f_pair.side_f);

                                                std::cout << (remove_iter == reqspted_facet_lo.end()) << std::endl;
                                                reqspted_facet_lo.erase(remove_iter);
                                                //std::cout << "debug point 2.2 " << std::endl;
                                            }
                                        }
                                        //std::cout << "reqspted list lo size " << reqspted_facet_lo.size() << std::endl;
                                        if (reqspted_facet_lo.empty()){
                                        //    std::cout << "check stablity " << std::endl;
                                            stable = is_stable_pts(spting_f_list_next, pwr_lo);}
                                        else{
                                            // postpone stablity check until no unsupported facet;
                                            //std::cout << "skip stablity check " << std::endl;
                                            stable = 1;
                                        }
                                        //std::cout << "stable status: " << stable << std::endl;
                                        //vvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
                                        //std::cout << "stable status: " << stable << " unplaced blocks:  " << awblocks_next.size()  << std::endl;

                                        //^^^^^^^^^^^^^^^^^^^^^^^ Debug Zone End ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
                                        if (stable == 1) // if the structure is stable
                                        {
                                            if (this->placed_blocks.size() > this->best_placement_l->size() && reqspted_facet_lo.empty()){
                                                    this->best_placement_l->clear();
                                                    for (std::list<Block_3*>::iterator _bit = this->placed_blocks.begin(); _bit != this->placed_blocks.end(); ++_bit){
                                                        Placement plc(*_bit);
                                                        this->best_placement_l->push_back(plc);
                                                    }
                                                    //std::cout << "placement size " << this->best_placement_l->size() <<std::endl;

                                                }



                                            this->sg_ptr->sort_facet_list(spting_f_list_next, true);
                                            // vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv verify sorting vvvvvvvvvvvvvvvvvvvvvvvvvv
                                            // for (std::list<const Facet*>::iterator _fit = spting_f_list_next.begin(); _fit != spting_f_list_next.end(); ++_fit)
                                            // {
                                            //     std::cout << (*_fit)->plane() << " depth: " << this->sg_ptr->find_block_depth( this->facet_block_map.value(*_fit)) << std::endl;
                                            // }
                                            //^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
                                            const Result* result = place_next_block_result(awblocks_next, reqspted_facet_lo, spting_f_list_next);

                                            if (result->self_unstable_backtrack){
                                                //std::cout << "self_unstable_backtrack found " << std::endl;
                                                remove_contact(awb_f_pair, *fp_it);
                                                placed_blocks.pop_back();
                                                awb->reset();
                                                return this->sol_self_untable_not_found;
                                            }
                                            if (result->sol_found)
                                                    return result;
                                            else
                                                if (result->saboteur_found)
                                                {
                                                    // If saboteur is at this layer
                                                    if (result->pwr.block == awb)
                                                    {
                                                        // do some adjustment
                                                        PWRegion pwr = result->pwr;
                                                        std::vector<Vector_3> dir_vec_vo;
                                                        Vector_3 adj_vec;
                                                        bool is_adjustment_found = result->state->adjust(awb, awb_base_f, awb->facet_normal(awb_base_f), fp_it->base_f, result->pwr, adj_vec);
                                                        if(is_adjustment_found)
                                                        {
                                                            // adjust along the direction vectors
                                                            //pt_on_spting_f = pt_on_spting_f + dir_vec_vo[0] * 1e1/2;
                                                            //Point_3& base_supp_b_centroid = base_supp_b->comp_centroid();
                                                            //pt_on_spting_f = fp_it->base_f->plane().projection(base_supp_b_centroid);
                                                            pt_on_spting_f = pt_on_spting_f + adj_vec;
                                                            has_adjustment = true;
                                                            //std::cout << "adjustment found: " << dir_vec_vo[0] << std::endl;
                                                            //vvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
                                                             pwr_lo.push_back(pwr);
                                                             //maVISUAL::visualize_blocks_pwregion(this->placed_blocks, pwr_lo);
                                                             //VISUAL::visualize_adjustment(this->placed_blocks, pwr_lo, awb, adj_vec);
                                                            //^^^^^^^^^^^^^^^^^^^^ Debug Zone End ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
                                                        }
                                                        else
                                                        {
                                                            //change to next
                                                            remove_contact(awb_f_pair, *fp_it);
                                                            placed_blocks.pop_back();
                                                            break;
                                                        }
                                                    }
                                                    else
                                                    {
                                                        //do nothing, only backtracks
                                                        remove_contact(awb_f_pair, *fp_it);
                                                        placed_blocks.pop_back();
                                                        awb->reset();
                                                        return result;
                                                    }
                                                }
                                                else if (result->self_unstable_backtrack) {
                                                     std::cerr << "Error unexpeceted behaviour in returning result: self_unstable_backtrack" << std::endl;
                                                }
                                                else
                                                {
                                                    // std::cerr << "Error unexpeceted behaviour in returning result " << std::endl;
                                                }
                                        }
                                        else if (stable == 2) //unstable due to saboteur_found
                                        {
                                            sort_pwr_list(pwr_lo);
                                            //std::cout << "number of pwr regions: " << pwr_lo.size() << std::endl;
                                            //reset block and backtracks
                                            //vvvvvvvvvvvvvvvvvv debug zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
                                            //VISUAL::visualize_blocks_pwregion(placed_blocks, pwr_lo);
                                            // for (std::list<Block_3*>::iterator _it = placed_blocks.begin(); _it != placed_blocks.end(); ++_it){
                                            //     (*_it)->print_size();
                                            //     std::cout << (*_it)->find_low_flat_facet()->plane().projection((*_it)->comp_centroid()) << std::endl;
                                            // }
                                            //^^^^^^^^^^^^^^^^^^ debug zone end ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
                                            if (pwr_lo.front().block != awb){
                                                // cache state
                                                const StateCache* state = new StateCache(this->placed_blocks, this->contact_info_list, pwr_lo);
                                                const Result* result = new Result(false, true, pwr_lo, state);

                                                remove_contact(awb_f_pair, *fp_it);

                                                placed_blocks.pop_back();
                                                awb->reset();
                                                return result;
                                            }
                                            else{
                                                // adjust along the direction vectors
                                                PWRegion pwr = pwr_lo.front();
                                                std::vector<Vector_3> dir_vec_vo;
                                                if(GEOUTIL::find_adjustment_direction_vectors(pwr.getWeakspot_pt_v(), awb_base_f,        awb->facet_normal(awb_base_f), fp_it->base_f, dir_vec_vo))
                                                {
                                                    //pt_on_spting_f = pt_on_spting_f + dir_vec_vo[0] * 1e1/2;
                                                    Point_3& base_supp_b_centroid = base_supp_b->comp_centroid();
                                                    pt_on_spting_f = fp_it->base_f->plane().projection(base_supp_b_centroid);
                                                    has_adjustment = true;
                                                    // std::cout << "adjustment found: " << dir_vec_vo[0] << std::endl;
                                                    //vvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
                                                    // pwr_lo.push_back(pwr);
                                                    //VISUAL::visualize_blocks_pwregion(this->placed_blocks, pwr_lo);
                                                    //VISUAL::visualize_adjustment(this->placed_blocks, pwr_lo, awb, dir_vec_vo[0]);
                                                //^^^^^^^^^^^^^^^^^^^^ Debug Zone End ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
                                                }
                                                else
                                                {
                                                    remove_contact(awb_f_pair, *fp_it);
                                                    placed_blocks.pop_back();
                                                    break;
                                                }
                                            }
                                        }
                                    }
                                    //std::cout << "before remove contact " << std::endl;
                                    remove_contact(awb_f_pair, *fp_it);
                                    //std::cout << " after remove conact " << std::endl;
                                    placed_blocks.pop_back();
                                    awb->translate(-translvec);
                                }
                                awb->reset();
                        }

                }
            //if it is a newly placed unstable object.
            //if (reqspted_facet_l.empty() && awb->is_required_support())
            if (awb->is_required_support())
            {
                // no plan for this paricularly unstable block // maybe just throw it away.. for next transport
                //return this->self_unstable_backtrack;
                std::cout << " self unstable object found " << awb->model_name << std::endl;
                this->sol_self_untable_not_found->setSelfUnstableObject(awb);
                return this->sol_self_untable_not_found;
            }

        }
        return this->sol_not_found;
}

//1: stable without dummy support. 2: stable with dummy support. 0: unstable.
int StackingPlanner::is_stable_pts(std::list<const Facet*>& test_support_f_list,  std::list<PWRegion>& pwr_lo)
{
        int result = 1;
        bool stable;
        std::list<ContactInfoPtr> cinfo_with_dummy_support_l;
        std::copy(contact_info_list.begin(), contact_info_list.end(), std::back_inserter(cinfo_with_dummy_support_l));
        //unsupport points.
        //for (std::list<const Facet*>::iterator fit = test_support_f_list.begin(); fit != test_support_f_list.end(); ++fit)


        for (FacetPointVecPMItr iterator = this->facet_uncovered_points_map.begin();
             iterator != this->facet_uncovered_points_map.end(); ++iterator)
        //NOTE: to ensure not include outdated contact, can iterate placed_blocks instead
        {
                const Facet* fit = iterator->first;
                Block_3* test_block = facet_block_map.value(fit);
                if (test_block == tray_ptr)
                        continue;
                if (!this->facet_uncovered_points_map.hasKey(fit))
                        //std::cout << "facet not found " << std::endl;
                        continue;

                //std::cout << this->facet_uncovered_points_map.value(fit).size() << std::endl;

                ContactInfo* _c = new ContactInfo(test_block, this->dummy_block_ptr, this->facet_uncovered_points_map.value(fit), false, &(test_block->facet_normal(fit)));

                _c->f1 = fit;
                cinfo_with_dummy_support_l.push_back(_c);
        }
        for (int i = 0; i < this->tilt_settings.size(); ++i)
        {
                std::list<const ContactInfo*> _rcinfo_list_out;
                std::list<ContactInfoPtr> _cinfo_dummy_support_l;

                rotate_surface_list(cinfo_with_dummy_support_l, this->tilt_settings[i][0],
                                    this->tilt_settings[i][1], 0, _cinfo_dummy_support_l);

//                 std::cout << "number of placed blocks: " << placed_blocks.size() << std::endl;
//                  std::cout << "number of contacts : " << _cinfo_dummy_support_l.size() << std::endl;
//                  std::cout << "max friction " << max_friction << std::endl;
                // std::cout << " run stability check algorihthm" << std::endl;
                GSS _gstan(placed_blocks, _cinfo_dummy_support_l, max_friction, pwr_lo);
                stable = _gstan.isFeasible;
                if (!stable)
                {
                        result = 0;
                        break;
                }
                else if(_gstan.objective_value == 0){
                        //continue;
                }
                else
                {
                    //result = 0;
                    //break;
                        if (!pwr_lo.empty()) //since we did not add pwr if the variable has vaule of less than 1. Therefore, objective_value > 0 while pwr_Lo   could be still empty
                                result = 2;
                }
                _cinfo_dummy_support_l.remove_if(deleteAll);
        }

        return result;
}

// create dummy objects for the sake of modelling. Those objects do not exist in the scene.
void StackingPlanner::create_dummy_block(){
        Pose p0(0,0,-2,0,0,0);
        this->dummy_block_ptr =  new Block_3(1,1,1,p0);
        this->dummy_block_ptr->id = -2;

        //Create a dummy ground (only used for create ContactInfo where tray is supported)
        this->ground_ptr = new Block_3(200,200,0, Pose(0,0,0,0,0,0));
        this->ground_ptr->id = -1;
}
void StackingPlanner::initialize_tilt_settings()
{
        double tilt_angle_x = this->tilt_angle;
        double tilt_angle_y = this->tilt_angle;
        std::vector<double> tilt1, tilt2, tilt3, tilt4;
        tilt1.push_back(tilt_angle_y);
        tilt1.push_back(0);

        tilt2.push_back(0);
        tilt2.push_back(tilt_angle_x);

        tilt3.push_back(0);
        tilt3.push_back(-tilt_angle_x);

        tilt4.push_back(-tilt_angle_y);
        tilt4.push_back(0);


        this->tilt_settings.push_back(tilt1);
        this->tilt_settings.push_back(tilt2);
        this->tilt_settings.push_back(tilt3);
        this->tilt_settings.push_back(tilt4);

}

bool StackingPlanner::is_feasible_geometry(const Block_3 *awb)
{
    for (BlockListConstItr bit = placed_blocks.begin(); bit != placed_blocks.end();++bit){
        if (awb == *bit)
        {
            continue;
        }
        if ((is_intersecting(awb->get_polyhedron(), (*bit)->get_polyhedron())))
        {
            //std::cout << "is_feasible: Intersecting Other Blocks" << std::endl;
            return false;
        }
    }
    return true;
}

StackingPlanner::StackingPlanner(std::vector<Block_3 *>&block_vec,
                                 Vector_3& ground_normal, Point_3& table_position, double tilt_angle, std::list<Placement>* best_placement_l, double time_limit)
{

        this->time_limit = time_limit;
        this->start = clock();

        this->best_placement_l = best_placement_l;
        this->tilt_angle = tilt_angle;
        this->num_of_sampled_points = 5;
        this->block_vec_ptr = &block_vec;

        possible_orientation_vec.push_back(0);
        possible_orientation_vec.push_back(M_PI_2);

        ///this->locked = locked;

        initialize_tilt_settings();
        create_dummy_block();

        this->sol_found = new Result(true);
        this->sol_not_found = new Result(false);
        this->sol_self_untable_not_found = new Result(false, false, true);
        //vvvvvvvvvvvvvvvvvvvvvv Sort blocks vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
        BlockVecsItr bit = block_vec.begin();
        BlockVecsItr bit_end = block_vec.end();
        double _maximum_angle = -9999;
        CGAL_For_all(bit, bit_end){
                double _angle = STANA::sort_facet_topple_angle(*bit, &facet_block_map);
                if (_angle > _maximum_angle)
                {
//                        this->tray_ptr = *bit;
                        _maximum_angle = _angle;
                }
                // block_mta_map.setValue(*bit, _angle); // sort blocks by its maximum topple angle
                block_mta_map.setValue(*bit, (*bit)->comp_volume());
                frozen_block_map.setValue(*bit, false);
        }
//        std::cout << "maximum topple angle : " << _maximum_angle << std::endl;
        if (_maximum_angle < tilt_angle)
        {
            //    std::cout << "tilt angle greater than the maximum topple angle of all the blocks: no solution found" << std::endl;
                this->sol = false;
                return;
        }

        //^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

        // Select the tray, using the block with the face with the maximum supporting radius
        //vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
        bit = block_vec.begin();
        bit_end = block_vec.end();
        double _max_r = -9999;
        max_friction = 0;
        CGAL_For_all(bit, bit_end)
        {
                max_friction = max_friction + (*bit)->mass;
                double _r = STANA::sort_facet_maximum_radius(*bit);
                if (_r > _max_r)
                {
                        this->tray_ptr = *bit;
                        _max_r = _r;
                }
        }
        max_friction = max_friction * 0.7;
        //^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

        // Place the tray in the scene
        // vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv

        //TODO: use the radius of maximum inscribed angle to measure the supporting-capacity of the block.
        const Facet* tray_base_supp_f = (this->tray_ptr->facet_sorted).front(); //The facet that has maximum topple angle.
        Vector_3 tray_normal = (this->tray_ptr->facet_normal_map).value(tray_base_supp_f);
        Quaternion Q = computeQ_func(-tray_normal, ground_normal);

        //commented to accommodate gazebo. Assuming we do not need to manipulate the tray.
        // this->tray_ptr->rotate_directly((Eigen::Translation3d(ORIGIN) * Q * Eigen::Translation3d(ORIGIN)).matrix());
        //Point_3 tray_c = this->tray_ptr->comp_centroid();
        //Point_3 cop_base = tray_base_supp_f->plane().projection(tray_c);
        //this->tray_ptr->translate(cop_base - Point_3(0, 0, 0)); //commented on Jan 31, not necessary. cannot work with gazebo simulation where tray is put on a table (different from the origin)
        // end
        Point_3 tray_c = this->tray_ptr->comp_centroid();
        EVector_3 tray_c_v;
        tray_c_v << tray_c[0], tray_c[1], tray_c[2];
        this->tray_ptr->rotate_directly((Eigen::Translation3d(tray_c_v) * Q * Eigen::Translation3d(-tray_c_v)));
        //translate tray to the center of the table
        Point_3 tray_cop = tray_base_supp_f->plane().projection(this->tray_ptr->comp_centroid());
        Vector_3 tray_trans = table_position - tray_cop;
        this->tray_ptr->translate(tray_trans);
        //translate end

        std::vector<Point_3> _contact_manifold;
        GEOUTIL::contact_manifold(tray_base_supp_f, tray_base_supp_f, _contact_manifold);
        contact_info_list.push_back(new ContactInfo(this->tray_ptr, this->ground_ptr, _contact_manifold));
        placed_blocks.push_back(this->tray_ptr);

        // vvvvvvvvvvvvv Debug vvvvvvvvvvvvvvvvvvvvvvvv
        //std::cout << "Using Tray : " <<  std::endl;
        //tray_ptr->print_size();
        // ^^^^^^^^^^^^^ Debug ^^^^^^^^^^^^^^^^^^^^^^^

        //^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

        // Sort blocks by their individual topple angles or the maximum (M_mh) of the maxium_supporting_height of their faces.
        std::list<Block_3*> block_list;
        /*
        mmh_comparator _mmh_comparator_func(&block_mta_map, true);
        //TODO_: Sorting using the maximuim supporting height of a block is, most likely, stupid.

        std::sort(block_vec.begin(), block_vec.end(), _mmh_comparator_func);
        std::copy(block_vec.begin(), block_vec.end(), std::back_inserter(block_list));
        */
        std::copy(block_vec.begin(), block_vec.end(), std::back_inserter(block_list));

        STANA::find_unstable_blocks(block_list, tilt_angle);
        STANA::order_by_pair_wise_support(block_list);

        this->g_ptr = new FGraph(block_vec); //NOTE: obosoleted.
        this->sg_ptr = new SGraph(block_vec, tray_ptr);
        block_list.remove(this->tray_ptr);
        std::list<const Facet*> potential_spting_facet_l, reqspted_facet_l;
        potential_spting_facet_l.push_back(this->tray_ptr->find_high_flat_facet());
        //std::cout << "place block " << std::endl;
        const Result* result = place_next_block_result(block_list, reqspted_facet_l, potential_spting_facet_l);
        while(result->self_unstable_backtrack){
            std::cout << "abondon block " << std::endl;
            std::cout << result->self_unstable_object->model_name << std::endl;
            std::cout << "earse " << std::endl;
            block_list.erase(std::find(block_list.begin(), block_list.end(), result->self_unstable_object));
            //std::cout << "search again " << std::endl;
            result = place_next_block_result(block_list, reqspted_facet_l, potential_spting_facet_l);
        }
        this->sol = result->sol_found;
        // Save contact info to OFFFile for the later visulization.
        // std::string contact_off_file = "contact.off";
        // std::cout << "save contact info to " << contact_off_file <<  std::endl;
        // GEOIO::gen_contact_info_off(this->contact_info_list, contact_off_file);

        return;
}
bool StackingPlanner::adjust(std::list<PWRegion>& pwr_l){
        std::list<Block_3*> adjust_blocks_l;
        for (std::list<PWRegion>::iterator region_it = pwr_l.begin(); region_it != pwr_l.end(); ++region_it)
        {
                region_it->find_weak_points(this->facet_uncovered_points_map.value(region_it->facet));
                //ASSERT: one-to-one correspondence between PWRegion and Block
                adjust_blocks_l.push_back(this->facet_block_map.value(region_it->facet));
        }
        // start to adjust from the bottom block.
        this->sg_ptr->sort_block_list(adjust_blocks_l, false);
        for (std::list<Block_3*>::iterator b_it = adjust_blocks_l.begin(); b_it != adjust_blocks_l.end(); ++b_it)
        {
                // Important part comes
                //Block_3* b = *b_it;
        }
        return true;
}
void StackingPlanner::sort_pwr_list(std::list<PWRegion>& pwr_lo)
{
        FacetPWRPM facet_pwr_map;

        for (std::list<PWRegion>::iterator region_it = pwr_lo.begin(); region_it != pwr_lo.end(); ++region_it) {
                //TODO should group pwr according to blocks.
                if (!facet_pwr_map.hasKey(region_it->facet)){
                    PWRegion _pwr(region_it->facet);
                    _pwr.block = this->facet_block_map.value(region_it->facet);
                    _pwr.set_maximum_pts();
                    std::vector<Weakspot>& _region_weakspt_v = region_it->getWeakspot_v();
                    //std::cout << "weakspot size " << _region_weakspt_v.size() << std::endl;
                    for (int i = 0; i < _region_weakspt_v.size(); ++i)
                        _pwr.add_merge_weakspot(_region_weakspt_v[i]);
                    facet_pwr_map.setValue(region_it->facet, _pwr);
                }
                else {
                        PWRegion& _pwr = facet_pwr_map.value(region_it->facet);
                        std::vector<Weakspot>& _region_weakspt_v = region_it->getWeakspot_v();
                        for (int i = 0; i < _region_weakspt_v.size(); ++i)
                            _pwr.add_merge_weakspot(_region_weakspt_v[i]);
                }
        }
        pwr_lo.clear();
        for (FacetPWRPMItr iterator = facet_pwr_map.begin(); iterator != facet_pwr_map.end(); ++iterator){
            //std::cout << "point size: " << this->facet_uncovered_points_map.value(iterator->second.facet).size() << std::endl;
            iterator->second.find_weak_points(this->facet_uncovered_points_map.value(iterator->second.facet));
            pwr_lo.push_back(iterator->second);
        //this->sg_ptr->sort_pwr_list(pwr_lo, false);
        }
        this->sg_ptr->sort_pwr_list(pwr_lo, false);
}
