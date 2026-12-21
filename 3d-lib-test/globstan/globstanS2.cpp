#include <ctime>
#include <stdio.h>
#include "GlobalStabilityS.h"

#ifndef MULTI_ARRAY_IO_H
#define MULTI_ARRAY_IO_H
#include "../IO/Multiarray_IO.h"
#endif
//potential support contacts list: psv_list
GSS::GSS(std::list<Block_3*>& blocks, std::list<ContactInfoPtr>& contact_info_list, std::list<const ContactInfo*>& rcinfo_list_out): number_of_blocks(number_of_blocks), contact_info_list(contact_info_list){}

GSS::GSS(std::list<Block_3*>& blocks, std::list<ContactInfoPtr>& contact_info_list, int& mu, std::list<PWRegion>& pwr_lo): number_of_blocks(number_of_blocks), contact_info_list(contact_info_list)
{
  clock_t t_start = clock();
  number_of_blocks = blocks.size();

// std::cout << "number of blocks " << number_of_blocks <<", ";

  number_of_contact_facets = contact_info_list.size();
  number_of_contact_vertices = 0;

  int id_counter = 0;

  //std::cout << " block in the list " << std::endl;

  for (std::list<Block_3*>::iterator bit = blocks.begin(); bit != blocks.end(); ++bit)
  {
      (*bit)->id = id_counter++;
      // vvvvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
      //std::cout << &(*bit) << std::endl;
     // std::cout << "block id " << (*bit)->id << " ";
      // (*bit)->print_size();
      //^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
  }

 // std::cout << " print block in contact info: " << std::endl;

  for (ContactInfoList::iterator it = contact_info_list.begin(); it != contact_info_list.end(); ++it)
  {

    number_of_contact_vertices += (*it)->manifold.size();
    block_weight_map.setValue((*it)->b1->id, (*it)->b1->mass);
    block_weight_map.setValue((*it)->b2->id, (*it)->b2->mass);

    // vvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
        //std::cout << " block id: " << (*it)->b1->id << " ";
        //(*it)->b1->print_size();
        //std::cout << " block id: " << (*it)->b2->id << " ";
        //(*it)->b2->print_size();
    // ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
  }

  number_of_rows_Aeq = number_of_blocks * 6;
  number_of_contact_forces = number_of_contact_vertices * 3; // force should not have direction...normal of each facet determines the direction.
  number_of_columns_Aeq = number_of_contact_forces;

  //AEQ Aeq(boost::extents[number_of_columns_Aeq][number_of_rows_Aeq]);
  AEQ Aeq(boost::extents[number_of_columns_Aeq][number_of_rows_Aeq]);

  // std::cout << " mt size: " << number_of_columns_Aeq << "  " << number_of_rows_Aeq << std::endl;

  std::fill(Aeq.data(), Aeq.data() + Aeq.num_elements(), 0);

  //std::cout << "GSTAN: Computing Aeq" << std::endl;
  IndexContactInfoPtrMap index_cinfoptr_out;

  gen_Aeq(Aeq, index_cinfoptr_out);

  //std::cout.precision(20);
 // std::cout << "number of columns " << number_of_columns_Aeq << std::endl;
//  print<AEQ>(std::cout, Aeq);

   std::vector<element*>  Aeq_itr_vec, Aeq_D_itr_vec;

   AEQ Aeq_D(boost::extents[number_of_columns_Aeq][number_of_columns_Aeq]);
   std::fill(Aeq_D.data(), Aeq_D.data() + Aeq_D.num_elements(), 0);

   bool quad = false;
   for (VectorIntMap::MapType::const_iterator dit =dummy_manifold_map.begin(); dit != dummy_manifold_map.end(); dit++)
   {
     //std::cout << dit->second << std::endl;
      int number_of_pre_vertices = dit->second;
      for (int i = 0; i < (dit->first)->size(); i++)
      {
        //std::cout << dit->second + i * 3 << std::endl;
        //write D to 2 * D for optimization
        Aeq_D[dit->second + i * 3][dit->second + i * 3] = 2;
        if (!quad)
            quad = true;
      }

   }
  for (int i = 0; i < number_of_columns_Aeq; ++i)
  {
    Aeq_itr_vec.push_back(Aeq.data() + i * number_of_rows_Aeq);
    Aeq_D_itr_vec.push_back(Aeq_D.data() + i * number_of_columns_Aeq);
  }

     // double W[number_of_blocks * 6];
      double W[number_of_rows_Aeq];
      std::fill(W, W + number_of_rows_Aeq, 0);
     // std::cout << "GSTAN: Computing W" << " size: " << sizeof(W) << std::endl;
      gen_weights_vector(W);

/*
      for (int i = 0; i < number_of_rows_Aeq; i++)
      {
        std::cout << "W: " << i << ": " << W[i] << std::endl;
      }
*/

     //  CGAL::Const_oneset_iterator<CGAL::Comparison_result> r(CGAL::EQUAL); //r(CGAL::SMALLER);
        std::vector<CGAL::Comparison_result> r(number_of_rows_Aeq, CGAL::EQUAL);
//        std::fill(r.begin() + number_of_blocks * 6, r.begin() + number_of_rows_Aeq, CGAL::LARGER);


      double max_friction = mu;
     // 1e3; //Solved; tilt angle = 0.4 mu = 1e2 segmenation fault. guess the programe will fail when there is no solution. mu = 0 taking super longer time.

      bool fl[number_of_columns_Aeq];
      std::fill(fl, fl + number_of_columns_Aeq, true);

      double l[number_of_columns_Aeq];
      std::fill(l, l+number_of_columns_Aeq, -1e5);

      for (int i = 0; i < number_of_columns_Aeq; i++)
      {
          if (i%3 == 0)
            l[i] = 0;
          else
            l[i] = -max_friction;

      }

  bool fu[number_of_columns_Aeq];
  std::fill(fu, fu+number_of_columns_Aeq, true); //better bound..otherwise error..

  double u[number_of_columns_Aeq];
  std::fill(u, u+number_of_columns_Aeq, 1e10);

  for (int i = 0; i < number_of_columns_Aeq; i++)
  {
      if (i%3 != 0)
        u[i] = max_friction;

  }

  //double D0[number_of_columns_Aeq];
  //std::fill(D0, D0 + number_of_columns_Aeq, 0);
  //double* D[number_of_columns_Aeq];

  //std::cout << "test: " << D[0][0] << std::endl;

   double c[number_of_columns_Aeq];
   std::fill(c, c+number_of_columns_Aeq, 0);

   int c0 = 0;
   //std::cout << "Running Linear Programming " << std::endl;
  // std::cout << " number_of_columns_Aeq " << number_of_columns_Aeq << std::endl;
  // std::cout << " number_of_rows_Aeq " << number_of_rows_Aeq << std::endl;


   CGAL::Quadratic_program_options options;
   //options.set_auto_validation(true);
   //options.set_verbosity(5);
   options.set_pricing_strategy(CGAL::QP_BLAND);  //although slow but safe. break cycles

if (quad){
  Program lp (number_of_columns_Aeq, number_of_rows_Aeq, Aeq_itr_vec.begin(), W, r.begin(), fl, l, fu, u, Aeq_D_itr_vec.begin(), c, c0);

  clock_t t, t_end;
  t = clock();

  Solution s = CGAL::solve_quadratic_program(lp, ET(), options);
  isFeasible = !s.is_infeasible();
  // vvvvvvvvvvvvvvvvvvvvvvvvvvvvvv Debug Zone vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv

  t = clock() - t;
  time_consumption = ((double)t)/CLOCKS_PER_SEC * 1000;
 // std::cout << " quad time consumption " << time_consumption << " r: " << number_of_rows_Aeq << " c: " << number_of_columns_Aeq << std::endl;
//  std::cout << " time consumption all " << ((double)(t_end - t_start))/CLOCKS_PER_SEC * 1000 << std::endl;
/*
  std::cout << "Obtained Solution " << s << std::endl;
  std::cout << "objective value: " << CGAL::to_double(s.objective_value()) << std::endl;
  std::cout << "is unbounded: " << s.is_unbounded() << std::endl;
  std::cout << " is feasible : " << isFeasible << std::endl;
 */
  // ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^ Debug Zone End ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
  // Find required supports vertex
  this->objective_value = CGAL::to_double(s.objective_value());
  Solution::Variable_value_iterator var_itr = s.variable_values_begin();
  //std::cout << "dummy manifold size: " << dummy_manifold_map.size() << std::endl;

  bool _is_weak;
  for (VectorIntMap::MapType::const_iterator dit = dummy_manifold_map.begin(); dit != dummy_manifold_map.end(); dit++)
  {
      const ContactInfo* _c = index_cinfoptr_out.value(dit->second);
      PWRegion _pwr(_c->f1);
      _is_weak = false;
      for (int i = 0; i < (_c->manifold).size(); ++i)
      {
          int _var_index = dit->second + i * 3; //(3 due to the other two dummy frictions. should be optimized)
          //NOTE: currently only test one supporting position. Due to rounding error, should not use CGAL::to_double(*(var_itr + dit->second)) > 0. Minimum force = 1e1
          double _magnititude = CGAL::to_double(*(var_itr + _var_index));
          if ( _magnititude > 1e0)
          {
              _is_weak = true;
             // Weakspot _weakspot(_c->manifold[i], _magnititude, i);
              Weakspot _weakspot(i, _magnititude); //REVIEW: Is the point in the same order of the variable?
              _pwr.add_weakspot(_weakspot);

             // std::cout << " var: value " << CGAL::to_double(*(var_itr + dit->second)) << std::endl; // << "?>0 " << (CGAL::to_double(*(var_itr + dit->second)) > 0) << std::endl;
             // rcinfo_list_out.push_back(index_cinfoptr_out.value(dit->second));
          }

      }
      if (_is_weak)
      {
        pwr_lo.push_back(_pwr);
      }




  }
}
else
{

    Linear_Program lp (number_of_columns_Aeq, number_of_rows_Aeq, Aeq_itr_vec.begin(), W, r.begin(), fl, l, fu, u, c, c0);

    clock_t t, t_end;
    t = clock();

    Solution s = CGAL::solve_linear_program(lp, ET(), options);

    t = clock() - t;
    time_consumption = ((double)t)/CLOCKS_PER_SEC * 1000;
//    std::cout << " linear time consumption " << time_consumption << std::endl;

    isFeasible = !s.is_infeasible();

}
//std::cout << "is valid: " << s.is_valid() << std::endl;
//  Solution::Variable_value_iterator var_itr = s.variable_values_begin() + 10;
 // std::cout << CGAL::to_double(*var_itr) << std::endl;
    //Debug Zone ============================================================
    /*
    Solution::Variable_value_iterator x = s.variable_values_begin();
    Eigen::VectorXd evalV(number_of_contact_forces);
    int count = 0;
    for (x; x != s.variable_values_end(); ++x)
    {

      //std::cout << count << " : " << (*x).numerator()/(*x).denominator() << std::endl;
      //evalV(count) = (*x).numerator()/(*x).denominator();
      evalV(count) = CGAL::to_double(*x);
      ++count;
    }



    Matrix evalM(number_of_rows_Aeq, number_of_columns_Aeq);
    for (int i = 0; i < number_of_rows_Aeq; ++i)
      for (int j = 0 ; j < number_of_columns_Aeq; ++j)
        evalM(i, j) = CGAL::to_double(Aeq[j][i]);
      }

  Eigen::VectorXd resultV = evalM * evalV;
  std::cout << evalM << std::endl;
  std::cout << " evalV: " << std::endl;
  std::cout << evalV << std::endl;
  std::cout << "\n resultV: " << std::endl;
  std::cout << resultV << std::endl;
  */
  //Debug Zone End ===============================================
  }
  void GSS::gen_weights_vector(double* W)
  {
    //   double w[] = {0,0,2400,0,0,0,0,0,4000,0,0,0 };
    //   std::copy(w, w+12, W);
    for (int i = 0; i < number_of_blocks; ++i)
    {
      //ET w[] = {ET(0),ET(0), ET(block_weight_map.value(i)), ET(0),ET(0),ET(0)};
     // std::cout << "weigths: id " << i  << std::endl;
     // std::cout << "weigths: id " << i << "  " << block_weight_map.value(i) << std::endl;

      double w[] = {0, 0, block_weight_map.value(i), 0, 0, 0};
      std::copy(w, w+6, W+i*6);
    }

    /*
    double w[] = {0,0,32,0,0,0,0,0,8,0,0,0 }; //block 0, block 1
    //double w[] = {0,0,32,0,0,0}; //block 0, block 1 Note:: CGAL express the constraint as Ax = B, therefore, w should be positive..
    //std::copy(w, w+6, W);
    std::copy(w, w+12, W);
    */
  }

  void GSS::gen_Aeq(AEQ& Aeq, IndexContactInfoPtrMap& index_cinfoptr_out)
  {

    element* begin_ptr = Aeq.data();

    ContactInfoList::const_iterator cilit = contact_info_list.begin();

    int number_of_pre_vertices = 0;


    size_type previous_facets_data, block_index;

    for (cilit; cilit != contact_info_list.end(); ++cilit)
     {
        //ContactInfo* cinfo =  &**cilit;
        const ContactInfo* cinfo =  *cilit;

        previous_facets_data = number_of_rows_Aeq * number_of_pre_vertices;

        //if (cilit->b1->id!= -1)
        if (cinfo->b1->id >= 0)
        {

          if (cinfo->b2->id == -2)
          {
            dummy_manifold_map.setValue(&(cinfo->manifold), number_of_pre_vertices);
            index_cinfoptr_out.setValue(number_of_pre_vertices, cinfo);
          }
          //std::cout << " process block " << cinfo->b1->id << std::endl;
          block_index = previous_facets_data + cinfo->b1->id * 6;// 6 = six rows per block facet contact
          block_j_facet_k_column(begin_ptr + block_index, cinfo->manifold, cinfo->b1vecs, cinfo->b1_centroid); //process b1

        }

        if (cinfo->b2->id >= 0)
        {

          block_index = previous_facets_data + cinfo->b2->id * 6;// 6 = six rows per block facet contact
          block_j_facet_k_column(begin_ptr + block_index, cinfo->manifold, cinfo->b2vecs, cinfo->b2_centroid); //process b2
        }

     number_of_pre_vertices += cinfo->manifold.size() * 3;
    }

  }

  void GSS::block_j_facet_k_column(element* facet_k_start, const std::vector<Point_3>& manifold, const std::vector<Vector_3>& vecs, const Point_3& centroid) //each facet_i will inclulde at most 2 contact facets
  {
    //std::cout << " facet k " << facet_k << "  block " <<  cinfo.block_id << std::endl;


     for (int i = 0; i < manifold.size(); i++)
     {
        //std::cout << "################ " << i <<  " cinfo block_id " << cinfo.block_id <<  std::endl;
        Vector_3 v_ij = centroid - manifold[i];
        //std::cout << "calculate v_ij " << " centroid " << centroid << " - " << " contact_vertex " << contact_vertex << " = " << v_ij << std::endl;
        //element* _facet_k_block_j_vertex_i_origin = facet_k_start + i * number_of_rows_Aeq * 3 + block_index;
        element* _facet_k_block_j_vertex_i_origin = facet_k_start + i * number_of_rows_Aeq * 3;
        //std::cout << "   index outside function " << _facet_k_block_j_vertex_i_origin << std::endl;
        block_j_facet_k_vertex_i_column(_facet_k_block_j_vertex_i_origin, v_ij, vecs);//, cinfo);
     }

     //std::cout << " facet k " << facet_k << "  block " <<  cinfo.block_id << "  PROCESS END" << std::endl;

  }
void GSS::block_j_facet_k_vertex_i_column(element* data, const Vector_3& v_ij, const std::vector<Vector_3>& vecs)

{

      //Vector_3 normal(0,0,-1);
      Vector_3 normal = vecs[0]; //normal
      //std::cout << "index test: " <<  data <<  " normal " << normal << "  " << std::endl;
      Vector_3 tk1 = vecs[1];
      //std::cout << "index test: " <<  data <<  " tk1 " << tk1 << "  " << std::endl;
      Vector_3 tk2 = vecs[2];
      //std::cout << "index test: " <<  data <<  " tk2 " << tk2 << "  " << std::endl;
      Vector_3 normal_v = CGAL::cross_product(normal, v_ij);
     //std::cout << "v_ij " << v_ij << " normal of v " <<  normal_v << std::endl;
      Vector_3 tk1_v = CGAL::cross_product(tk1, v_ij);
      Vector_3 tk2_v = CGAL::cross_product(tk2, v_ij);


     double column_v_normal[] = {normal[0], normal[1], normal[2], normal_v[0], normal_v[1], normal_v[2]};
     double column_v_tk1[] = {tk1[0], tk1[1], tk1[2], tk1_v[0], tk1_v[1], tk1_v[2]};
     double column_v_tk2[] = {tk2[0], tk2[1], tk2[2], tk2_v[0], tk2_v[1], tk2_v[2]};

    // ET column_v_normal[] = {ET(normal[0]), ET(normal[1]), ET(normal[2]), ET(normal_v[0]), ET(normal_v[1]), ET(normal_v[2])};
    // ET column_v_tk1[] = {ET(tk1[0]), ET(tk1[1]), ET(tk1[2]), ET(tk1_v[0]), ET(tk1_v[1]), ET(tk1_v[2])};
    // ET column_v_tk2[] = {ET(tk2[0]), ET(tk2[1]), ET(tk2[2]), ET(tk2_v[0]), ET(tk2_v[1]), ET(tk2_v[2])};
     //double column_v_tk1[] = {0,0,0,0,0,0};
     //double column_v_tk2[] = {0,0,0,0,0,0};
     //debug ====================================
      /**
      double test;
      if (fabs(fabs(normal[2]) - 1) < 0.1)
      {
        if (normal[2] < 0)
          test = -.99999999999999994;
        else
          test = .99999999999999994;
      }

     double column_v_normal[] = {0, 0, test, 0, 0, 0};
     double column_v_tk1[] = {0,0,0,0,0,0};
     double column_v_tk2[] = {0,0,0,0,0,0};
     **/
     //debug End =================================

     std::copy(column_v_normal, column_v_normal + 6, data);
     std::copy(column_v_tk1, column_v_tk1 + 6, data + number_of_rows_Aeq);
     std::copy(column_v_tk2, column_v_tk2 + 6, data + number_of_rows_Aeq * 2);

}
int GSS::getTimeConsumption()
{
    return time_consumption;
}
