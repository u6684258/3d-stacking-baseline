#include "SGraph.h"

SGraph::SGraph(std::vector<Block_3*>& block_v, const Block_3* tray_ptr)
{
    for(std::vector<Block_3*>::const_iterator bit = block_v.begin(); bit != block_v.end(); ++bit){
        VertexProperty vpro(-1);
        for (std::vector<const Facet*>::iterator fit = ((*bit)->facet_sorted).begin(); fit != ((*bit)->facet_sorted).end(); ++fit){
            this->facet_block_m.setValue(*fit, *bit);
        }
        if (*bit == tray_ptr)
            vpro.depth = 0;
        VertexDescriptor vertex = g.add_vertex(vpro);
        this->block_vertex_m.setValue(*bit, vertex);

    }
    //std::cout << "size: " << this->facet_block_m.size() << std::endl;
}

//TODO_Fixed: should not include side supporters. Fix: check it when create_contact.
void SGraph::create_contact(const Facet* f_supported, const Block_3* b_supported, const Facet* f_supporting, const Block_3* b_supporting)
{
  // VertexDescriptor v_supporting = facet_gv_map.value(f_supporting);
  // VertexDescriptor v_supported = facet_gv_map.value(f_supported);
  VertexDescriptor v_supporting = this->block_vertex_m.value(b_supporting);
  VertexDescriptor v_supported = this->block_vertex_m.value(b_supported);

  //NOTE: assert: b_supporting already exits in the graph
  size_t depth = (g[v_supporting]).depth;

  //check if any edge exist between v_supporting and v_supported
  if (!boost::edge(v_supporting, v_supported, g).second)
  {
     ContactRelation relation(f_supporting, f_supported);
     g.add_edge(v_supporting, v_supported, relation);
     //std::cout << f_supported->plane() << "  " << f_supporting->plane() << std::endl;
     g[v_supported].depth = depth + 1;
     /*
     std::cout << " type " <<  b_supported->type << " supported plane" << f_supported->plane() << std::endl;
     InEdgeItr eit, eit_end;
     for(boost::tie(eit, eit_end) = boost::in_edges(v_supported, g); eit != eit_end; ++eit){
         std::cout << " created spted plane " << g[*eit].spted_f->plane() << std::endl;
          std::cout << " created spting plane " << g[*eit].spting_f->plane() << std::endl;
     }
     */

  }
 else
    std::cerr << "Error: " << " Trying to add edge between two already connected vertices" << std::endl;
}

void SGraph::remove_contact(const Facet* f_supported,  const Block_3* b_supported, const Facet* f_supporting, const Block_3* b_supporting)
{
    VertexDescriptor v_supporting = this->block_vertex_m.value(b_supporting);
    VertexDescriptor v_supported = this->block_vertex_m.value(b_supported);
    g.remove_edge(v_supporting, v_supported);

    //std::cout << "before erase key: " << std::endl;
    //b_gv_supported_map.erase(b_supported);
    //std::cout << "after erase key " << std::endl;
}
void SGraph::sort_block_list(std::list<Block_3*>& block_lo, bool is_descending)
{
    block_comparator block_comparator_func(&g, &block_vertex_m, is_descending);
    block_lo.sort(block_comparator_func);
}
void SGraph::sort_pwr_list(std::list<PWRegion>& pwr_lo, bool is_descending)
{
    pwr_comparator pwr_comparator_func(&g, &block_vertex_m, is_descending);
    pwr_lo.sort(pwr_comparator_func);

}
void SGraph::sort_facet_list(std::list<const Facet*>& facet_lo, bool is_descending){

    facet_comparator facet_comparator_func(&g, &block_vertex_m, &facet_block_m, is_descending);
    facet_lo.sort(facet_comparator_func);
}
void SGraph::find_supported_facet_list(const Block_3* spting_b, const Facet* spting_f, std::list<const Facet*>& spted_facet_lo){
    VertexDescriptor v_supporting = this->block_vertex_m.value(spting_b);
    OutEdgeItr eit, eit_end;

    for(boost::tie(eit, eit_end) = boost::out_edges(v_supporting, g); eit != eit_end; ++eit){
        if (g[*eit].spting_f == spting_f){
            spted_facet_lo.push_back(g[*eit].spted_f);
        }
    }
}
void SGraph::find_supporting_facet(const Block_3* spted_b, const Facet* spted_f, const Facet*& fo){
    VertexDescriptor v_supported = this->block_vertex_m.value(spted_b);
    InEdgeItr eit, eit_end;
    for(boost::tie(eit, eit_end) = boost::in_edges(v_supported, g); eit != eit_end; ++eit){
        //std::cout << "edges: " << spted_f->plane() << std::endl;
        //std::cout << "spted f " << g[*eit].spted_f->plane() << std::endl;
        //std::cout << "spted f " << g[*eit].spting_f << std::endl;
        if (g[*eit].spted_f == spted_f){
            fo = g[*eit].spting_f;
            return;
            //std::cout << "spting_f " <<g[*eit].spting_f->plane() << std::endl;
        }
    }
}
size_t SGraph::find_block_depth(const Block_3* b) {
    return g[this->block_vertex_m.value(b)].depth;
}
