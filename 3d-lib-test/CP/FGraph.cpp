 #include "FGraph.h"

FGraph::FGraph(std::vector<Block_3*>& block_list)
{
    for(std::vector<Block_3*>::iterator bit = block_list.begin(); bit != block_list.end(); ++bit)
    {
        for (std::vector<const Facet*>::iterator fit = ((*bit)->facet_sorted).begin(); fit != ((*bit)->facet_sorted).end(); ++fit)
        {
            VertexDescriptor v = g.add_vertex();
            facet_gv_map.setValue(*fit, v);
            gv_facet_map.setValue(v, *fit);
        }
    }
}
//TODO_Fixed: should not include side supporters. Fix: check it when create_contact.
void FGraph::create_contact(const Facet* f_supported, const Block_3* b_supported, const Facet* f_supporting)
{
    VertexDescriptor v_supporting = facet_gv_map.value(f_supporting);
    VertexDescriptor v_supported = facet_gv_map.value(f_supported);
    //check if any edge exist between v_supporting and v_supported
    if (!boost::edge(v_supported, v_supporting, g).second)
    {
        //g.add_edge(v_supporting, v_supported);
        g.add_edge(v_supported, v_supporting);
        //b_gv_supported_map.setValue(b_supporting, v_supporting);
        b_gv_supported_map.setValue(b_supported, v_supported);
    }

}

void FGraph::remove_contact(const Facet* f_supported, const Block_3* b_supported, const Facet* f_supporting)
{
    VertexDescriptor v_supporting = facet_gv_map.value(f_supporting);
    VertexDescriptor v_supported = facet_gv_map.value(f_supported);
    g.remove_edge(v_supported, v_supporting);
    //std::cout << "before erase key: " << std::endl;
    b_gv_supported_map.erase(b_supported);
    //std::cout << "after erase key " << std::endl;
}

bool FGraph::find_base_supporters(const Block_3* b_query, std::vector<const Facet*>& f_out)
{
    VertexDescriptor v_query = b_gv_supported_map.value(b_query);

    return find_base_supporters(v_query, f_out);
}
bool FGraph::find_base_supporters(const Facet* f_query, std::vector<const Facet*>& f_out)
{
    //find parents of node f_query;
    VertexDescriptor  v_query = facet_gv_map.value(f_query);
    return find_base_supporters(v_query, f_out);
}

bool FGraph::find_base_supporters(const VertexDescriptor v_query, std::vector<const Facet*>& f_out)
{
    AdjItr ait, ait_end;
    //REVIEW: first only look at immediate parents
    for (boost::tie(ait, ait_end) = boost::adjacent_vertices(v_query, g); ait != ait_end; ++ ait)
    {
        f_out.push_back(gv_facet_map.value(*ait));
    }

   return !f_out.empty();
}
