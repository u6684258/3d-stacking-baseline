#ifndef FGRAPH_H
#define FGRAPH_H
#ifndef BASIC_TYPES_H
#include "../basic.h"
#endif
#ifndef BLOCK_3_H
#include "../Block_3.h"
#endif
#include <boost/graph/directed_graph.hpp>
#include <boost/graph/adjacency_list.hpp>

typedef boost::directed_graph<> Graph;
class FGraph
{
    //There are quite a few faces
    typedef boost::graph_traits<Graph>::vertex_descriptor VertexDescriptor; //const&
    typedef SMeshLib::PropertyMap<const Facet *, VertexDescriptor> FacetVertexMap; //TODO: replace with boost's own property map
    typedef SMeshLib::PropertyMap<VertexDescriptor, const Facet *> VertexFacetMap;
    typedef SMeshLib::PropertyMap<const Block_3*, VertexDescriptor> BlockVertexMap;
    typedef boost::graph_traits<Graph>::adjacency_iterator AdjItr;

    public:
        Graph g;
        FacetVertexMap facet_gv_map;
        VertexFacetMap gv_facet_map;
        BlockVertexMap b_gv_supported_map; //map stores which facet(vertex) of the block has been supported.

        FGraph(){}
        FGraph(std::vector<Block_3*>& block_list);
        //void create_contact(const Facet* f_supporting, const Facet* f_supported);
        void create_contact(const Facet* f_supported, const Block_3* b_supported, const Facet* f_supporting);
        void remove_contact(const Facet* f_supported,  const Block_3* b_supported, const Facet* f_supporting);
        bool find_base_supporters(const Facet* f_query, std::vector<const Facet*>& f_out);
        bool find_base_supporters(const Block_3* b_query, std::vector<const Facet*>& f_out);
    private:
        bool find_base_supporters(const VertexDescriptor v, std::vector<const Facet*>& f_out);
};
#endif
