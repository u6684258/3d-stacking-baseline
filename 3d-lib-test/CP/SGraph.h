#ifndef SGRAPH_H
#define SGRAPH_H
#ifndef BASIC_TYPES_H
#include "../basic.h"
#endif
#ifndef BLOCK_3_H
#include "../Block_3.h"
#endif

#ifndef PWREGION_H
#include "../globstan/PWRegion.h"
#endif

#include <boost/graph/directed_graph.hpp>
#include <boost/graph/adjacency_list.hpp>


class SGraph
{
private:
    struct VertexProperty
    {
        size_t depth;
        VertexProperty(size_t depth):depth(depth){}
    };
    struct ContactRelation
    {
        const Facet* spting_f;
        const Facet* spted_f;
        ContactRelation(const Facet* spting_f, const Facet* spted_f):spted_f(spted_f), spting_f(spting_f){}
    };

public:
    //There are quite a few faces
    //vertex property, edge property, graph property
    typedef boost::directed_graph<VertexProperty, ContactRelation, boost::no_property> Graph;
    //typedef boost::property_map<Graph, VertexProperty>::type VertexPropertyType;

    typedef boost::graph_traits<Graph>::vertex_descriptor VertexDescriptor; //const&
    typedef SMeshLib::PropertyMap<const Facet *, VertexDescriptor> FacetVertexMap; //TODO: replace with boost's own property map
    typedef SMeshLib::PropertyMap<VertexDescriptor, const Facet *> VertexFacetMap;
    typedef SMeshLib::PropertyMap<const Block_3*, VertexDescriptor> BlockVertexMap;
    typedef boost::graph_traits<Graph>::adjacency_iterator AdjItr;
    typedef boost::graph_traits<Graph>::out_edge_iterator OutEdgeItr;
    typedef boost::graph_traits<Graph>::in_edge_iterator InEdgeItr;
    typedef  SMeshLib::PropertyMap<const Facet*, Block_3*> FacetBlockPM;

    Graph g;
    //FacetVertexMap facet_gv_map;
    //VertexFacetMap gv_facet_map;
    //BlockVertexMap b_gv_supported_map; //map stores which facet(vertex) of the block has been supported.
    BlockVertexMap block_vertex_m;
    FacetBlockPM facet_block_m;
    SGraph(){}
    SGraph(std::vector<Block_3*>& block_vec, const Block_3* tray);
    //void create_contact(const Facet* f_supporting, const Facet* f_supported);
    void create_contact(const Facet* f_supported, const Block_3* b_supported, const Facet* f_supporting, const Block_3* b_supporting);
    void remove_contact(const Facet* f_supported,  const Block_3* b_supported, const Facet* f_supporting, const Block_3* b_supporting);
    void sort_block_list(std::list<Block_3*>& block_l, bool is_descending=false);
    void sort_pwr_list(std::list<PWRegion>& pwr_l, bool is_descending=false);
    void sort_facet_list(std::list<const Facet*>& facet_l, bool is_descending=false);
    void find_supported_facet_list(const Block_3* spting_b, const Facet* spting_f, std::list<const Facet*>& spted_facet_lo);
    void find_supporting_facet(const Block_3* spted_b, const Facet* spted_f, const Facet*& fo);
    size_t find_block_depth(const Block_3* b);
private:
    struct block_comparator
    {
        public:
                bool descending;
                const Graph* g_ptr;
                const BlockVertexMap* block_vertex_m_ptr;
                block_comparator(const Graph* g_ptr, const BlockVertexMap* block_vertex_m_ptr,  const bool& descending = true) : descending(descending), g_ptr(g_ptr), block_vertex_m_ptr(block_vertex_m_ptr)
                {}
                bool operator() (const Block_3 *b1, const Block_3 *b2)
                {
                        if (descending)
                            return (*g_ptr)[block_vertex_m_ptr->value(b1)].depth > (*g_ptr)[block_vertex_m_ptr->value(b2)].depth;
                        else
                            return (*g_ptr)[block_vertex_m_ptr->value(b1)].depth < (*g_ptr)[block_vertex_m_ptr->value(b2)].depth;

                }
    };
    struct pwr_comparator
    {
        public:
                bool descending;
                const Graph* g_ptr;
                const BlockVertexMap* block_vertex_m_ptr;
                pwr_comparator(const Graph* g_ptr, const BlockVertexMap* block_vertex_m_ptr, const bool& descending = true) : descending(descending), g_ptr(g_ptr), block_vertex_m_ptr(block_vertex_m_ptr)
                {}
                bool operator() (const PWRegion& r1, const PWRegion& r2)
                {

                        if (descending)
                            return (*g_ptr)[block_vertex_m_ptr->value(r1.block)].depth > (*g_ptr)[block_vertex_m_ptr->value(r2.block)].depth;
                        else
                            return (*g_ptr)[block_vertex_m_ptr->value(r1.block)].depth < (*g_ptr)[block_vertex_m_ptr->value(r2.block)].depth;

                }
    };
    struct facet_comparator{
        public:
                bool descending;
                const Graph* g_ptr;
                const BlockVertexMap* block_vertex_m_ptr;
                const FacetBlockPM* facet_block_m_ptr;
                facet_comparator(const Graph* g_ptr, const BlockVertexMap* block_vertex_m_ptr, const FacetBlockPM* facet_block_m_ptr, const bool& descending = true) : descending(descending), g_ptr(g_ptr), block_vertex_m_ptr(block_vertex_m_ptr), facet_block_m_ptr(facet_block_m_ptr){}
                bool operator() (const Facet* f1, const Facet* f2){
                    /*
                        std::cout << f1->plane() << std::endl;
                        std::cout << "NULL: " << (NULL == facet_block_m_ptr) << std::endl;
                        std::cout << "size: " << facet_block_m_ptr->size() << std::endl;
                        std::cout << "f1 has key: " << facet_block_m_ptr->hasKey(f1) << std::endl;
                        std::cout << "f2 has key: " << facet_block_m_ptr->hasKey(f2) << std::endl;
                        */
                        Block_3* b1 = facet_block_m_ptr->value(f1);
                        //b1->print_size();
                        Block_3* b2 = facet_block_m_ptr->value(f2);
                        //b2->print_size();
                        size_t b1_depth = (*g_ptr)[block_vertex_m_ptr->value(b1)].depth;
                        size_t b2_depth = (*g_ptr)[block_vertex_m_ptr->value(b2)].depth;
                        if (descending){
                                //if (b1->facet_maxr(f1) <)
                            if (b1_depth == b2_depth){
                                const Facet* f1_opposite = b1->find_opposite_facet(f1);
                                const Facet* f2_opposite = b2->find_opposite_facet(f2);
                                double d1 = b1->comp_centroid()[2] + b1->centroid_facet_distance(f1_opposite);
                                double d2 = b2->comp_centroid()[2] + b2->centroid_facet_distance(f2_opposite);
                                //return b1->facet_maxr(f1) > b2->facet_maxr(f2);
                                return d1 < d2;
                                }
                            else
                                return b1_depth < b2_depth;
                        }
                        else{
                                if (b1_depth == b2_depth){
                                    const Facet* f1_opposite = b1->find_opposite_facet(f1);
                                    const Facet* f2_opposite = b2->find_opposite_facet(f2);
                                    double d1 = b1->comp_centroid()[2] + b1->centroid_facet_distance(f1_opposite);
                                    double d2 = b2->comp_centroid()[2] + b2->centroid_facet_distance(f2_opposite);
                                    //return b1->facet_maxr(f1) > b2->facet_maxr(f2);
                                    return d1 > d2;
                                    //return b1->facet_maxr(f1) < b2->facet_maxr(f2);
                                }
                                else
                                    b1_depth > b2_depth;
                            }

                }
    };
};
#endif
