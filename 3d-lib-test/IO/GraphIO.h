#ifndef GRAPHIO_H
#define GRAPHIO_H

#ifndef FGRAPH_H
#include "../CP/FGraph.h"
#endif
#include <boost/graph/graphviz.hpp>
namespace GRAPHIO
{
    void save_graph(FGraph& fgraph)
    {
        boost:write_graphviz(std::cout, fgraph.g);
    }
    void convert_to_block_graph()
    {
        
    }


};
#endif
