#include "Visual.h"

namespace VISUAL
{

void visualize_facets(std::list<const Facet*>& facet_l)
{

}
void visualize_adjustment(std::list<Block_3*>& block_vec, std::list<PWRegion>& regions, Block_3* block, const Vector_3& adjustment)
{
    GVS gvs(CGAL::Bbox_3(0,0,0,100,100,100));

    gvs.clear();
    //GVS gvs( CGAL::Bbox_3(0, 0, 0, 10, 1, 1) );
    gvs.set_line_width(4);
    gvs.set_bg_color(CGAL::Color(0,200,200));
    gvs.set_vertex_radius(2);

    int counter = 0;
    for (std::list<Block_3*>::iterator bit = block_vec.begin(); bit != block_vec.end(); ++bit)
    {

        if (counter%3 == 0)
        {
            gvs << CGAL::BLUE;
        }else if (counter%3 == 1)
        {
            gvs << CGAL::RED;
        }else
            gvs << CGAL::GREEN;

        gvs << *((*bit)->get_polyhedron());
        ++counter;
    }
    gvs << CGAL::BLACK;
    Point_3& centroid = block->comp_centroid();

    //Point_3 _adjustment = centroid + adjustment * 20;
    Point_3 _adjustment = centroid + (adjustment/sqrt(adjustment*adjustment))*15 ;
    Segment_3 adjustment_seg(centroid, _adjustment);
    gvs << adjustment_seg;
    Sphere arrow_head(_adjustment, 5);
    gvs << arrow_head;

    Point_3 _actual_adjustment = centroid + adjustment;
    //Segment_3 _actual_adjustment_seg(centroid, _actual_adjustment);
    Sphere actual_arrow_head(_actual_adjustment, 5);
    //gvs << CGAL::WHITE;
    //gvs << actual_arrow_head;

    for (std::list<PWRegion>::iterator pwr_it = regions.begin(); pwr_it != regions.end(); ++pwr_it)
    {
        std::vector<Weakspot>& pts = pwr_it->getWeakspot_v();
        for (int i = 0; i < pts.size(); ++i)
        {
            //double _r = pts[i].magnititude/1e4 < 1e-2? 1:pts[i].magnititude/1e4;
            double _mag = pts[i].magnititude;
            double _r = 1;
            std::cout << "magnititude : " << _mag << std::endl;
            _r = _mag/1e1 < 1?1: _mag/1e1;
            Sphere s(pts[i].weak_point, _r);
            gvs << s;
        }
    }


     std::cout << "Enter a key to finish" << std::endl;
     char ch;
     std::cin >> ch;

}
void visualize_blocks_pwregion(std::list<Block_3*>& block_vec, std::list<PWRegion>& regions)
{
    GVS gvs(CGAL::Bbox_3(0,0,0,100,100,100));

    gvs.clear();
    //GVS gvs( CGAL::Bbox_3(0, 0, 0, 10, 1, 1) );
    gvs.set_line_width(4);
    gvs.set_bg_color(CGAL::Color(0,200,200));
    gvs.set_vertex_radius(2);

    int counter = 0;
    for (std::list<Block_3*>::iterator bit = block_vec.begin(); bit != block_vec.end(); ++bit)
    {

        if (counter%3 == 0)
        {
            gvs << CGAL::BLUE;
        }else if (counter%3 == 1)
        {
            gvs << CGAL::RED;
        }else
            gvs << CGAL::GREEN;

        gvs << *((*bit)->get_polyhedron());
        ++counter;
    }
    gvs << CGAL::BLACK;
    for (std::list<PWRegion>::iterator pwr_it = regions.begin(); pwr_it != regions.end(); ++pwr_it)
    {
        //std::cout << "pwr_rt_size " << pwr_it->getWeakspot_v().size() << std::endl;
        std::vector<Weakspot>& pts = pwr_it->getWeakspot_v();
        for (int i = 0; i < pts.size(); ++i)
        {
            //double _r = pts[i].magnititude/1e4 < 1e-2? 1:pts[i].magnititude/1e4;
            double _mag = pts[i].magnititude;
            double _r = 1;
            std::cout << "magnititude : " << _mag << std::endl;
            _r = _mag/1e1 < 1?1: _mag/1e1;
            Sphere s(pts[i].weak_point, _r);
            gvs << s;
        }
    }


     std::cout << "Enter a key to finish" << std::endl;
     char ch;
     std::cin >> ch;


}

void visualize_blocks_pts(std::list<Block_3*>& block_vec, std::vector<Point_3>& pts)
{
    GVS gvs(CGAL::Bbox_3(0,0,0,100,100,100));
    gvs.clear();
    //GVS gvs( CGAL::Bbox_3(0, 0, 0, 10, 1, 1) );
    gvs.set_line_width(4);
    gvs.set_bg_color(CGAL::Color(0,200,200));
    gvs.set_vertex_radius(2);

    int counter = 0;
    for (std::list<Block_3*>::iterator bit = block_vec.begin(); bit != block_vec.end(); ++bit)
    {

        if (counter%3 == 0)
        {
            gvs << CGAL::BLUE;
        }else if (counter%3 == 1)
        {
            gvs << CGAL::RED;
        }else
            gvs << CGAL::GREEN;
    //all_blocks[i]->reset();
        gvs << *((*bit)->get_polyhedron());
        ++counter;
    }
    gvs << CGAL::BLACK;
    for (int i = 0; i < pts.size(); ++i)
    {
        Sphere s(pts[i], 2);
        gvs << s;
    }

     std::cout << "Enter a key to finish" << std::endl;
     char ch;
     std::cin >> ch;

}
    void visualize_blocks(std::list<Block_3*>& block_vec, bool show_last)
    {
        GVS gvs(CGAL::Bbox_3(0,0,0,200,200,200));
        gvs.clear();
        //GVS gvs( CGAL::Bbox_3(0, 0, 0, 10, 1, 1) );
        gvs.set_line_width(4);
        gvs.set_bg_color(CGAL::Color(0,200,200));
        gvs.set_vertex_radius(2);

        int counter = 0;
        //std::cout << "show last " << show_last << std::endl;
        for (std::list<Block_3*>::iterator bit = block_vec.begin(); bit != block_vec.end(); ++bit)
        {
            //std::cout << counter << "  " << block_vec.size() << std::endl;
            if (counter == block_vec.size() - 1&& show_last){
            //    std::cout << "show black" << std::endl;
                gvs << CGAL::YELLOW;
            }
            else if (counter%3 == 0){
                gvs << CGAL::BLUE;
            }
            else if (counter%3 == 1){
                gvs << CGAL::RED;
            }
            else
                gvs << CGAL::GREEN;
        //all_blocks[i]->reset();
            gvs << *((*bit)->get_polyhedron());
            ++counter;

    }
         std::cout << "Enter a key to finish" << std::endl;
         char ch;
         std::cin >> ch;

    }



}
