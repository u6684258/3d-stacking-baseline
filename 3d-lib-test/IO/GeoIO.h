#ifndef GEOIO_H
#define GEOIO_H
#ifndef BASIC_TYPES_H
#include "../basic.h"
#endif

#ifndef GLOBAL_STABILITY_S_H
#include "../globstan/GlobalStabilityS.h"
#endif

#include <iostream>
#include <fstream>
#include <string>
namespace GEOIO{


void gen_geomview_off_test(std::vector<std::vector<Point_2_EE> >& pts_vec, std::ofstream& file, size_t dim=2);

void gen_contact_info_off(std::list<ContactInfoPtr>& contact_info_list, std::string file_dir);

void print_facet(const Facet*& f);

template <typename PT>
void gen_geomview_off(std::vector<std::vector<PT> >& pts_vec, std::ofstream& file, size_t dim=2)
{
    file << "OFF\n";
    //find the number of polygons
    //add base plane
    if (dim == 3)
    {std::vector<PT> base_plane;

    base_plane.push_back(PT(-100,-100,0));
    base_plane.push_back(PT(100,-100,0));
    base_plane.push_back(PT(100,100,0));
    base_plane.push_back(PT(-100,100,0));
    pts_vec.push_back(base_plane);
    }
    int number_of_facets = pts_vec.size();
    int number_of_vertices = 0;
    int number_of_edges = 0;
    int vertices_index[number_of_facets];
    for (int i = 0; i < pts_vec.size(); i++)
    {
        if (pts_vec[i].size() == 1 && dim == 3)
        {
            PT pt = pts_vec[i][0];
            pts_vec[i].push_back(PT(pt[0] - 1, pt[1] - 1, pt[2] - 1));
            pts_vec[i].push_back(PT(pt[0] + 1, pt[1] + 1, pt[2] + 1));

        }

        vertices_index[i] = number_of_vertices;
        number_of_vertices += pts_vec[i].size();

    }
    number_of_edges = number_of_vertices;
    file << number_of_vertices << " " << number_of_facets << " " << number_of_edges << "\n";

    for (int i = 0; i < pts_vec.size(); i++)
    {
        for (int j = 0; j < pts_vec[i].size(); j++)
        {
            if (dim == 2)
                file << pts_vec[i][j][0] << " " << pts_vec[i][j][1] << " " << 1 << " \n";
            else
                file << pts_vec[i][j][0] << " " << pts_vec[i][j][1] << " " << pts_vec[i][j][2] << " \n";
        }
    }
    for (int i = 0; i < pts_vec.size(); i++)
    {
        file << pts_vec[i].size() << " ";
        for (int index = vertices_index[i]; index < vertices_index[i] + pts_vec[i].size(); index++)
            file << index << " ";
        if (i%6 == 0)
            file << "0 0 0 1";
        else if (i%6 == 1)
            file << "0 1 0 1";
        else if (i%6 == 2)
            file << "0 0 1 1";
        else if (i%6 == 3)
            file << "0 1 1 1";
        else if (i%6 == 4)
            file << "1 0 1 1";
        else if (i%6 == 5)
            file << "1 1 0 1";
        file << "\n";
    }

}



}


#endif
