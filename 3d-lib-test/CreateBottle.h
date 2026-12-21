#ifndef CREATEBOTTLE_H
#define CREATEBOTTLE_H

// A modifier creating a triangle with the incremental builder.
template <class HDS>
class CreateBottle : public CGAL::Modifier_base<HDS>
{
public:
	double w, l, h, tw, tl, th; //bw: width of the bottom facet. tw: widht of the top facet

	CreateBottle(){}
	CreateBottle(double w, double l, double h, double tw, double tl, double th) : w(w), l(l), h(h), tw(tw), tl(tl), th(th)
	{}

	void operator()(HDS& hds)
	{
		CGAL::Polyhedron_incremental_builder_3<HDS> B(hds, true);
		typedef typename HDS::Vertex Vertex;
		typedef typename Vertex::Point Point;
		B.begin_surface(12,10,40);
		// vertices of the bottom and neck facets
		B.add_vertex( Point( -w/2, -l/2, 0));
		B.add_vertex( Point( -w/2, l/2, 0));
		B.add_vertex( Point( w/2, l/2, 0));
		B.add_vertex( Point( w/2, -l/2, 0));

		B.add_vertex( Point( -w/2, -l/2, h));
		B.add_vertex( Point( -w/2, l/2, h));
		B.add_vertex( Point( w/2, l/2, h));
		B.add_vertex( Point( w/2, -l/2, h));

		// vertices of the top facets
        double _thz = th + h;
        B.add_vertex(Point( -tw/2, -tl/2, _thz ));
		B.add_vertex(Point( -tw/2, tl/2, _thz));
		B.add_vertex(Point( tw/2, tl/2, _thz));
		B.add_vertex(Point( tw/2, -tl/2, _thz));

        //bottom  and side facets
        //facet 0
        B.begin_facet();
        B.add_vertex_to_facet( 0);
        B.add_vertex_to_facet( 1);
        B.add_vertex_to_facet( 2);
        B.add_vertex_to_facet( 3);
        B.end_facet();
        //facet 1
        B.begin_facet();
        B.add_vertex_to_facet(1);
        B.add_vertex_to_facet(0);
        B.add_vertex_to_facet(4);
        B.add_vertex_to_facet(5);
        B.end_facet();
        //facet 2
        B.begin_facet();
        B.add_vertex_to_facet(3);
        B.add_vertex_to_facet(2);
        B.add_vertex_to_facet(6);
        B.add_vertex_to_facet(7);
        B.end_facet();
        //facet 3
        B.begin_facet();
        B.add_vertex_to_facet(2);
        B.add_vertex_to_facet(1);
        B.add_vertex_to_facet(5);
        B.add_vertex_to_facet(6);
        B.end_facet();
        //facet 4
        B.begin_facet();
        B.add_vertex_to_facet(0);
        B.add_vertex_to_facet(3);
        B.add_vertex_to_facet(7);
        B.add_vertex_to_facet(4);
        B.end_facet();

        // top and neck facets;
        //facet 5
        B.begin_facet();
        B.add_vertex_to_facet(9);
        B.add_vertex_to_facet(8);
        B.add_vertex_to_facet(11);
        B.add_vertex_to_facet(10);
        B.end_facet();
        //facet 6
        B.begin_facet();
        B.add_vertex_to_facet(11);
        B.add_vertex_to_facet(8);
        B.add_vertex_to_facet(4);
        B.add_vertex_to_facet(7);
        B.end_facet();
        //facet 7
        B.begin_facet();
        B.add_vertex_to_facet(8);
        B.add_vertex_to_facet(9);
        B.add_vertex_to_facet(5);
        B.add_vertex_to_facet(4);
        B.end_facet();
        //facet 8
        B.begin_facet();
        B.add_vertex_to_facet(6);
        B.add_vertex_to_facet(5);
        B.add_vertex_to_facet(9);
        B.add_vertex_to_facet(10);
        B.end_facet();
        //facet 9
        B.begin_facet();
        B.add_vertex_to_facet(10);
        B.add_vertex_to_facet(11);
        B.add_vertex_to_facet(7);
        B.add_vertex_to_facet(6);
        B.end_facet();

		B.end_surface();
	}
};
#endif
