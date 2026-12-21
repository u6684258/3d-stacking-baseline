#ifndef CREATEBCYLINDER_H
#define CREATEBCYLINDER_H

// A modifier creating a triangle with the incremental builder.
template <class HDS>
class CreateCylinder : public CGAL::Modifier_base<HDS>
{
public:
	double w, l, h, r;

	CreateCylinder(){}
	CreateCylinder(double r, double h) : r(r), h(h)
	{
		this->w = 2 * r;
		this->l = this->w;
	}
	void operator()(HDS& hds)
	{
		CGAL::Polyhedron_incremental_builder_3<HDS> B(hds, true);
		typedef typename HDS::Vertex Vertex;
		typedef typename Vertex::Point Point;
		B.begin_surface(24,6,48);
		// vertices of the top and the bottom facets
		B.add_vertex( Point( -w/2, -l/2, 0));
		B.add_vertex( Point( -w/2, l/2, 0));
		B.add_vertex( Point( w/2, l/2, 0));
		B.add_vertex( Point( w/2, -l/2, 0));

		B.add_vertex( Point( -w/2, -l/2, h));
		B.add_vertex( Point( -w/2, l/2, h));
		B.add_vertex( Point( w/2, l/2, h));
		B.add_vertex( Point( w/2, -l/2, h));

		//bottom facet
		B.begin_facet();
		B.add_vertex_to_facet( 0);
		B.add_vertex_to_facet( 1);
		B.add_vertex_to_facet( 2);
		B.add_vertex_to_facet( 3);
		B.end_facet();
		// top facet
		B.begin_facet();
		B.add_vertex_to_facet( 5);
		B.add_vertex_to_facet( 4);
		B.add_vertex_to_facet( 7);
		B.add_vertex_to_facet( 6);
		B.end_facet();



		double epislon = 0.5;// width of the side;
		//vertices of side facet 1;
		B.add_vertex( Point( -epislon, -l/2, 0));
		B.add_vertex( Point( epislon, -l/2, 0));
		B.add_vertex( Point( epislon, -l/2, h));
		B.add_vertex( Point( -epislon, -l/2, h));
		//side facet 1
		B.begin_facet();
		B.add_vertex_to_facet( 8);
		B.add_vertex_to_facet( 9);
		B.add_vertex_to_facet( 10);
		B.add_vertex_to_facet( 11);
		B.end_facet();

		//vertices of side facet 2;
		B.add_vertex( Point( -epislon, l/2, 0));
		B.add_vertex( Point( epislon, l/2, 0));
		B.add_vertex( Point( epislon, l/2, h));
		B.add_vertex( Point( -epislon, l/2, h));
		//side facet 2
		B.begin_facet();
		B.add_vertex_to_facet(12);
		B.add_vertex_to_facet(13);
		B.add_vertex_to_facet(14);
		B.add_vertex_to_facet(15);
		B.end_facet();

		//vertices of side facet 3;
		B.add_vertex( Point( w/2, -epislon, 0));
		B.add_vertex( Point( w/2, epislon, 0));
		B.add_vertex( Point( w/2, epislon, h));
		B.add_vertex( Point( w/2, -epislon, h));
		//side facet 3
		B.begin_facet();
		B.add_vertex_to_facet( 16);
		B.add_vertex_to_facet( 17);
		B.add_vertex_to_facet( 18);
		B.add_vertex_to_facet( 19);
		B.end_facet();

		//vertices of side facet 4;
		B.add_vertex( Point( -w/2, -epislon, 0));
		B.add_vertex( Point( -w/2, epislon, 0));
		B.add_vertex( Point( -w/2, epislon, h));
		B.add_vertex( Point( -w/2, -epislon, h));
		//side facet 4
		B.begin_facet();
		B.add_vertex_to_facet( 20);
		B.add_vertex_to_facet( 21);
		B.add_vertex_to_facet( 22);
		B.add_vertex_to_facet( 23);
		B.end_facet();

		B.end_surface();
	}
};
#endif
