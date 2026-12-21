#include "CreateObject.h"

Polyhedron CreateObject::CrBottle(double w, double l, double h, double tw, double tl, double th)
{
	Polyhedron P;
	CreateBottle<HalfedgeDS> blockPrint(w, l, h, tw, tl, th);
	P.delegate(blockPrint);
	std::transform( P.facets_begin(), P.facets_end(), P.planes_begin(),
                    Plane_equation());

	return P;
}
Polyhedron CreateObject::CrCylinder(double r, double h)
{
	Polyhedron P;
	CreateCylinder<HalfedgeDS> blockPrint(r, h);
	P.delegate(blockPrint);
	std::transform( P.facets_begin(), P.facets_end(), P.planes_begin(),
                    Plane_equation());

	return P;
}

Polyhedron CreateObject::CrBlock(double w, double l, double h)
{

	Polyhedron P;
	CreateBlock<HalfedgeDS> blockPrint(w, l, h);
	P.delegate(blockPrint);
	std::transform( P.facets_begin(), P.facets_end(), P.planes_begin(),
                    Plane_equation());

	return P;
}

/*
Polyhedron CreateObject::CrBlock(double w, double l, double h, Pose& p)
{

	AffTransformation affine_mat(p.rot_mat(0,0), p.rot_mat(0, 1), p.rot_mat(0, 2),p.x,
									p.rot_mat(1,0), p.rot_mat(1,1), p.rot_mat(1,2), p.y, p.rot_mat(2,0), p.rot_mat(2,1), p.rot_mat(2,2), p.z);

	Polyhedron P;
	CreateBlock<HalfedgeDS> blockPrint(w, l, h);
	P.delegate(blockPrint);


	std::transform(P.points_begin(),P.points_end(),P.points_begin(),affine_mat);
	std::transform( P.facets_begin(), P.facets_end(), P.planes_begin(),
                    Plane_equation());

	return P;
}
*/
