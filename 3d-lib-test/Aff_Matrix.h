#ifndef AFF_MATRIX_H
#define AFF_MATRIX_H
#include <Eigen/Dense>
typedef Eigen::MatrixXd Matrix;
//typedef CGAL::Simple_cartesian<double>::Vector_3 Vector_3;

struct AffineMat
{
	public:
		Vector_3 transl;
		Matrix rot_mat;
		AffineMat(Vector_3& transl, Matrix& rot_mat):transl(transl), rot_mat(rot_mat){}		

};

#endif