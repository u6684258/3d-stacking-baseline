#ifndef POSE_H
#define POSE_H

#ifndef BASIC_TYPES_H
#include "../basic.h"
#endif

struct Pose
{
public:

	double x,y,z, yaw,pitch,roll, qx,qy,qz, qw;
	Eigen::Matrix3d rot_mat;
	Pose(){}
	Pose(double x, double y, double z, double qx, double qy, double qz, double qw):x(x), y(y), z(z), qx(qx), qy(qy), qz(qz), qw(qw)
	{

		Eigen::Quaternion<double> q(qw, qx, qy, qz);
		rot_mat = q.matrix();
		//rot_mat << 1,0,0, 0,1,0, 0,0,1;
		//rot_mat << 1,0,0, 0,1,0, 0,0,1;

		//std::cout << "rot mat !!!:  " << rot_mat << std::endl;

	}
	Pose(double x, double y, double z, double yaw, double pitch, double roll):x(x), y(y), z(z), yaw(yaw), pitch(pitch), roll(roll)
	{

		Eigen::AngleAxisd rollAngle(roll, Eigen::Vector3d::UnitZ());
		Eigen::AngleAxisd yawAngle(yaw, Eigen::Vector3d::UnitY());
		Eigen::AngleAxisd pitchAngle(pitch, Eigen::Vector3d::UnitX());
		Eigen::Quaternion<double> q = rollAngle * yawAngle * pitchAngle;

		rot_mat = q.matrix();

	}

};

#endif
