#ifndef SCENEREADER_H
#define SCENEREADER_H
#include <iostream>
#include <fstream>
#include <string>
#include <stdlib.h>
#include "Pose.h"
#include "Block_3.h"

class SceneReader
{
public:
	SceneReader(){}

	void read_from_file(std::string file_dir, std::vector<Block_3*>& out)
	{
		std::string line;
		std::ifstream file(file_dir.c_str());
		std::cout << "read objects from file " << file_dir << std::endl;
		if (file.is_open())
		{
			size_t name_pos, type_pos, w_pos, h_pos, l_pos, m_pos, p_pos, tw_pos, th_pos, tl_pos, r_pos;
			std::string model_name;
			double mass;
			Pose pose(0, 0, 0, 0, 0, 0, 1);
			while(std::getline(file, line))
			{
				name_pos = line.find("n:");
				type_pos = line.find("t:");
				p_pos = line.find("p:");
				m_pos = line.find("m:");

				std::vector<double> pose_vec;


				std::string model_name = line.substr(name_pos + 2, type_pos - name_pos - 3);
				std::cout << "model_name " << model_name << std::endl;

				if (p_pos != std::string::npos)
				{
					std::string pose_str = line.substr(p_pos+2);

					size_t _pos = 0;
					while( (_pos = pose_str.find(" ")) != std::string::npos)
					{
						pose_vec.push_back(
							atof(pose_str.substr(0, _pos).c_str())
						);
						pose_str.erase(0, _pos + 1);
					}
					pose_vec.push_back(
						atof(pose_str.c_str())
					);
				}

				if (line.substr(type_pos+2, 1) == "b")
				{

					double w, h, l;
					w_pos = line.find("w:");
					h_pos = line.find("h:");
					l_pos = line.find("l:");

					w = atof(line.substr(w_pos+2).c_str()); //atof the first non-empty subsequnce of the string that is suitable for the conversion.
					h = atof(line.substr(h_pos+2).c_str());
					l = atof(line.substr(l_pos+2).c_str());
					mass = atof(line.substr(m_pos+2).c_str());
				///	std::cout << " h last ind " << l_pos - w_pos - 3 << std::endl;
				 //	std::cout << "h string " << (line.substr(h_pos+2, l_pos - w_pos - 3)).c_str() << std::endl;
				 //	std::cout << " h: " << h << std::endl;

					if (p_pos != std::string::npos)
					{
						Pose _pose(pose_vec[0], pose_vec[1], pose_vec[2], pose_vec[3], pose_vec[4], pose_vec[5], pose_vec[6]);
						std::cout << "w: " << w << " h: " << h << "l: " << l << " m: " << mass << " pose " << _pose.x << " " << _pose.y << " " << _pose.z << " " << _pose.qx << "  " << _pose.qy << "   " << _pose.qz << "  " << _pose.qw << std::endl;
						Block_3* b = new Block_3(w, l, h, _pose, mass);
						b->model_name = model_name;
						out.push_back(b);
					}
					else
					{
						std::cout << "w: " << w << " h: " << h << "l: " << l << " m: " << mass << std::endl;
						Block_3* b = new Block_3(w, l, h, pose, mass);
						b->model_name = model_name;
						out.push_back(b);
					}
				}
				else if (line.substr(type_pos+2, 1) == "c")
				{
					double r, h;
					r_pos = line.find("r:");
					h_pos = line.find("h:");
					r = atof(line.substr(r_pos+2).c_str());
					h =	atof(line.substr(h_pos+2).c_str());
					mass = atof(line.substr(m_pos+2).c_str());

					if (p_pos != std::string::npos)
					{
						Pose _pose(pose_vec[0], pose_vec[1], pose_vec[2], pose_vec[3], pose_vec[4], pose_vec[5], pose_vec[6]);
						std::cout << "r: " << r << " h: " << h << "m: " << mass << " pose " << _pose.x << " " << _pose.y << " " << _pose.z << std::endl;
						Block_3* b = new Block_3(r, h, _pose, mass);
						b->model_name = model_name;
						out.push_back(b);
					}
					else
					{
						std::cout << "r: " << r << " h: " << h << " m: " << mass << std::endl;
						Block_3* b = new Block_3(r, h, pose, mass);
						b->model_name = model_name;
						out.push_back(b);
					}
				}
				else if (line.substr(type_pos+2, 1) == "o")
				{
					w_pos = line.find("w:");
					h_pos = line.find("h:");
					l_pos = line.find("l:");
					tw_pos = line.find("tw:");
					th_pos = line.find("th:");
					tl_pos = line.find("tl:");
					double w,h,l,tw,th,tl;
					w = atof(line.substr(w_pos+2).c_str());
					h = atof(line.substr(h_pos+2).c_str());
					l = atof(line.substr(l_pos+2).c_str());
					tw = atof(line.substr(tw_pos+3).c_str());
					th = atof(line.substr(th_pos+3).c_str());
					tl = atof(line.substr(tl_pos+3).c_str());
					mass = atof(line.substr(m_pos+2).c_str());

					if (p_pos != std::string::npos)
					{
						Pose _pose(pose_vec[0], pose_vec[1], pose_vec[2], pose_vec[3], pose_vec[4], pose_vec[5], pose_vec[6]);
						std::cout << "w: " << w << " h: " << h << "l: " << l << "tw: " << tw << " th: " << th << "tl: " << tl << " m: " << mass << " pose " << _pose.x << " " << _pose.y << " " << _pose.z << std::endl;
						Block_3* b = new Block_3(w, l, h, tw, tl, th, _pose, mass);
						b->model_name = model_name;
						out.push_back(b);
					}
					else
					{

						std::cout << "w: " << w << " h: " << h << "l: " << l << "tw: " << tw << " th: " << th << "tl: " << tl << " m: " << mass  << std::endl;
						Block_3* b = new Block_3(w, l, h, tw, tl, th, pose, mass);
						b->model_name = model_name;
						out.push_back(b);
					}
				}

			}
			file.close();
		}
		else
			std::cerr << "file does not exist at: " << file_dir << std::endl;
	}

	Block_3 getTray()
	{
		//create synthetic data
		Pose p(0, 0, 0, 0, 0, 0);

		Block_3 block(40, 30, 2, p);
		//Block_3 block(40, 30, 2, p);
		return block;
	}

	Block_3* getTrayPtr()
	{
		Pose p (0,0,0,0,0,0);
		//Pose p(0, 0, 0, 6.06485e-09, -2.47657e-07, 7.40712e-06, 1 );
		//Pose p(0, 0, 0, 6.06485e-010, -2.47657e-017, 7.40712e-016, 1 );
		//Pose p(0, 0, 0, 0, 0, 0, 1 );
		return new Block_3(40,30,2,p);
	}
	void getTrayContactManifold(std::vector<Vector_3>& manifold)
	{
		/*
		manifold.push_back(Vector_3(0,0,0));
		manifold.push_back(Vector_3(40,0,0));
		manifold.push_back(Vector_3(40,30,0));
		manifold.push_back(Vector_3(0,30,0));
		*/
		manifold.push_back(Vector_3(-20,-15,0));
		manifold.push_back(Vector_3(20,-15,0));
		manifold.push_back(Vector_3(20,15,0));
		manifold.push_back(Vector_3(-20,15,0));

	}

	Block_3* getGroundPtr()
	{
		Pose p (0,0,0,0,0,0);
		Block_3* block = new Block_3(40,30,2,p);
		block->id = -1;
		return block;
	}


};
#endif
