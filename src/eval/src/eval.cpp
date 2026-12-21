#include <vector>
#include <cstdlib>
#include <iostream>
#include <string>
#include <fstream>
#include <streambuf>
#include <ctime>
#include <boost/thread/thread.hpp>
#include <boost/shared_ptr.hpp>
#include <boost/date_time/posix_time/posix_time.hpp>
#include <stdlib.h>
#include "ros/ros.h"
#include "gazebo_msgs/ModelState.h"
#include "gazebo_msgs/GetModelState.h"
#include "gazebo_msgs/SetModelState.h"
#include "gazebo_msgs/GetModelProperties.h"
#include "gazebo_msgs/GetPhysicsProperties.h"
#include "gazebo_msgs/GetLinkProperties.h"
#include "gazebo_msgs/GetWorldProperties.h"
#include "gazebo_msgs/ApplyBodyWrench.h"
#include "gazebo_msgs/SpawnModel.h"
#include "gazebo_msgs/DeleteModel.h"

#include "geometry_msgs/Pose.h"
#include "geometry_msgs/Twist.h"
#include "geometry_msgs/Point.h"
#include "geometry_msgs/Wrench.h"
#include "std_srvs/Empty.h"

#include <CGAL/IO/Geomview_stream.h>
#include <boost/filesystem/operations.hpp>
#include <boost/filesystem/path.hpp>
#include <boost/progress.hpp>
#include <boost/lexical_cast.hpp>
#include "basic.h"
#include "Block_3.h"
#include "Pose.h"
#include "SceneReader.h"
#include "StackingPlanner.h"
#include "Visual.h"
#include "RunStackingPlanner.h"
typedef geometry_msgs::Pose GPose;
typedef CGAL::Geomview_stream GVS;
typedef SMeshLib::PropertyMap<std::string, gazebo_msgs::ModelState>::MapType::const_iterator StateMapIterator;

namespace fs = boost::filesystem;

SMeshLib::PropertyMap<std::string, gazebo_msgs::ModelState> name_state_map;
ros::ServiceClient get_modelstate_service, pause_sim_service, unpause_sim_service, set_modelstate_service, delete_model_service;
SceneReader scene_reader;
gazebo_msgs::GetModelState get_modelstate_msg;
gazebo_msgs::ModelState table_initial_state;
std_srvs::Empty empty; //should pause the simulation each time before modifying the model_state....therefore, we set pause=true in the world file
int object_counter_per_scene = 0;
float max_length = 1.5;
int number_of_five_seconds; // 5 mins
struct file_name_comparator
{
public:

     file_name_comparator(){}
     bool operator()(const fs::path& path1, const fs::path& path2){
        std::string filename_str1 = path1.filename().string();
        std::string filename_str2 = path2.filename().string();
        size_t type_pos1_last = filename_str1.find(".sdf");
        size_t type_pos1_begin = filename_str1.find("_");
        size_t type_pos2_last = filename_str2.find(".sdf");
        size_t type_pos2_begin = filename_str2.find("_");

        return atof(filename_str1.substr(type_pos1_begin+1, type_pos1_last - type_pos1_begin - 1).c_str()) < atof(filename_str2.substr(type_pos2_begin+1, type_pos2_last - type_pos2_begin - 1).c_str());
        //boost::lexical_cast<int>(filename_str1.substr(0, type_pos1).c_str()) < boost::lexical_cast<int>(filename_str2.substr(0, type_pos2).c_str());

    }
};

void clear_scene(std::vector<Block_3*>& block_l, ros::NodeHandle& n){
	//delete all the models;
	//empty name_state_map;
    //delete_model_service = n.serviceClient<std_srvs::Empty>("/gazebo/reset_simulation");
    delete_model_service = n.serviceClient<gazebo_msgs::DeleteModel>("/gazebo/delete_model");
    name_state_map.clear();
    gazebo_msgs::DeleteModel del_model_msg;
	//boost::this_thread::sleep( boost::posix_time::seconds(3));
     for (std::vector<Block_3*>::iterator _begin=block_l.begin(); _begin!=block_l.end(); ++_begin){
            del_model_msg.request.model_name = (*_begin)->model_name;
            delete_model_service.call(del_model_msg);
            boost::this_thread::sleep( boost::posix_time::seconds(1));
     }
     //reset table
     gazebo_msgs::SetModelState set_modelstate_msg;
     table_initial_state.model_name= "cafe_table";
     set_modelstate_msg.request.model_state = table_initial_state;
     set_modelstate_service.call(set_modelstate_msg);
	boost::this_thread::sleep( boost::posix_time::seconds(2));
}
void initialize_tilt_settings(const double& tilt_angle, std::vector<Eigen::Quaternion<double> >& rotations)
{
    double tilt_angle_x = tilt_angle;
    double tilt_angle_y = tilt_angle;
    std::vector<double> tilt1, tilt2, tilt3, tilt4;
	std::vector<std::vector<double> > _tilt_settings;
    tilt1.push_back(tilt_angle_y);
    tilt1.push_back(0);

    tilt2.push_back(0);
    tilt2.push_back(tilt_angle_x);

    tilt3.push_back(0);
    tilt3.push_back(-tilt_angle_x);

    tilt4.push_back(-tilt_angle_y);
    tilt4.push_back(0);


    _tilt_settings.push_back(tilt1);
    _tilt_settings.push_back(tilt2);
    _tilt_settings.push_back(tilt3);
    _tilt_settings.push_back(tilt4);

	Eigen::AngleAxisd rollAngle(0, Eigen::Vector3d::UnitZ());
	for (int i = 0; i < _tilt_settings.size(); ++i)
	{
		Eigen::AngleAxisd yawAngle(_tilt_settings[i][0], Eigen::Vector3d::UnitY());
		Eigen::AngleAxisd pitchAngle(_tilt_settings[i][1], Eigen::Vector3d::UnitX());
		Eigen::Quaternion<double> _rotation = rollAngle * yawAngle * pitchAngle;
		rotations.push_back(_rotation);
	}

}

void read_state(gazebo_msgs::GetModelState::Response& response, gazebo_msgs::ModelState& model_state)
{
	model_state.pose.position.x = response.pose.position.x;
	model_state.pose.position.y = response.pose.position.y;
	model_state.pose.position.z = response.pose.position.z;
	model_state.pose.orientation.x = response.pose.orientation.x;
	model_state.pose.orientation.y = response.pose.orientation.y;
	model_state.pose.orientation.z = response.pose.orientation.z;
	model_state.pose.orientation.w = response.pose.orientation.w;
}
bool is_stable()
{
// iterate through the map;
gazebo_msgs::GetModelState  _get_modelstate_msg;
double x_diff, y_diff, z_diff;
for (StateMapIterator iterator = name_state_map.begin();
	 iterator != name_state_map.end(); ++iterator)
{
	_get_modelstate_msg.request.model_name = iterator->first;
	get_modelstate_service.call( _get_modelstate_msg);
	GPose pose =  _get_modelstate_msg.response.pose;
	x_diff = pose.position.x - iterator->second.pose.position.x;
	y_diff = pose.position.y - iterator->second.pose.position.y;
	z_diff = pose.position.z - iterator->second.pose.position.z;
	if (sqrt(x_diff * x_diff + y_diff * y_diff + z_diff * z_diff) > 0.05 )
	{
		return false;
	}
}
return true;
}
bool eval_planning_sol(ros::NodeHandle& n, std::list<StackingPlanner::Placement>& placement_l, std::list<gazebo_msgs::ModelState>& structure_model_list, const double& tilt_angle)
//bool eval_planning_sol(ros::NodeHandle& n, std::list<Block_3*>& block_v, std::list<gazebo_msgs::ModelState>& structure_model_list, const double& tilt_angle)
{
    if (placement_l.empty())
    return false;
	//for (std::list<Block_3*>::iterator it = block_v.begin(); it != block_v.end(); it++)
    for (std::list<StackingPlanner::Placement>::iterator it = placement_l.begin(); it != placement_l.end(); it++)
	{
		//Block_3* _block = *it;
        Block_3* _block = it->block;
	    gazebo_msgs::SetModelState set_modelstate_msg;
		gazebo_msgs::ModelState _mstate;

        // find transvec and rotation
		_mstate.model_name = _block->model_name;

        //vvvvvvvvvvvvvvvvvvvv add vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
        EVector_3 transl;
        //transl << _block->transvec[0]/100, _block->transvec[1]/100, _block->transvec[2]/100;
        transl << it->transvec[0]/100, it->transvec[1]/100, it->transvec[2]/100;

        Eigen::Translation<double, 3> translation(transl);
        //EAffine affine = _block->rot_aff;
        EAffine affine = it->rot_aff;
        //std::cout << _block->p.qw << " " <<  _block->p.qx << "  " <<  _block->p.qy <<"  "<< _block->p.qz <<std::endl;
        //Eigen::Quaternion<double> q0(_block->p.qw, _block->p.qx, _block->p.qy, _block->p.qz);
        Eigen::Quaternion<double> q(_block->rot_aff.rotation());

        Eigen::Quaternion<double> q_result = q;
    //    Matrix rot_aff = _block->rot_aff.matrix();
        Matrix rot_aff = affine.matrix();
        //std::cout << "rot aff " << rot_aff  << std::endl;
        //std::cout << _block->model_name << " " << _block->p.z << "  " << rot_aff(2, 3) << "  " << _block->transvec[2] << std::endl;
        EVector_3 op;
        op << _block->p.x, _block->p.y, _block->p.z;
        EVector_3 op_result = q_result * op;
        _mstate.pose.position.x =  (op_result[0] + rot_aff(0, 3) + it->transvec[0])/100;
        _mstate.pose.position.y = (op_result[1] + rot_aff(1, 3) + it->transvec[1])/100 ;
        _mstate.pose.position.z = (op_result[2] + rot_aff(2, 3) + it->transvec[2])/100 ;

        _mstate.pose.orientation.x = q_result.x();
        _mstate.pose.orientation.y = q_result.y();
        _mstate.pose.orientation.z = q_result.z();
        _mstate.pose.orientation.w = q_result.w();
        set_modelstate_msg.request.model_state = _mstate;


        //^^^^^^^^^^^^^^^^^^^ add end ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
        /*
        _mstate.pose.position.x = (_block->p.x + _block->transvec[0])/100;
		_mstate.pose.position.y = (_block->p.y + _block->transvec[1])/100;
		_mstate.pose.position.z = (_block->p.z + _block->transvec[2])/100;

		std::cout << "translation: " << _block->transvec << std::endl;
		//std::cout << "model_names: "  << _mstate.model_name <<  " result x: " << _mstate.pose.position.x << " result y: " << _mstate.pose.position.y << " result z: " << _mstate.pose.position.z <<std::endl;

		Eigen::Quaternion<double> q0(_block->p.qw, _block->p.qx, _block->p.qy, _block->p.qz);
		Eigen::Quaternion<double> q(_block->rot_mat);
		Eigen::Quaternion<double> q_n(q.w(), q.x()/100, q.y()/100, q.z()/100);

		//Eigen::Quaternion<double> q_result = q_n * q0;
        Eigen::Quaternion<double> q_result = q_n;

		_mstate.pose.orientation.x = q_result.x();
		_mstate.pose.orientation.y = q_result.y();
		_mstate.pose.orientation.z = q_result.z();
		_mstate.pose.orientation.w = q_result.w();
        */
		std::cout << "place block: "  << _mstate.model_name << std::endl; // << " result " << _mstate << std::endl;
		//set_modelstate_msg.request.model_state = _mstate;

		//backup the state.
		structure_model_list.push_back(_mstate);

		//update current state.
		name_state_map.setValue(_mstate.model_name, _mstate);

		pause_sim_service.call(empty);
		set_modelstate_service.call(set_modelstate_msg);
//		std::cout << "place block: " << set_modelstate_msg.response.success << std::endl;
		unpause_sim_service.call(empty);
		boost::this_thread::sleep( boost::posix_time::seconds(2));

		//vvvvvvvvvvvvvvvvvvvvvvvvvvvv check stability vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv

		//boost::this_thread::sleep( boost::posix_time::seconds(1));

		if (!is_stable())
		{
			std::cout << "not stable, terminated" << std::endl;
            //VISUAL::visualize_blocks(block_v);
			return false;
		}

		boost::this_thread::sleep( boost::posix_time::seconds(1));
		pause_sim_service.call(empty);
		boost::this_thread::sleep( boost::posix_time::seconds(1));
		//^^^^^^^^^^^^^^^^^^^^^^^^^^^ check stability end ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

        //VISUAL::visualize_blocks(block_v);

	}

	//verify the structure
	//rotate
	std::vector<Eigen::Quaternion<double> > rotations;
	initialize_tilt_settings(tilt_angle, rotations);
	for (int i = 0; i < rotations.size(); ++i)
	{
		Eigen::Quaternion<double> q_tilt = rotations[i];
		for (std::list<gazebo_msgs::ModelState>::iterator state_it = structure_model_list.begin(); state_it != structure_model_list.end(); ++state_it)
		{
			gazebo_msgs::SetModelState set_modelstate_msg;
			gazebo_msgs::ModelState _mstate;
			GPose pose = state_it->pose;
			Eigen::Quaternion<double> q_current(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
			Eigen::Quaternion<double> q_result = q_tilt * q_current;

			EVector_3 _pt;
			_pt <<  pose.position.x, pose.position.y, pose.position.z;
			_pt = q_tilt * _pt;
			_mstate.model_name = state_it->model_name;
			_mstate.pose.position.x = _pt[0];
			_mstate.pose.position.y = _pt[1];
			_mstate.pose.position.z = _pt[2];
			_mstate.pose.orientation.x = q_result.x();
			_mstate.pose.orientation.y = q_result.y();
			_mstate.pose.orientation.z = q_result.z();
			_mstate.pose.orientation.w = q_result.w();
			set_modelstate_msg.request.model_state = _mstate;
			//std::cout << "resulting state: " << _mstate << std::endl;
			pause_sim_service.call(empty);
			set_modelstate_service.call(set_modelstate_msg);
			boost::this_thread::sleep( boost::posix_time::seconds(1.5));

			//update state
			name_state_map.setValue(_mstate.model_name, _mstate);
		}

		unpause_sim_service.call(empty);
		boost::this_thread::sleep( boost::posix_time::seconds(2));
		pause_sim_service.call(empty);

		//vvvvvvvvvvvvvvvvvvvvvvvvvvvv check stability end vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv
		unpause_sim_service.call(empty);
		boost::this_thread::sleep( boost::posix_time::seconds(2));
		if (!is_stable())
		{
			std::cout << "not stable, terminated" << std::endl;
			return false;
		}
		pause_sim_service.call(empty);
		boost::this_thread::sleep( boost::posix_time::seconds(1));
		//^^^^^^^^^^^^^^^^^^^^^^^^^^^ check stability end ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
	}
    return true;
}

int eval_scene(const fs::path* path_to_c_scene, const double& tilt_angle, ros::NodeHandle& n, int& placed_block, int& total_block, double& time_o)
{

    std::string objects_file_c_dir = (*path_to_c_scene).string() + "/scene_c";

    //std::cout << " read objects " << objects_file_c_dir << std::endl;

    ros::ServiceClient get_worldproperties_service = n.serviceClient<gazebo_msgs::GetWorldProperties>("/gazebo/get_world_properties");
    gazebo_msgs::GetWorldProperties get_worldproperties_msg;
    get_worldproperties_service.call(get_worldproperties_msg);
    std::vector<std::string> model_names = get_worldproperties_msg.response.model_names;

    std::list<gazebo_msgs::ModelState> structure_model_list;
    for (int i = 0; i < model_names.size(); ++i)
    {
        if (model_names[i].find("cafe_table") != std::string::npos)
        {
            // find the center point of the cafe table
            get_modelstate_msg.request.model_name = model_names[i];
			get_modelstate_service.call(get_modelstate_msg);

			gazebo_msgs::ModelState _model_state;
			_model_state.model_name = "cafe_table";
			read_state(get_modelstate_msg.response, _model_state);
            read_state(get_modelstate_msg.response, table_initial_state);
			structure_model_list.push_back(_model_state); // since we will not manipulate the cafe table (ground plane), the state of the cafe table remains unchanged before and after the placements.
        }
        else{
                //std::cout <<
                get_modelstate_msg.request.model_name = model_names[i];
			    get_modelstate_service.call(get_modelstate_msg);
	            GPose pose = get_modelstate_msg.response.pose;
	            gazebo_msgs::ModelState _mstate;
	            read_state(get_modelstate_msg.response, _mstate);
                std::cout << "pose " << pose.orientation.x << "  " << pose.orientation.y << "  " << pose.orientation.z << " " << pose.orientation.w << std::endl;
		        name_state_map.setValue(model_names[i], _mstate);
        }

    }
    // read objects from the c_file
    std::vector<Block_3*> block_vo;
    scene_reader.read_from_file(objects_file_c_dir, block_vo);
    Vector_3 ground_normal(0,0,1);
    Point_3 table_position(-100, -100, 77.3);

    // std::list<Block_3*> block_l;
    // std::copy(block_vo.begin(), block_vo.end(), std::back_inserter(block_l));
    // VISUAL::visualize_blocks(block_l);
    std::list<Block_3*> placed_blocks_lo;
    boost::thread planner_thread;

//    RunStackingPlanner planner;
    boost::shared_ptr<RunStackingPlanner> planner(new RunStackingPlanner());
    planner_thread = boost::thread(boost::bind(&RunStackingPlanner::run, planner, block_vo, ground_normal, table_position, tilt_angle));
    //planner_thread = boost::thread(&run_planner, block_vo, ground_normal, table_position, tilt_angle, placed_blocks_lo);
    int total_time = number_of_five_seconds;
    while(total_time-- > 0)
    {
        std::cout << "remaining time " << total_time * 5 << "seconds " << std::endl;
        if (planner->solution_found){
            break;
        }
        boost::this_thread::sleep(boost::posix_time::seconds(5));
    }
    if (total_time == 0)
        std::cout << "time out " << std::endl;
    int result = 0;
    bool sol_found = planner->solution_found;
//    planner_thread.join();
    //if (planner->solution_found){
        //    VISUAL::visualize_blocks(sp.placed_blocks);
    std::list<StackingPlanner::Placement> best_placement_l;
    std::cout << " copy placement l" << std::endl;
    std::copy(planner->best_placement_l.begin(), planner->best_placement_l.end(), std::back_inserter(best_placement_l));
    std::cout << " evaluate placement l" << std::endl;
    if(eval_planning_sol(n, best_placement_l, structure_model_list, tilt_angle)){
        result = 1;
    }
    else{
        result = 0;
    }
    if (total_time = 0)
        time_o = number_of_five_seconds * 5;
    else
        time_o = planner->time_consumption;
    total_block = block_vo.size();
    placed_block = best_placement_l.size();
//    }
//    else
//        result = -1;
    planner_thread.interrupt();
//    planner_thread.join();
    planner.reset();
    clear_scene(block_vo, n);
    return result;
}

void spawn_model(ros::NodeHandle& n, ros::ServiceClient& spawn_service, fs::path& path_to_model, std::string model_name)
{

    gazebo_msgs::SpawnModel spawn_model_message;
    spawn_model_message.request.model_name = model_name;
    std::string path_str = path_to_model.string();
    std::ifstream t(path_str.c_str());

    std::string str((std::istreambuf_iterator<char>(t)), std::istreambuf_iterator<char>());
/*
    size_t pose_str_begin = str.find("<pose frame=\"\">");
    size_t pose_str_end = str.find("</pose>");
    //std::string pose_str = str.substr(pose_str_begin + 15, pose_str_end - pose_str_begin - 16);
    std::vector<double> pose_vec;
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
                GPose p;
                p.position.x = pose_vec[0];
                p.position.y = pose_vec[1];
                p.position.z = pose_vec[2];
                p.orientation.x = 0;
                p.orientation.y = 0;
                p.orientation.z = 0;
                p.orientation.w = 1;

*/
    GPose p;
    p.position.x = (object_counter_per_scene%4) * max_length;
    p.position.y = (object_counter_per_scene/4) * max_length;
    p.position.z = 0;
    p.orientation.x = 0;
    p.orientation.y = 0;
    p.orientation.z = 0;
    p.orientation.w = 1;
    object_counter_per_scene++;

    spawn_model_message.request.model_xml = str;
    spawn_model_message.request.initial_pose = p;

    //spawn_model_message.request.model_name = "simple_box";
    spawn_service.call(spawn_model_message);
    //std::cout << "initial pose " << p << std::endl;
    //std::cout << " successful " << spawn_model_message.response.success << std::endl;

}
void create_scene(const fs::path* path_to_scene, ros::NodeHandle& n)
{
    ros::ServiceClient spawn_model_service = n.serviceClient<gazebo_msgs::SpawnModel>("/gazebo/spawn_sdf_model");
    std::string path_to_model;
    fs::directory_iterator end_it;
    object_counter_per_scene = 0;

    std::list<fs::path> sdf_path_l;
    for ( fs::directory_iterator dir_it( *path_to_scene ); dir_it != end_it; ++dir_it){
        //std::cout << dir_it->path().filename() << std::endl;
        std::string model_file_name_str = dir_it->path().filename().string();
        fs::path path_to_model = dir_it->path();
        size_t type_pos = model_file_name_str.find(".sdf");
        if (type_pos!= std::string::npos){
            sdf_path_l.push_back(path_to_model);
        }

    }
    file_name_comparator fnc;
    sdf_path_l.sort(fnc);

    for (std::list<fs::path>::iterator path_it = sdf_path_l.begin(); path_it != sdf_path_l.end(); ++path_it){
        std::string model_file_name_str = path_it->filename().string();
        size_t type_pos = model_file_name_str.find(".sdf");
        std::string model_name = model_file_name_str.substr(0, type_pos);
        std::cout << "spawn model " << model_name << std::endl;
        spawn_model(n, spawn_model_service, *path_it, model_name);

    }
    // spawn_model(n, spawn_model_service, path_to_model);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "eval");
    ros::NodeHandle n;
	get_modelstate_service = n.serviceClient<gazebo_msgs::GetModelState>("/gazebo/get_model_state");
    pause_sim_service = n.serviceClient<std_srvs::Empty>("/gazebo/pause_physics");
    unpause_sim_service = n.serviceClient<std_srvs::Empty>("/gazebo/unpause_physics");
    set_modelstate_service = n.serviceClient<gazebo_msgs::SetModelState>("/gazebo/set_model_state");


    number_of_five_seconds = 36; // 3 mins
    int total_time = number_of_five_seconds * 5;
    double tilt_angle = 0.4;
    std::string path_to_exp_str = "./exp/";
    std::cout << argc << std::endl;
    if (argc == 2)
        tilt_angle = atof(argv[1]);
    else if (argc == 3){
        tilt_angle = atof(argv[1]);
        path_to_exp_str = argv[2];
    }

    std::cout << "use tilt angle " << tilt_angle << std::endl;
    std::cout << "evalute scene " << path_to_exp_str << std::endl;

    // record successful attempts, time assumption



    fs::directory_iterator end_it;
    fs::path path_to_scene(path_to_exp_str);
    std::string path_to_scene_str = path_to_scene.filename().string();
    std::ofstream outfile(( path_to_scene_str +"_result.txt").c_str());

    std::list<fs::path> scene_path_l;
    double total_placed_block, total_block, total_time_consumption;
    total_placed_block = 0;
    total_block = 0;
    int number_of_scenes;
    for ( fs::directory_iterator dir_it( path_to_exp_str ); dir_it != end_it; ++dir_it){
        //std::cout << dir_it->path().filename() << std::endl;
        //std::string model_file_name_str = dir_it->path().filename().string();
        //fs::path path_to_model = dir_it->path();
        if(!fs::is_directory(dir_it->path()))
            continue;

        create_scene(&(dir_it->path()), n);
        double time_consumption;
        int block_per_scene;
        int placed_block_per_scene;

        int result = eval_scene(&(dir_it->path()), tilt_angle, n, placed_block_per_scene, block_per_scene, time_consumption);
        number_of_scenes++;
        if(result == 1)
        {
            // write result to file
            outfile << dir_it->path().filename().string() << "total block " << block_per_scene << " placed block " << placed_block_per_scene <<  " stable: " << " time: " << time_consumption << "seconds " <<  std::endl;
        }
        else if (result == 0)
        {
            outfile << dir_it->path().filename().string() <<  "total block " << block_per_scene << " placed block " << placed_block_per_scene << " unstable: " << " time: " << time_consumption << "seconds " <<  std::endl;
        }
        total_placed_block += placed_block_per_scene;
        total_block += block_per_scene;
        total_time_consumption += time_consumption;
//        else
//            outfile << dir_it->path().filename().string() << " timeout after " << total_time  << "seconds " << std::endl;

    }

    time_t  timev;

    outfile << "total blocks " << total_block << " total placed block " << total_placed_block << " average " << total_placed_block/number_of_scenes << "average time consumption" << total_time_consumption/number_of_scenes << std::endl;
    outfile << "evaluation finished at " <<     boost::posix_time::to_iso_string(boost::posix_time::second_clock::local_time()) << std::endl;

    outfile.close();

	  return 0;
}
