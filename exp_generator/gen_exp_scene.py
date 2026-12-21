from gen_box_model import gen_sdf_model_box, gen_c_model_obj_l, gen_sdf_model_cylinder
from gen_random_block import random_large_box, random_medium_box, random_small_box, random_large_cylinder, random_medium_cylinder, random_small_cylinder, random_bad_cylinder, random_super_large_box
from gen_pose import reset_counter as reset_pose_counter
from estimate_hardness import SupportingSurface
import sys
import os, shutil
import random
import math
all_box = 1
all_cylinder = -1
combination = 2
allstar = 3
def clear_folder(path_to_scene):
    for the_file in os.listdir(path_to_scene):
        file_path = os.path.join(path_to_scene, the_file)
        try:
            if os.path.isfile(file_path):
                os.unlink(file_path)
        except Exception as e:
            print(e)
def gen_scene(number_of_objects, path_to_scene, mode=1):

    total_volume = 0
    max_width_gen = 0
    max_length_gen = 0
    _width = 0
    _length = 0
    if not os.path.exists(path_to_scene):
        os.makedirs(path_to_scene)
    else:
        clear_folder(path_to_scene)
    counter = 0
    obj_l = []
    reset_pose_counter()
    if mode == allstar:
        max_bad_cylinder = 2
    else:
        max_bad_cylinder = 1
    if number_of_objects <= 15:
        bad_cylinder_counter = 1
    else:
        bad_cylinder_counter = 0

    large_ptg = 0.2 # 0.2 large
    medium_ptg = 0.8 # 0.2 - 0.8 medium
    # at least one large box
    large_box_added = False
    super_large_box_added = False
    if mode == all_box:
        while (counter < number_of_objects):
            size_choice = random.uniform(0, 1)
            if number_of_objects > 20 and not super_large_box_added:
                box = random_super_large_box(number_of_objects)
                super_large_box_added = True
                _width = box.width
                _length = box.length
            elif size_choice < large_ptg or (number_of_objects < 20 and not large_box_added):
                box = random_large_box()
                large_box_added = True
                _width = box.width
                _length = box.length
            elif size_choice < medium_ptg:
                box = random_medium_box()
                _width = box.width
                _length = box.length
            else:
                box = random_small_box()
                _width = box.width
                _length = box.length
            gen_sdf_model_box(box, path_to_scene)
            total_volume = total_volume + box.volume
            if max_width_gen < _width:
                max_width_gen = _width
            if max_length_gen < _length:
                max_length_gen = _length
            obj_l.append(box)
            counter = counter + 1
    elif mode == all_cylinder:
        while (counter < number_of_objects):
            size_choice = random.uniform(0, 1)
            if not large_box_added:
                box = random_large_box()
                gen_sdf_model_box(box, path_to_scene);
                obj_l.append(box)
                counter = counter + 1
                large_box_added = True
                continue
            elif size_choice < large_ptg:
                cylinder = random_large_cylinder()
            elif size_choice < medium_ptg:
                cylinder = random_medium_cylinder()
            else:
                cylinder = random_small_cylinder()
            gen_sdf_model_cylinder(cylinder, path_to_scene);
            obj_l.append(cylinder)
            counter = counter + 1
    else:
        while (counter < number_of_objects):
            type_choice = random.uniform(0, 1)
            size_choice = random.uniform(0, 1)
            if type_choice < 0.7:
                if number_of_objects > 20 and not super_large_box_added:
                    box = random_super_large_box(number_of_objects)
                    #box = random_large_box()
                    super_large_box_added = True
                    _width = box.width
                    _length = box.length
                elif size_choice < large_ptg or (number_of_objects < 20 and not large_box_added):
                    box = random_large_box()
                    large_box_added = True
                    _width = box.width
                    _length = box.length
                elif size_choice < medium_ptg:
                    box = random_medium_box()
                    _width = box.width
                    _length = box.length
                else:
                    box = random_small_box()
                    _width = box.width
                    _length = box.length
                total_volume = total_volume + box.volume
                gen_sdf_model_box(box, path_to_scene);
                obj_l.append(box)
                if max_width_gen < _width:
                    max_width_gen = _width
                if max_length_gen < _length:
                    max_length_gen = _length
                counter = counter + 1
            else:
                if (bad_cylinder_counter < max_bad_cylinder):
                    cylinder = random_bad_cylinder();
                    bad_cylinder_counter = bad_cylinder_counter + 1
                    total_volume = total_volume + cylinder.volume
                else:
                    if size_choice < large_ptg:
                        cylinder = random_large_cylinder()
                        total_volume = total_volume + cylinder.volume
                    elif size_choice < medium_ptg:
                        cylinder = random_medium_cylinder()
                        total_volume = total_volume + cylinder.volume
                    else:
                        cylinder = random_small_cylinder()
                        total_volume = total_volume + cylinder.volume

                gen_sdf_model_cylinder(cylinder, path_to_scene);
                obj_l.append(cylinder)
                counter = counter + 1
    gen_c_model_obj_l(obj_l, path_to_scene)
    summary_dir = path_to_scene + 'hardness'
    with open(summary_dir, 'w') as f:
        if max_width_gen > max_length_gen:
            minimum_radius = max_length_gen
        else:
            minimum_radius = max_width_gen
        height = total_volume/(max_width_gen * max_length_gen)
        line = "minimum height  " + str(height) + " minimum_radius " + str(minimum_radius) + " maximum theta " + str(math.atan2(minimum_radius, height/2))
        f.write(line)
def gen_scenes(number_of_objects, number_of_scenes=1, mode=1, file_folder='../exp4/'):
    # create folder
    counter = 0
    path_to_exp = file_folder + 'o' + str(number_of_objects)
    while (counter < number_of_scenes):
        path_to_scene = path_to_exp + 'scene' + str(counter) + 'mode' + str(mode) + '/'
        gen_scene(number_of_objects, path_to_scene, mode)
        counter = counter + 1

#number_of_objects = raw_input("input number_of_objects, number of scenes, and mode: 1: all boxes 2: combination 3:combination with unself-stable objects: \n")

if int(sys.argv[3]) == 1:
    file_folder = "../exp" + sys.argv[1] + "bh/"
elif int(sys.argv[3]) == 2:
    file_folder = "../exp" + sys.argv[1] + "bch/"
elif int(sys.argv[3]) == 3:
    file_folder = "../exp" + sys.argv[1] + "allstarh/"
#print sys.argv[0], sys.argv[1], sys.argv[2], file_folder
gen_scenes(int(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]), file_folder);
