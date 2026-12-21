import random
pose_counter = 0
obj_counter = -1
max_gap = 1.5
# should be consistent with the lines written in spawn_model of eval.cpp.
def get_pose():
    global pose_counter
    x = (pose_counter % 4) * max_gap
    y = (pose_counter/4) * max_gap
    z = 0
    #print x, " ", y, " ", z
    pose_counter = pose_counter + 1
    return x, y, z
def reset_counter():
    global pose_counter
    pose_counter = 0
def get_obj_counter():
    global obj_counter
    obj_counter = obj_counter+1
    return obj_counter
