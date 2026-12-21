import xml.etree.cElementTree as ET
import random
from box_model import Box
from cylinder_model import Cylinder
min_width = min_height = min_length = 0.05



mean_width = 0.3
sigma_width = 0.15
max_width = mean_width + sigma_width

mean_height = 0.1
sigma_height = 0.05
max_height = mean_height + sigma_height

mean_length = 0.2
sigma_length = 0.15
max_length = mean_length + sigma_length

min_radius = 0.03
mean_radius = 0.05
sigma_radius = 0.02
max_radius = mean_radius + sigma_radius

h_density = 1600 # stone
m_density = 1000 # water
l_density = 800 # paper//books
mu =  1 # note gazebo friction is problematic, 0.85 seems correspond to 0.7. Obtain emprically.
# wood, brick, lighwood
def gen_c_model_obj_l(object_l, path_to_scene):
    c_file_dir = path_to_scene + 'scene_c'
    with open(c_file_dir, 'w') as f:
        for obj in object_l:
            x, y, z = obj.get_pose()
            line = ""
            if obj.type == 'b':
                line = 'n:' + obj.name + ' t:b' + ' w:' + str(obj.width*100) + ' h:' + str(obj.height*100) + ' l:' + str(obj.length*100) + ' m:' + str(obj.weight) + ' p:'+ str(x*100) + ' ' + str(y*100) + ' ' + str(z*100) + ' 0 0 0 1' + '\n'
            elif obj.type == 'c':
                line = 'n:' + obj.name + ' t:c' + ' r:' + str(obj.radius*100) + ' h:' + str(obj.height*100) + ' m:' + str(obj.weight) + ' p:'+ str(x*100) + ' ' + str(y*100) + ' ' + str(z*100) + ' 0 0 0 1' + '\n'
            f.write(line)

def gen_sdf_model_cylinder(cylinder, path_to_scene):

    mass_str = str(cylinder.get_mass())
    mu_str = str(cylinder.get_mu())
    sdf = ET.Element('sdf', version='1.5')
    model_name = cylinder.name
    model = ET.SubElement(sdf, 'model', name=model_name)
    ET.SubElement(model, 'pose', frame='').text = '0 0 0 0 0 0'
    link = ET.SubElement(model, 'link', name=model_name + 'link')
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'mass').text = mass_str
    inertia = ET.SubElement(inertial, 'inertia')
    ET.SubElement(inertia, 'ixx').text = '100'
    ET.SubElement(inertia, 'ixy').text = '0'
    ET.SubElement(inertia, 'ixz').text = '0'
    ET.SubElement(inertia, 'iyy').text = '100'
    ET.SubElement(inertia, 'iyz').text = '0'
    ET.SubElement(inertia, 'izz').text = '100'

    ET.SubElement(link, 'pose', frame='').text = '0 0 ' + str(round(cylinder.height/2,2)) + ' 0 0 0'
    ET.SubElement(link, 'gravity').text = '1'
    ET.SubElement(link, 'self_collide').text = '0'
    ET.SubElement(link, 'kinematic').text = '0'
    visual = ET.SubElement(link, 'visual', name= model_name + 'visual')
    ET.SubElement(visual, 'pose', frame='').text = ' 0 0 0 0 0 0' #//back to the origin
    geometry = ET.SubElement(visual, 'geometry')
    cylinder_element = ET.SubElement(geometry, 'cylinder')
    ET.SubElement(cylinder_element, 'radius').text = str(cylinder.radius);
    ET.SubElement(cylinder_element, 'length').text = str(cylinder.height);
    material = ET.SubElement(visual, 'material')
    script = ET.SubElement(material, 'script')
    #/usr/share/gazebo-5.3/media/materials/scripts
    ET.SubElement(script, 'uri').text = 'file://media/materials/scripts/gazebo.material'
    #Bricks,
    if cylinder.density == h_density:
        ET.SubElement(script, 'name').text = 'Gazebo/Bricks'
    elif cylinder.density == m_density:
        ET.SubElement(script, 'name').text = 'Gazebo/Wood'
    else:
        ET.SubElement(script, 'name').text = 'Gazebo/Blue'

    collision = ET.SubElement(link, 'collision', name= model_name + 'collision')
    surface = ET.SubElement(collision, 'surface')
    friction = ET.SubElement(surface, 'friction')
    ode = ET.SubElement(friction, 'ode')
    ET.SubElement(ode, 'mu').text = mu_str
    ET.SubElement(ode, 'mu2').text = mu_str
    geometry_collision = ET.SubElement(collision, 'geometry')
    cylinder_collision = ET.SubElement(geometry_collision, 'cylinder')

    ET.SubElement(cylinder_collision, 'radius').text = str(cylinder.radius);
    ET.SubElement(cylinder_collision, 'length').text = str(cylinder.height);
    #.text = size_str #could reduce collision size to avoid unexpected collision
    #ET.SubElement(collision, 'pose', frame='').text = ' ' + str(x) + ' ' + str(y) + ' ' + str(z) + ' 0 0 0'
    ET.SubElement(model, 'static').text = '0'
    tree = ET.ElementTree(sdf)
    with open(path_to_scene + cylinder.get_name() + '.sdf', 'w') as fo:
        tree.write(fo)
    #tree.write(path_to_scene + cylinder.get_name() + '.sdf')

def gen_sdf_model_box(box, path_to_scene):
    size_str = str(box.width) + ' ' + str(box.length) + ' ' + str(box.height)
    mass_str = str(box.get_mass())
    mu_str = str(box.get_mu())
    sdf = ET.Element('sdf', version='1.5')
    model_name = box.name
    model = ET.SubElement(sdf, 'model', name=model_name)

    ET.SubElement(model, 'pose', frame='').text = '0 0 0 0 0 0'
    link = ET.SubElement(model, 'link', name=model_name + 'link')

    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'mass').text = mass_str
    inertia = ET.SubElement(inertial, 'inertia')
    ET.SubElement(inertia, 'ixx').text = '10000'
    ET.SubElement(inertia, 'ixy').text = '0'
    ET.SubElement(inertia, 'ixz').text = '0'
    ET.SubElement(inertia, 'iyy').text = '10000'
    ET.SubElement(inertia, 'iyz').text = '0'
    ET.SubElement(inertia, 'izz').text = '10000'
    ET.SubElement(link, 'pose', frame='').text = '0 0 ' + str(round(box.height/2,2)) + ' 0 0 0'
    ET.SubElement(link, 'gravity').text = '1'
    ET.SubElement(link, 'self_collide').text = '0'
    ET.SubElement(link, 'kinematic').text = '0'
    visual = ET.SubElement(link, 'visual', name= model_name + 'visual')


    ET.SubElement(visual, 'pose', frame='').text = ' 0 0 0 0 0 0' #//back to the origin

    geometry = ET.SubElement(visual, 'geometry')
    box_element = ET.SubElement(geometry, 'box')
    ET.SubElement(box_element, 'size').text = size_str
    material = ET.SubElement(visual, 'material')
    script = ET.SubElement(material, 'script')
    #/usr/share/gazebo-5.3/media/materials/scripts
    ET.SubElement(script, 'uri').text = 'file://media/materials/scripts/gazebo.material'
    #Bricks,
    if box.density == h_density:
        ET.SubElement(script, 'name').text = 'Gazebo/Bricks'
    elif box.density == m_density:
        ET.SubElement(script, 'name').text = 'Gazebo/Wood'
    else:
        ET.SubElement(script, 'name').text = 'Gazebo/Blue'

    collision = ET.SubElement(link, 'collision', name=model_name + 'collision')
    surface = ET.SubElement(collision, 'surface')
    friction = ET.SubElement(surface, 'friction')
    ode = ET.SubElement(friction, 'ode')
    ET.SubElement(ode, 'mu').text = mu_str
    ET.SubElement(ode, 'mu2').text = mu_str
    geometry_collision = ET.SubElement(collision, 'geometry')
    box_collision = ET.SubElement(geometry_collision, 'box')
    ET.SubElement(box_collision, 'size').text = size_str #could reduce collision size to avoid unexpected collision
    #ET.SubElement(collision, 'pose', frame='').text = ' ' + str(x) + ' ' + str(y) + ' ' + str(z) + ' 0 0 0'
    ET.SubElement(model, 'static').text = '0'
    tree = ET.ElementTree(sdf)
    with open(path_to_scene + box.get_name() + '.sdf', 'w') as fo:
        tree.write(fo)


def random_cylinder():
    radius = round(random.gauss(mean_radius, sigma_radius), 2)
    height = round(random.gauss(mean_height, sigma_height), 2)
    if radius < min_radius:
        radius = min_radius;
    elif radius > max_radius:
        radius = max_radius;
    if height < min_height:
        height = min_height;
    elif radius > max_radius:
        radius = max_radius;
    density_choice = random.uniform(0,1);
    if density_choice < 0.4:
        density = l_density
    elif density_choice < 0.6:
        density = m_density
    else:
        density = h_density
    return Cylinder(radius, height, density, mu)

def bad_cylinder():
    bmean_radius = 0.06
    bmean_height = 0.24
    radius = round(random.gauss(bmean_radius, 0.02), 2)
    height = round(random.gauss(bmean_height, 0.05), 2)
    if radius < min_radius:
        radius = bmean_radius
    if radius > bmean_radius + 0.02:
        radius = bmean_radius + 0.02

    if height < min_height:
        height = bmean_height
    if height > bmean_height + 0.05:
        height = bmean_height + 0.05
    density_choice = random.uniform(0,1);
    if density_choice < 0.3:
        density = l_density
    elif density_choice < 0.6:
        density = m_density
    else:
        density = h_density
    return Cylinder(radius, height, density, mu)

def random_box():
    width = round(random.gauss(mean_width, sigma_width), 2)
    length = round(random.gauss(mean_length, sigma_length), 2)
    height = round(random.gauss(mean_height, sigma_height), 2)

    if width < min_width:
        width = min_width
    elif width > max_width:
        width = max_width;

    if length < min_length:
        length = min_length
    elif length > max_length:
        #print "length ", length, " max length ", max_length
        length = max_length;

    if height < min_height:
        height = min_height
    elif height > max_height:
        height = max_height;

    density_choice = random.uniform(0,1);
    if density_choice < 0.3:
        density = l_density
    elif density_choice < 0.6:
        density = m_density
    else:
        density = h_density
    return Box(width, length, height, density, mu)
