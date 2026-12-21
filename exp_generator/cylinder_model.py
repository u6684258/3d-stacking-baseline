from gen_pose import get_pose, get_obj_counter

class Cylinder:

    def __init__(self, radius, height, density, mu, gravity=10):
        global counter
        self.radius = radius
        self.height = height
        self.density = density
        self.mu = mu
        self.mass = round(density * radius * radius * 3.141592653 * height, 2)
        self.weight = self.mass  * gravity
        self.name = 'cylinder_' + str(get_obj_counter())
        self.type = 'c'
        self.pose = get_pose()
        self.volume = radius * radius * 3.14 * height
    def get_name(self):
        return self.name
    def size(self):
        return self.width, self.height, self.length
    def get_weight(self):
        return self.weight
    def get_mu(self):
        return self.mu
    def get_mass(self):
        return self.mass
    def get_pose(self):
        return self.pose
