from gen_pose import get_pose, get_obj_counter

class Box:

    def __init__(self, width, length, height, density, mu, gravity=10):
        global counter
        self.width = width
        self.height = height
        self.length = length
        self.density = density
        self.mu = mu
        self.mass = round(density * width * height * length, 2)
        self.weight = self.mass  * gravity
        self.name = 'box_' + str(get_obj_counter())
        self.type = 'b'
        self.pose = get_pose()
        self.volume = width * height * length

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
