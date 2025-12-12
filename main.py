import numpy as np
import matplotlib.pyplot as plt
from math import *
from mpl_toolkits.mplot3d import Axes3D
from Logic import *


class Robot:
    class Leg:
        def __init__(self, L, W, L1, L2, L3, type, Tshoulder):
            self.L1 = L1 # The Length of Side Swing Joint
            self.L2 = L2 # The Length of Hip Joint
            self.L3 = L3 # The Length of Knee Joint
            self.type = type # is leg right or left
            self.theta1 = 0 # The Angle of Side Swing Joint
            self.theta2 = -pi/6 if type == "r" else pi/6 # The Angle of Hip Joint
            self.theta3 = pi/6 if type == "r" else -pi/6 # The Angle of Knee Joint
            self.Tshoulder = Tshoulder
            # set transformation matrices
            self.T01 = T_0_1(self.theta1, self.L1)
            self.T02 = self.T01 @ T_1_2()
            self.T03 = self.T02 @ T_2_3(self.theta2, self.L2)
            self.T04 = self.T03 @ T_3_4(self.theta3, self.L3)

            self.shoulder = (self.Tshoulder @ np.array([0, 0, 0, 1]))[:3]
            self.hip = (self.Tshoulder @ self.T01 @ np.array([0, 0, 0, 1]))[:3]
            self.knee = (self.Tshoulder @ self.T03 @ np.array([0, 0, 0, 1]))[:3]
            self.endpoint = (self.Tshoulder @ self.T04 @ np.array([0, 0, 0, 1]))[:3]

        def move_to(self, position):
            x4, y4, z4, _ = position
            self.theta3 = theta3(x4, y4, z4, self.L1, self.L2, self.L3, self.type)
            self.theta2 = theta2(x4, y4, z4, self.L1, self.L2, self.L3, self.theta3)
            self.theta1 = theta1(x4, y4, z4, self.L1)
            # change transformation matrices
            self.T01 = T_0_1(self.theta1, self.L1)
            self.T02 = self.T01 @ T_1_2()
            self.T03 = self.T02 @ T_2_3(self.theta2, self.L2)
            self.T04 = self.T03 @ T_3_4(self.theta3, self.L3)

            self.hip = (self.Tshoulder @ self.T01 @ np.array([0, 0, 0, 1]))[:3]
            self.knee = (self.Tshoulder @ self.T03 @ np.array([0, 0, 0, 1]))[:3]
            self.endpoint = (self.Tshoulder @ self.T04 @ np.array([0, 0, 0, 1]))[:3]

        def draw(self, fig):
            points = np.array([self.shoulder, self.hip, self.knee, self.endpoint])
            fig.plot(points[:,0], points[:,1], points[:,2], color='blue')

    def __init__(self, L, W, L1, L2, L3, h, om=0, fi=0, psi=0):
        self.L = L  # The Length of Robot
        self.W = W  # The Width of Robot
        self.L1 = L1  # The Length of Side Swing Joint
        self.L2 = L2  # The Length of Hip Joint
        self.L3 = L3  # The Length of Knee Joint
        self.om = om  # The Roll Angle of Robot
        self.fi = fi  # The Yaw Angle of Robot
        self.psi = psi  # The Pitch Angle of Robot
        self.h = h  # The height of Robot center
        self.xm, self.zm, self.ym = 0, 0, h

        self.T_m = Tm(self.xm, self.ym, self.zm, self.om, self.fi, self.psi)
        self.right_front_shoulder = (T_rightfront(self.T_m, L, W) @ np.array([0, 0, 0, 1]))[:3]
        self.left_front_shoulder = (T_leftfront(self.T_m, L, W) @ np.array([0, 0, 0, 1]))[:3]
        self.left_back_shoulder = (T_leftback(self.T_m, L, W) @ np.array([0, 0, 0, 1]))[:3]
        self.right_back_shoulder = (T_rightback(self.T_m, L, W) @ np.array([0, 0, 0, 1]))[:3]

        self.right_back_leg = self.Leg(L, W, L1, L2, L3, "r", T_rightback(self.T_m, L, W))
        self.left_back_leg = self.Leg(L, W, L1, L2, L3, "l", T_leftback(self.T_m, L, W))
        self.left_front_leg = self.Leg(L, W, L1, L2, L3, "l", T_leftfront(self.T_m, L, W))
        self.right_front_leg = self.Leg(L, W, L1, L2, L3, "r", T_rightfront(self.T_m, L, W))

    def move_leg_to(self, leg:Leg, pos):
        x = leg.shoulder[0] + pos[0]
        y = pos[1]
        z = leg.shoulder[2] + pos[2]
        rpos = np.linalg.inv(leg.Tshoulder) @ [x, y, z, 1]
        leg.move_to(rpos)

    def draw(self, fig):
        points = np.array([self.left_back_shoulder, self.left_front_shoulder,
            self.right_front_shoulder, self.right_back_shoulder, self.left_back_shoulder])
        fig.plot(points[:,0], points[:,1], points[:,2], color='blue')
        self.right_back_leg.draw(fig)
        self.left_back_leg.draw(fig)
        self.left_front_leg.draw(fig)
        self.right_front_leg.draw(fig)

print("Введите углы рыскания, тангажа и крена в градусах через пробел: ")
fi, psi, om = map(int, input().split())
robot = Robot(L=1, W=0.4, L1=0.1, L2=0.4, L3=0.4, h=0.6, psi=psi*pi/180, fi=fi*pi/180, om=om*pi/180)
print("Введите желаемые позиции конечных точек ног в формате:\n"
      "x y z  (например: 0.4 0 0.2)\n"
      "где x - смещение вперед относительно плеча, y - высота конечной точки, z - смещение в бок относительно плеча")
x, y, z = map(int, input("правая передняя нога :\n").split())
robot.move_leg_to(robot.right_front_leg, [x, y, z])
x, y, z = map(int, input("левая передняя нога :\n").split())
robot.move_leg_to(robot.left_front_leg, [x, y, z])
x, y, z = map(int, input("правая задняя нога :\n").split())
robot.move_leg_to(robot.right_back_leg, [x, y, z])
x, y, z = map(int, input("левая задняя нога :\n").split())
robot.move_leg_to(robot.left_back_leg, [x, y, z])
print("Вычисленные радианах углы:")
print(f"для правой передней ноги:{robot.right_front_leg.theta1}, {robot.right_front_leg.theta2}, {robot.right_front_leg.theta3}")
print(f"для левой передней ноги:{robot.left_front_leg.theta1}, {robot.left_front_leg.theta2}, {robot.left_front_leg.theta3}")
print(f"для правой задней ноги:{robot.right_back_leg.theta1}, {robot.right_back_leg.theta2}, {robot.right_back_leg.theta3}")
print(f"для левой задней ноги:{robot.left_back_leg.theta1}, {robot.left_back_leg.theta2}, {robot.left_back_leg.theta3}")


fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.set_xlabel('x')
ax.set_ylabel('y')
ax.set_zlabel('z')

x = np.linspace(-1, 1, 50)
y = np.linspace(-1,1, 50)
X, Z = np.meshgrid(x, y)
Y = np.zeros_like(X)  # y=0 для всех точек
ax.plot_surface(X, Y, Z, alpha=0.2, color='gray', rstride=10, cstride=10)

robot.draw(ax)

# Get the data limits for each axis
xlim = ax.get_xlim3d()
ylim = ax.get_ylim3d()
zlim = ax.get_zlim3d()

# Calculate the range of each axis
x_range = xlim[1] - xlim[0]
y_range = ylim[1] - ylim[0]
z_range = zlim[1] - zlim[0]

# Set the box aspect to match the data ranges
ax.set_box_aspect((x_range, y_range, z_range))

plt.show()
