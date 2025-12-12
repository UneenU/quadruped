import numpy as np
from math import *


def Rx(om):
    return np.array([
        [1, 0, 0, 0],
        [0, cos(om), -sin(om), 0],
        [0, sin(om), cos(om), 0],
        [0, 0, 0, 1]
    ])


def Ry(fi):
    return np.array([
        [cos(fi), 0, sin(fi), 0],
        [0, 1, 0, 0],
        [-sin(fi), 0, cos(fi), 0],
        [0, 0, 0, 1]
    ])


def Rz(psi):
    return np.array([
        [cos(psi), -sin(psi), 0, 0],
        [sin(psi), cos(psi), 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])


def Rxyz(om, fi, psi):
    return Rx(om) @ Ry(fi) @ Rz(psi)

def Tm(xm, ym, zm, om, fi, psi):
    return Rxyz(om, fi, psi) @ np.array(
        [[1, 0, 0, xm], [0, 1, 0, ym], [0, 0, 1, zm], [0, 0, 0, 1]])


def T_rightback(Tm, L, W):
    return Tm @ np.array([
        [cos(pi / 2), 0, sin(pi / 2), -L / 2],
        [0, 1, 0, 0],
        [-sin(pi / 2), 0, cos(pi / 2), W / 2],
        [0, 0, 0, 1]
    ])


def T_rightfront(T_m, L, W):
    return T_m @ np.array([
        [cos(pi / 2), 0, sin(pi / 2), L / 2],
        [0, 1, 0, 0],
        [-sin(pi / 2), 0, cos(pi / 2), W / 2],
        [0, 0, 0, 1]
    ])


def T_leftfront(T_m, L, W):
    return T_m @ np.array([
        [cos(-pi / 2), 0, sin(-pi / 2), L / 2],
        [0, 1, 0, 0],
        [-sin(-pi / 2), 0, cos(-pi / 2), -W / 2],
        [0, 0, 0, 1]
    ])


def T_leftback(T_m, L, W):
    return T_m @ np.array([
        [cos(-pi / 2), 0, sin(-pi / 2), -L / 2],
        [0, 1, 0, 0],
        [-sin(-pi / 2), 0, cos(-pi / 2), -W / 2],
        [0, 0, 0, 1]
    ])


def T_0_1(theta1, L1):
    return np.array([
        [cos(theta1), -sin(theta1), 0, -L1 * cos(theta1)],
        [sin(theta1), cos(theta1), 0, -L1 * sin(theta1)],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])


def T_1_2():
    return np.linalg.inv(np.array([
        [0, -1, 0, 0],
        [0, 0, 1, 0],
        [-1, 0, 0, 0],
        [0, 0, 0, 1]
    ]))


def T_2_3(theta2, L2):
    return np.array([
        [cos(theta2), -sin(theta2), 0, L2 * cos(theta2)],
        [sin(theta2), cos(theta2), 0, L2 * sin(theta2)],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])


def T_3_4(theta3, L3):
    return np.array([
        [cos(theta3), -sin(theta3), 0, L3 * cos(theta3)],
        [sin(theta3), cos(theta3), 0, L3 * sin(theta3)],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])


def T_0_4(T_0_1, T_1_2, T_2_3, T_3_4):
    return T_0_1 @ T_1_2 @ T_2_3 @ T_3_4


def T_0_4(theta1, theta2, theta3, L1, L2, L3):
    return T_0_1(theta1, L1) @ T_1_2() @ T_2_3(theta2, L2) @ T_3_4(theta3, L3)


def theta1(x4, y4, z4, L1):
    return -atan2(-y4, x4) + atan2(sqrt(x4 ** 2 + y4 ** 2 - L1 ** 2), -L1)


def theta3(x4, y4, z4, L1, L2, L3, type):
    D = (x4 ** 2 + y4 ** 2 - L1 ** 2 + z4 ** 2 - L2 ** 2 - L3 ** 2) / (2 * L2 * L3)
    if type == "r":
        return atan2(sqrt(1 - D ** 2), D)
    if type == "l":
        return atan2(-sqrt(1 - D ** 2), D)


def theta2(x4, y4, z4, L1, L2, L3, th3):
    return atan2(z4, sqrt(x4 ** 2 + y4 ** 2 - L1 ** 2)) - atan2(L3 * sin(th3),
                                                                L2 + L3 * cos(th3))
