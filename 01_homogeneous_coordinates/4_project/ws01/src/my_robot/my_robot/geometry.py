"""Lecture 2 in Python: poses as homogeneous matrices. No ROS in here."""
import numpy as np 


def normalize_angle(angle):
    """Keep an angle between -pi and pi."""
    return np.arctan2(np.sin(angle), np.cos(angle))

def v2t(pose):
    """pose (x, y, theta) to a 3x3 matrix.  Exercise 3(a)."""
    x, y, theta = pose
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, x],
                     [s, c, y],
                     [0, 0, 1]])

def t2v(T):
    """ 3x3 matrix back to a pose (x, y, theta). Exercise 3(a)."""
    return np.array([T[0, 2], 
                     T[1, 2], 
                     np.arctan2(T[1, 0], T[0, 0])])

def inverse(T):
    """Inverse T using only R and t. Question 2."""
    R, t = T[:2, :2], T[:2, 2]
    T_inv = np.eye(3)
    T_inv[:2, :2] = R.T
    T_inv[:2, 2] = -R.T @ t 
    return T_inv


def relative(p1, p2):
    """pose p2 as seen from p1. Exercise 3(b)."""
    return t2v(inverse(v2t(p1)) @ v2t(p2))