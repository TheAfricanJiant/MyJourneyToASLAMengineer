"""The map and the door sensor model."""
import numpy as np

LENGTH = 10.0              # corridor from x = 0 to x = 10
DOORS = [2.0, 3.5, 7.0]    # door centres, same as in worlds/corridor.sdf
DOOR_WIDTH = 0.8

# The sensor from sheet 2: right 70% of the time at a door,
# and it wrongly says "door" 20% of the time at a wall
P_DOOR_AT_DOOR = 0.7
P_DOOR_AT_WALL = 0.2


def at_door(x):
    x = np.asarray(x, dtype=float)
    return np.any([np.abs(x - door) < DOOR_WIDTH / 2 for door in DOORS], axis=0)


def likelihood(z, positions):
    """p(z | x) for every position x. z is True for "door"."""
    p_door = np.where(at_door(positions), P_DOOR_AT_DOOR, P_DOOR_AT_WALL)
    return p_door if z else 1 - p_door
