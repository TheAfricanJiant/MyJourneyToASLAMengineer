"""The pillars, and how good the landmark sensor is."""
PILLARS = {1: (1.0, -1.2), 2: (4.5, 1.0), 3: (7.5, -1.2), 4: (9.3, 2.5),
           5: (7.0, 6.2), 6: (4.0, 4.0), 7: (1.0, 6.2), 8: (-1.3, 2.5)}  # same as worlds/pillars.sdf

MAX_RANGE = 3.0       # [m]
SIGMA_RANGE = 0.1     # [m]
SIGMA_BEARING = 0.05  # [rad], about 3 degrees
BLIND_STEPS = range(100, 150)  # the sensor is off here, to see what happens
