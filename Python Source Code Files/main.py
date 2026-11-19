"""MicroPython startup wrapper for the NEW-prefixed Romi firmware modules."""

import gc

gc.collect()
from NEWmain import main
gc.collect()

# from ulab import numpy as np
#
# Ao = np.array([[0.626698497253752, -4.167863320811031, 0.015977304317539],
#               [0.015977304317539, 0.341728913873389, 1.721713752093125e-04],
#               [0, -1.164044982650401e+02, 1]])
#
# Bo = np.array([[1.314021289666794, 4.167863320811031],
#               [0.014159888802261, 0.658271086126611],
#               [0, 1.164044982650401e+02]])
#
# Co = np.array([[1, 0, 0],
#               [0, 1, 0],
#               [0, 0, 1]])
#
# Do = np.array([[0, 0],
#               [0, 0],
#               [0, 0]])
#
# zeta = 0.9
# t_set = 0.3
# x_h = np.array([1, 0.2, -0.5])
# w = np.array([2, 0.21])
#
# x_next = np.dot(Ao, x_h) + np.dot(Bo, w)
# print("x_next:", x_next)

main()
