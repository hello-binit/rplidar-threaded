import ctypes
import atexit
import numpy as np

lib = ctypes.CDLL('./driver/librplidar.so')
connected = False

# ------------- initialize -------------
lib.initialize.argtypes = [ctypes.c_char_p, ctypes.c_uint32]
lib.initialize.restype = None
def initialize(device_name: str, baud_rate: int):
    global connected
    if connected:
        return

    lib.initialize(device_name.encode('utf-8'), ctypes.c_uint32(baud_rate))
    connected = True

# ------------- get_scan -------------
lib.get_scan.argtypes = [ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double)]
lib.get_scan.restype = ctypes.c_uint16
def get_scan():
    global connected
    if not connected:
        print("Not connected")
        return False

    array_type = ctypes.c_double * 1500
    angles_container = array_type()
    distances_container = array_type()
    size = lib.get_scan(angles_container, distances_container)
    return np.array([angles_container[:size], distances_container[:size]]).T

# ------------- shutdown -------------
lib.cleanup.argtypes = []
lib.cleanup.restype = None
def shutdown():
    global connected
    if not connected:
        return

    lib.cleanup()
    connected = False

atexit.register(shutdown)

