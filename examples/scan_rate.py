import rplidar
from stretch_body.device import Device
import time
import numpy as np
np.set_printoptions(precision=3, linewidth=100, suppress=True)

params = Device('lidar').params
rplidar.initialize(params['usb_name'], params['baud'])

num_loops = 50
actual_dt_history = []
overall_start = time.time()
for _ in range(num_loops):
    start = time.time()
    scan = rplidar.get_scan()
    print(f'Got {scan.shape} measurments')
    print(scan[:5, :])
    end = time.time()
    actual_dt_history.append([start, end])
overall_end = time.time()

actual_dt_history = np.array(actual_dt_history)
total_time = actual_dt_history[:, 1] - actual_dt_history[:, 0]
dt_mean = np.mean(total_time)
freq_mean = 1.0 / dt_mean
print()
print(f"Avg status FPS: {freq_mean:.2f}")
print(f"Avg overall FPS: {num_loops/(overall_end - overall_start):.2f}")

rplidar.shutdown()

