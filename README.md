## rplidar-threaded

Most of the libraries for the RPLidar A1 have timing issues (manifests as serial exceptions) when used in Python threads or time-bound callbacks (e.g. Matplotlib's animation callback). This library fixes that by collecting scans in a separate thread and making them available to Python via queues. In the thread, the C++ SDK is used because it has lower CPU usage than the Python SDK.

```
pip install rplidar-threaded
```

### Quickstart

```python
import rplidar_threaded as rt

rt.initialize('/dev/ttyACM0', 115200)

for _ in range(10):
    print(rt.get_scan())

rt.shutdown()
```

### Building from source

```
cd rplidar-threaded
git submodule update --init

cd src/rplidar_threaded/driver/rplidar_sdk
make

cd ..
make

cd ../../..
uv build
uv publish
```
