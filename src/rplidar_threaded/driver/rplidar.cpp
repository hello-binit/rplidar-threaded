#include "readerwriterqueue/readerwriterqueue.h"
#include <iostream>
#include <thread>
#include <cstdint>
#include <atomic>
#include <algorithm>
#include <string.h>
#include <math.h>

#include "sl_lidar.h"
#include "sl_lidar_driver.h"

#include "rplidar.h"

#include <unistd.h>
static inline void delay(sl_word_size_t ms){
    while (ms>=1000){
        usleep(1000*1000);
        ms-=1000;
    };
    if (ms!=0)
        usleep(ms*1000);
}

#define DEG2RAD(x) ((x)*M_PI/180.)

using namespace sl;
using namespace moodycamel;

static float getAngle(const sl_lidar_response_measurement_node_hq_t& node)
{
    return node.angle_z_q14 * 90.f / 16384.f;
}

std::atomic<bool> exitSignal{false}, initSignal{false}; // thread-safe
BlockingReaderWriterQueue<Scan> scan_queue(100);
Scan scan;
std::thread driver_thread;

void driver_loop(const char * device_name, sl_u32 baud_rate) {
    sl_result op_result;

    // printf("Ultra simple LIDAR data grabber for SLAMTEC LIDAR.\n"
    //        "Version: %s\n", SL_LIDAR_SDK_VERSION);

    // create the driver instance
    ILidarDriver * drv = *createLidarDriver();
    if (!drv) {
        fprintf(stderr, "Error, insufficent memory\n");
        exit(-2);
    }

    IChannel* _channel = (*createSerialPortChannel(device_name, baud_rate));
    if (SL_IS_FAIL((drv)->connect(_channel))) {
        fprintf(stderr, "Error, couldn't connect to port\n");
        delete drv;
        exit(-2);
    }

    // sl_lidar_response_device_info_t devinfo;
    // op_result = drv->getDeviceInfo(devinfo);
    // if (SL_IS_FAIL(op_result)) {
    //     if (op_result == SL_RESULT_OPERATION_TIMEOUT) {
    //         fprintf(stderr, "Error, getDeviceInfo operation time out. SL_RESULT_OPERATION_TIMEOUT!\n");
    //     } else {
    //         fprintf(stderr, "Error, getDeviceInfo unexpected error, code: %x\n", op_result);
    //     }
    //     delete drv;
    //     exit(-2);
    // }

    // // print out the device serial number, firmware and hardware version number..
    // printf("SLAMTEC LIDAR S/N: ");
    // for (int pos = 0; pos < 16 ;++pos) {
    //     printf("%02X", devinfo.serialnum[pos]);
    // }

    // printf("\n"
    //         "Firmware Ver: %d.%02d\n"
    //         "Hardware Rev: %d\n"
    //         , devinfo.firmware_version>>8
    //         , devinfo.firmware_version & 0xFF
    //         , (int)devinfo.hardware_version);



    // check health...
    sl_lidar_response_device_health_t healthinfo;
    op_result = drv->getHealth(healthinfo);
    if (SL_IS_FAIL(op_result)) {
        fprintf(stderr, "Error, cannot retrieve the lidar health code: %x\n", op_result);
        delete drv;
        exit(-2);
    }

    switch (healthinfo.status) {
        case SL_LIDAR_STATUS_OK:
            // fprintf(stdout, "SLLidar health status : OK.\n");
            break;
        case SL_LIDAR_STATUS_WARNING:
            fprintf(stdout, "SLLidar health status : Warning.\n");
            break;
        case SL_LIDAR_STATUS_ERROR:
            // enable the following code if you want slamtec lidar to be reboot by software
            // drv->reset();
            fprintf(stderr, "Error, SLLidar internal error detected. Please reboot the device to retry.\n");
            delete drv;
            exit(-2);
        default:
            // enable the following code if you want slamtec lidar to be reboot by software
            // drv->reset();
            fprintf(stderr, "Error, Unknown internal error detected. Please reboot the device to retry.\n");
            delete drv;
            exit(-2);
    }

    // check scan modes
    std::vector<LidarScanMode> allSupportedScanModes;
    op_result = drv->getAllSupportedScanModes(allSupportedScanModes);
    if (SL_IS_FAIL(op_result)) {
        fprintf(stderr, "Error, cannot retrieve getAllSupportedScanModes: %x\n", op_result);
        delete drv;
        exit(-2);
    }


    sl_u16 selectedScanMode = sl_u16(-1);
    for (std::vector<LidarScanMode>::iterator iter = allSupportedScanModes.begin(); iter != allSupportedScanModes.end(); iter++) {
        // fprintf(stdout, "Supported scan mode %s\n", iter->scan_mode);
        // fprintf(stdout, "   Time cost for one measurement (in microseconds) is %f us\n", iter->us_per_sample);
        // fprintf(stdout, "   Max distance (in meters) is %f m\n", iter->max_distance);

        if (strcmp(iter->scan_mode, "Boost") == 0) {
            selectedScanMode = iter->id;
            // fprintf(stdout, "   Selected scan mode is %d\n", selectedScanMode);
        }
    }

    drv->setMotorSpeed();

    // start scan...
    LidarScanMode current_scan_mode;
    op_result = drv->startScanExpress(false /* not force scan */, selectedScanMode, 0, &current_scan_mode);
    if (SL_IS_FAIL(op_result)) {
        fprintf(stderr, "Error, can't start scan: %08x\n", op_result);
        delete drv;
        exit(-2);
    }

    float scan_frequency = 10.0; // 10hz

    // int points_per_circle = (int)(1000*1000/current_scan_mode.us_per_sample/scan_frequency);
    // size_t angle_compensate_multiple = points_per_circle/360.0  + 1;
    // if(angle_compensate_multiple < 1)
    //         angle_compensate_multiple = 1.0;
    float max_distance = (float)current_scan_mode.max_distance;
    // fprintf(stdout, "current scan mode: %s, sample rate: %d Khz, max_distance: %.1f m, scan frequency:%.1f Hz\n",
    //         current_scan_mode.scan_mode, (int)(1000/current_scan_mode.us_per_sample+0.5), max_distance, scan_frequency);
    initSignal = true;

    // fetch scan and add it to queue...
    Scan to_report;
    while (!exitSignal) {
        size_t count = NUM_POINTS;
        sl_lidar_response_measurement_node_hq_t nodes[count];

        op_result = drv->grabScanDataHq(nodes, count);
        if (SL_IS_FAIL(op_result)) {
            fprintf(stderr, "Error, failed grabScanDataHq\n");
            continue;
        }
        op_result = drv->ascendScanData(nodes, count);
        if (SL_IS_FAIL(op_result)) {
            fprintf(stderr, "Error, failed ascendScanData\n");
            continue;
        }

        uint16_t real_count = 0;
        for (size_t pos = 0; pos < count; pos++) {
            double distance = nodes[pos].dist_mm_q2/4.0f;
            if (distance != 0.0) {
                to_report.angles[real_count] = DEG2RAD(getAngle(nodes[pos]));
                to_report.distances[real_count] = nodes[pos].dist_mm_q2/4.0f;
                real_count++;
            }
        }
        to_report.size = real_count;
        scan_queue.enqueue(to_report);

        // fprintf(stdout, "Scan w/%ld points (%f, %f)\n", count, DEG2RAD(getAngle(nodes[0])), DEG2RAD(getAngle(nodes[count-1])));
    }

    drv->stop();
    delay(200);
    drv->setMotorSpeed(0);
    if(drv) {
        delete drv;
        drv = NULL;
    }
}

extern "C" {
void initialize(const char * device_name, uint32_t baud_rate) {
    initSignal = false;
    driver_thread = std::thread(driver_loop, std::ref(device_name), std::ref(baud_rate));
    while (!initSignal) {}
}

uint16_t get_scan(double* angles, double* distances) {
    do {
        scan_queue.wait_dequeue(scan);
    } while (scan_queue.size_approx() > 0); // only return latest data
    std::copy(scan.angles.begin(), scan.angles.begin() + NUM_POINTS, angles);
    std::copy(scan.distances.begin(), scan.distances.begin() + NUM_POINTS, distances);
    return scan.size;
}

void cleanup() {
    exitSignal = true;
    if (driver_thread.joinable()) {
        driver_thread.join();
        // std::cout << "len(scan_queue)=" << scan_queue.size_approx() << std::endl;
    }
}
} // END extern "C"

