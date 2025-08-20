#pragma once

#include <array>

// the size of the container -- IMPORTANT: don't change below w/o also changing `array_type` in rplidar.py
#define NUM_POINTS (1500)

struct Scan {
    std::array<double, NUM_POINTS> angles{};
    std::array<double, NUM_POINTS> distances{};
    uint16_t size;

    Scan() = default;
};

#ifdef __cplusplus
extern "C" {
#endif

void initialize(const char * device_name, uint32_t baud_rate);
uint16_t get_scan(double* angles, double* distances);
void cleanup();

#ifdef __cplusplus
}
#endif

