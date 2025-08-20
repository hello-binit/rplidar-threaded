#include <iostream>
#include <chrono>
#include <thread>
#include <array>

#include "rplidar.h"

int main() {
    initialize("/dev/hello-lrf", 112500);

    // std::this_thread::sleep_for(std::chrono::seconds(50));

    // Get a scan and print its first and last points
    std::array<double, NUM_POINTS> angles{};
    std::array<double, NUM_POINTS> distances{};
    uint16_t size = get_scan(angles.data(), distances.data());
    std::cout << "Angle (" << angles[0] << ", " << angles[size-1] << "), Distances (" << distances[0] << ", " << distances[size-1] << ")" << std::endl;

    for (int i = 0; i < 25; i++) {
        uint16_t size = get_scan(angles.data(), distances.data());
        std::cout << i << "| Size " << size << ", Angle (" << angles[0] << ", " << angles[size-1] << "), Distances (" << distances[0] << ", " << distances[size-1] << ")" << std::endl;
        // for (int j = 0; j<size; j++) {
        //     std::cout << "    " << distances[j] << std::endl;
        // }
    }

    std::cout << "Exiting." << std::endl;
    cleanup();
    return 0;
}

// g++ example.cpp -o example.out -I./driver -L./driver -lrplidar -Wl,-rpath=./driver
