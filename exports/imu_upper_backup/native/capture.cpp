// Independent LPMS collector. No ROS, MCU communication, flash writes or resets.
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include "LpmsIG1I.h"
#include "LpmsIG1Registers.h"

namespace {
volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }
double clock_seconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
struct Release { void operator()(IG1I* p) const { if (p) p->release(); } };
void number(double value) { if (std::isfinite(value)) std::cout << value; else std::cout << "null"; }
void string(const std::string& value) {
    std::cout << '"';
    for (unsigned char ch : value) {
        if (ch == '"' || ch == '\\') std::cout << '\\' << ch;
        else if (ch >= 32 && ch < 127) std::cout << ch;
        else std::cout << '?';
    }
    std::cout << '"';
}
}

int main(int argc, char** argv) {
    if (argc != 3) { std::cerr << "usage: lpms_capture PORT BAUD\n"; return 2; }
    std::signal(SIGINT, stop); std::signal(SIGTERM, stop);
    std::cout << std::setprecision(15);
    std::unique_ptr<IG1I, Release> sensor(IG1Factory());
    if (!sensor) return 2;
    sensor->setVerbose(VERBOSE_NONE);
    sensor->setAutoReconnectStatus(false);
    try { sensor->connect(argv[1], std::stoi(argv[2])); }
    catch (...) { std::cerr << "invalid port/baud\n"; return 2; }
    double began = clock_seconds(), last_sample = began;
    bool connected = false;
    unsigned long long sequence = 0;
    while (running) {
        const double now = clock_seconds();
        const int status = sensor->getStatus();
        if (status != STATUS_CONNECTED) {
            if (connected || status == STATUS_CONNECTION_ERROR || now - began > 15) {
                std::cerr << "IMU connection lost or timed out, status=" << status << '\n'; return 3;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2)); continue;
        }
        IG1SettingsI settings;
        sensor->getSettings(settings);
        if (!connected) {
            const auto required = TDR_ACC_CALIBRATED_OUTPUT_ENABLED |
                TDR_GYR1_ALIGN_CALIBRATED_OUTPUT_ENABLED | TDR_QUAT_OUTPUT_ENABLED;
            if ((settings.transmitDataConfig & required) != required) {
                std::cerr << "Missing calibrated acceleration, gyro1 alignment or quaternion output; "
                             "collector does not change sensor output settings. flags="
                          << settings.transmitDataConfig << '\n'; return 4;
            }
            IG1InfoI info; sensor->getInfo(info);
            std::cout << "{\"event\":\"metadata\",\"device\":"; string(info.deviceName);
            std::cout << ",\"serial\":"; string(info.serialNumber);
            std::cout << ",\"firmware\":"; string(info.firmwareInfo);
            std::cout << ",\"configured_hz\":" << settings.dataStreamFrequency
                      << ",\"timestamp_unit\":\"raw_unknown\",\"all_queued_samples\":true,\"queue_capacity\":"
                      << sensor->getSensorDataQueueSize() << "}\n" << std::flush;
            connected = true; last_sample = now;
        }
        IG1ImuDataI data;
        // Publish every available sample, instead of retaining only the newest one.
        for (int batch = 0; batch < 512 && running && sensor->getImuData(data); ++batch) {
            last_sample = clock_seconds();
            const double scale = settings.useRadianOutput ? 1.0 : std::acos(-1.0) / 180.0;
            std::cout << "{\"event\":\"sample\",\"seq\":" << ++sequence << ",\"recv\":" << last_sample
                      << ",\"tick\":" << data.timestamp << ",\"q\":[";
            for (int i : {1, 2, 3, 0}) { if (i != 1) std::cout << ','; number(data.quaternion.data[i]); }
            std::cout << "],\"gyro\":[";
            for (int i = 0; i < 3; ++i) { if (i) std::cout << ','; number(data.gyroIIAlignmentCalibrated.data[i] * scale); }
            std::cout << "],\"acc\":[";
            // Match the existing project's BE acceleration sign and SI conversion.
            for (int i = 0; i < 3; ++i) { if (i) std::cout << ','; number(-data.accCalibrated.data[i] * 9.80665); }
            std::cout << "]}\n";
        }
        std::cout.flush();
        if (clock_seconds() - last_sample > 2) { std::cerr << "No IMU samples for 2 seconds\n"; return 5; }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return 0;
}
