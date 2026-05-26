#include <cmath>
#include <cstdio>
#include "depthai/depthai.hpp"

// Prints a 1-second average of raw accelerometer reading.
// Run this while holding the device in known orientations to find
// which native axis aligns with gravity for your mounting position.
int main() {
    setvbuf(stdout, nullptr, _IOLBF, 0);

    dai::Pipeline pipeline;
    auto imu = pipeline.create<dai::node::IMU>();
    imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER, 100);
    imu->enableIMUSensor(dai::IMUSensor::GYROSCOPE_CALIBRATED, 100);
    imu->setBatchReportThreshold(1);
    imu->setMaxBatchReports(10);

    auto q = imu->out.createOutputQueue(50, false);
    pipeline.build();
    pipeline.start();

    printf("Raw IMU live display — gravity = 9.81 m/s² on the axis pointing UP\n");
    printf("Accel (m/s²):  X      Y      Z   |  |g|    | Gyro (rad/s):  X       Y       Z\n");
    printf("-------------------------------------------------------------------------------\n");

    auto t0 = std::chrono::steady_clock::now();
    double sx=0,sy=0,sz=0,sgx=0,sgy=0,sgz=0;
    int n=0;

    while (true) {
        auto msg = q->get<dai::IMUData>();
        if (!msg) continue;
        for (const auto& pkt : msg->packets) {
            auto& a = pkt.acceleroMeter;
            auto& g = pkt.gyroscope;
            sx+=a.x; sy+=a.y; sz+=a.z;
            sgx+=g.x; sgy+=g.y; sgz+=g.z;
            ++n;
        }
        double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();
        if (elapsed >= 1.0 && n > 0) {
            double ax=sx/n, ay=sy/n, az=sz/n;
            double gx=sgx/n, gy=sgy/n, gz=sgz/n;
            double mag = sqrt(ax*ax+ay*ay+az*az);
            printf("  acc: %+7.3f %+7.3f %+7.3f  | %5.3f  | gyro: %+7.4f %+7.4f %+7.4f\n",
                   ax, ay, az, mag, gx, gy, gz);
            sx=sy=sz=sgx=sgy=sgz=0; n=0;
            t0 = std::chrono::steady_clock::now();
        }
    }

    pipeline.stop();
    return 0;
}
