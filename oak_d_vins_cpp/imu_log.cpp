// Records raw IMU data to a CSV file for Allan variance analysis.
// Run with the device stationary for at least 2 hours (overnight is better).
// Output: imu_log.csv with columns: t_s, ax, ay, az, gx, gy, gz
//
// After recording, run:   python3 allan_variance.py imu_log.csv
//
// Usage: ./imu_log [output_file]   (default: imu_log.csv)

#include <cstdio>
#include <cstring>
#include <csignal>
#include <cmath>
#include "depthai/depthai.hpp"

static volatile bool running = true;
static void on_signal(int) { running = false; }

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0);

    const char* outfile = (argc > 1) ? argv[1] : "imu_log.csv";
    FILE* fp = fopen(outfile, "w");
    if (!fp) { perror("fopen"); return 1; }
    fprintf(fp, "t_s,ax,ay,az,gx,gy,gz\n");

    signal(SIGINT, on_signal);

    dai::Pipeline pipeline;
    auto imu = pipeline.create<dai::node::IMU>();
    imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER, 100);
    imu->enableIMUSensor(dai::IMUSensor::GYROSCOPE_CALIBRATED, 100);
    imu->setBatchReportThreshold(1);
    imu->setMaxBatchReports(10);

    auto q = imu->out.createOutputQueue(100, false);
    pipeline.build();
    pipeline.start();

    printf("Logging to %s — keep device stationary. Ctrl-C to stop.\n", outfile);
    printf("Recommended: run for at least 2 hours for accurate Allan variance.\n");

    long samples = 0;
    auto t_start = std::chrono::steady_clock::now();

    while (running) {
        auto msg = q->get<dai::IMUData>();
        if (!msg) continue;
        for (const auto& pkt : msg->packets) {
            auto& a = pkt.acceleroMeter;
            auto& g = pkt.gyroscope;
            double t = std::chrono::duration<double>(a.getTimestampDevice().time_since_epoch()).count();
            fprintf(fp, "%.9f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                    t, a.x, a.y, a.z, g.x, g.y, g.z);
            ++samples;
        }
        if (samples % 10000 == 0) {
            double elapsed = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - t_start).count();
            printf("  %.0f min — %ld samples\n", elapsed / 60.0, samples);
            fflush(fp);
        }
    }

    pipeline.stop();
    fclose(fp);
    printf("Saved %ld samples to %s\n", samples, outfile);
    printf("Run:  python3 allan_variance.py %s\n", outfile);
    return 0;
}
