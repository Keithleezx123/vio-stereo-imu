#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include "depthai/depthai.hpp"

static const char* accName(dai::IMUReport::Accuracy a) {
    switch (a) {
        case dai::IMUReport::Accuracy::UNRELIABLE: return "UNRELIABLE";
        case dai::IMUReport::Accuracy::LOW:        return "LOW";
        case dai::IMUReport::Accuracy::MEDIUM:     return "MEDIUM";
        case dai::IMUReport::Accuracy::HIGH:       return "HIGH";
        default:                                   return "?";
    }
}

struct Stats {
    double sumX=0, sumY=0, sumZ=0;
    double sumX2=0, sumY2=0, sumZ2=0;
    int n=0;
    int acc_counts[4]={};
    int32_t last_seq=-1;
    int dropped=0;
    float last_x=0, last_y=0, last_z=0;
    int stuck=0;

    void add(float x, float y, float z, int32_t seq, dai::IMUReport::Accuracy acc) {
        if (last_seq >= 0 && seq != last_seq + 1)
            dropped += seq - last_seq - 1;
        last_seq = seq;

        if (n > 0 && x == last_x && y == last_y && z == last_z)
            ++stuck;
        last_x=x; last_y=y; last_z=z;

        sumX+=x; sumY+=y; sumZ+=z;
        sumX2+=x*x; sumY2+=y*y; sumZ2+=z*z;
        ++n;

        int ai = (int)acc;
        if (ai >= 0 && ai <= 3) acc_counts[ai]++;
    }

    double meanX() const { return n ? sumX/n : 0; }
    double meanY() const { return n ? sumY/n : 0; }
    double meanZ() const { return n ? sumZ/n : 0; }
    double stdX()  const { return n>1 ? sqrt(sumX2/n - (sumX/n)*(sumX/n)) : 0; }
    double stdY()  const { return n>1 ? sqrt(sumY2/n - (sumY/n)*(sumY/n)) : 0; }
    double stdZ()  const { return n>1 ? sqrt(sumZ2/n - (sumZ/n)*(sumZ/n)) : 0; }
};

int main() {
    setvbuf(stdout, nullptr, _IOLBF, 0);

    dai::Pipeline pipeline;
    auto imu = pipeline.create<dai::node::IMU>();

    // Match rates so each IMUPacket delivers fresh readings for both sensors
    imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER, 100);
    imu->enableIMUSensor(dai::IMUSensor::GYROSCOPE_CALIBRATED, 100);
    imu->setBatchReportThreshold(1);
    imu->setMaxBatchReports(10);

    auto imuQueue = imu->out.createOutputQueue(50, false);
    pipeline.build();
    pipeline.start();

    printf("Collecting IMU data for 5 seconds — keep device stationary...\n");

    const int TARGET = 500;   // 100 Hz * 5 s
    Stats aStats, gStats;
    auto t0 = std::chrono::steady_clock::now();

    while (aStats.n < TARGET || gStats.n < TARGET) {
        double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        if (elapsed > 8.0) { printf("Timeout waiting for samples.\n"); break; }

        auto msg = imuQueue->get<dai::IMUData>();
        if (!msg) continue;
        for (const auto& pkt : msg->packets) {
            auto& a = pkt.acceleroMeter;
            auto& g = pkt.gyroscope;
            if (a.sequence >= 0)
                aStats.add(a.x, a.y, a.z, a.sequence, a.accuracy);
            if (g.sequence >= 0)
                gStats.add(g.x, g.y, g.z, g.sequence, g.accuracy);
        }
    }

    double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    pipeline.stop();

    double aRate = aStats.n / elapsed;
    double gRate = gStats.n / elapsed;

    printf("\n=== Accelerometer (%d samples in %.1fs, %.0f Hz) ===\n",
           aStats.n, elapsed, aRate);
    printf("  mean  x=%+.4f  y=%+.4f  z=%+.4f  m/s²\n",
           aStats.meanX(), aStats.meanY(), aStats.meanZ());
    printf("  stddev x=%.5f  y=%.5f  z=%.5f  m/s²\n",
           aStats.stdX(), aStats.stdY(), aStats.stdZ());
    double gmag = sqrt(aStats.meanX()*aStats.meanX() + aStats.meanY()*aStats.meanY() + aStats.meanZ()*aStats.meanZ());
    printf("  gravity |a| = %.4f m/s²  (expected 9.81)\n", gmag);
    printf("  dropped = %d  |  stuck = %d\n", aStats.dropped, aStats.stuck);
    printf("  accuracy  UNRELIABLE=%d  LOW=%d  MEDIUM=%d  HIGH=%d\n",
           aStats.acc_counts[0], aStats.acc_counts[1], aStats.acc_counts[2], aStats.acc_counts[3]);

    printf("\n=== Gyroscope (%d samples in %.1fs, %.0f Hz) ===\n",
           gStats.n, elapsed, gRate);
    printf("  mean  x=%+.5f  y=%+.5f  z=%+.5f  rad/s\n",
           gStats.meanX(), gStats.meanY(), gStats.meanZ());
    printf("  stddev x=%.5f  y=%.5f  z=%.5f  rad/s\n",
           gStats.stdX(), gStats.stdY(), gStats.stdZ());
    double gbias = sqrt(gStats.meanX()*gStats.meanX() + gStats.meanY()*gStats.meanY() + gStats.meanZ()*gStats.meanZ());
    printf("  bias |ω| = %.5f rad/s  (expected <0.05 stationary)\n", gbias);
    printf("  dropped = %d  |  stuck = %d\n", gStats.dropped, gStats.stuck);
    printf("  accuracy  UNRELIABLE=%d  LOW=%d  MEDIUM=%d  HIGH=%d\n",
           gStats.acc_counts[0], gStats.acc_counts[1], gStats.acc_counts[2], gStats.acc_counts[3]);

    // --- PASS/FAIL ---
    bool pass = true;
    printf("\n=== Diagnostics ===\n");

    auto check = [&](bool ok, const char* msg) {
        printf("  [%s] %s\n", ok ? "PASS" : "FAIL", msg);
        if (!ok) pass = false;
    };

    check(aStats.n >= TARGET * 0.9,        "Accel sample count (>=90% of expected)");
    check(gStats.n >= TARGET * 0.9,        "Gyro  sample count (>=90% of expected)");
    check(aRate >= 80 && aRate <= 120,      "Accel rate in 80–120 Hz");
    check(gRate >= 80 && gRate <= 120,      "Gyro  rate in 80–120 Hz");
    check(fabs(gmag - 9.81) < 0.5,         "Gravity |a| within ±0.5 m/s² of 9.81");
    check(gbias < 0.05,                    "Gyro bias |ω| < 0.05 rad/s stationary");
    check(aStats.dropped == 0,             "No dropped accelerometer packets");
    check(gStats.dropped == 0,             "No dropped gyroscope packets");
    check(aStats.stuck < aStats.n / 10,    "No stuck accelerometer values");
    check(gStats.stuck < gStats.n / 10,    "No stuck gyroscope values");
    check(aStats.stdX() < 1.0 && aStats.stdY() < 1.0 && aStats.stdZ() < 1.0,
                                           "Accel noise <1.0 m/s² per axis");
    check(gStats.stdX() < 0.1 && gStats.stdY() < 0.1 && gStats.stdZ() < 0.1,
                                           "Gyro noise <0.1 rad/s per axis");
    check(aStats.acc_counts[2] + aStats.acc_counts[3] > aStats.n / 2,
                                           ">50% accel samples at MEDIUM or HIGH accuracy");
    check(gStats.acc_counts[2] + gStats.acc_counts[3] > gStats.n / 2,
                                           ">50% gyro  samples at MEDIUM or HIGH accuracy");

    printf("\n  Overall: %s\n\n", pass ? "PASS" : "FAIL — see above");
    return pass ? 0 : 1;
}
