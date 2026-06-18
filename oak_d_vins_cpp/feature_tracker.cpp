#include <iostream>
#include <thread>
#include <chrono>

#include <arpa/inet.h>
#include <errno.h>
#include <stdio.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <unistd.h>
#include <string.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <sys/un.h>
#include <signal.h>

#include <opencv2/calib3d.hpp>

// Includes common necessary includes for development using depthai library
#include "depthai/depthai.hpp"
#include "deque"
#include "unordered_map"
#include "unordered_set"

#define CAM_W 640
#define CAM_H 400
#define PAIR_DIST_SQ 25

struct MyPoint2d {
    double x = 0;
    double y = 0;
    MyPoint2d() {}
    MyPoint2d(double px, double py) {
        x = px;
        y = py;
    }
};

struct CamData {
    cv::Mat K;       // 3x3 raw intrinsics
    cv::Mat D;       // 1x4 KB distortion [k1,k2,k3,k4]
    cv::Mat R_rect;  // 3x3 rectification rotation (for disparity-based pairing)
    cv::Mat P_rect;  // 3x4 rectified projection matrix (for disparity-based pairing)
};

double big_buf[12*1024/sizeof(double)];
bool gogogo = true;

void sig_func(int sig) {
    gogogo = false;
}

// Reads raw KB fisheye calibration from device and computes stereo rectification
// transforms. R_rect / P_rect are only needed for the disparity-based left-right
// feature pairing; features sent to VINS use the raw undistorted normalised coords.
// getCameraExtrinsics translation is in centimetres; we convert to metres.
void calc_fisheye_cam_data(dai::CalibrationHandler calibData,
                           CamData* left, CamData* right,
                           double* baseline_m) {
    auto l_intr = calibData.getCameraIntrinsics(dai::CameraBoardSocket::CAM_B, 640, 400);
    left->K = (cv::Mat_<double>(3,3) <<
        l_intr[0][0], l_intr[0][1], l_intr[0][2],
        l_intr[1][0], l_intr[1][1], l_intr[1][2],
        l_intr[2][0], l_intr[2][1], l_intr[2][2]);

    auto r_intr = calibData.getCameraIntrinsics(dai::CameraBoardSocket::CAM_C, 640, 400);
    right->K = (cv::Mat_<double>(3,3) <<
        r_intr[0][0], r_intr[0][1], r_intr[0][2],
        r_intr[1][0], r_intr[1][1], r_intr[1][2],
        r_intr[2][0], r_intr[2][1], r_intr[2][2]);

    auto l_d = calibData.getDistortionCoefficients(dai::CameraBoardSocket::CAM_B);
    left->D = (cv::Mat_<double>(1,4) << l_d[0], l_d[1], l_d[2], l_d[3]);

    auto r_d = calibData.getDistortionCoefficients(dai::CameraBoardSocket::CAM_C);
    right->D = (cv::Mat_<double>(1,4) << r_d[0], r_d[1], r_d[2], r_d[3]);

    // getCameraExtrinsics translation is in centimetres
    auto ext = calibData.getCameraExtrinsics(dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C);
    cv::Mat R = (cv::Mat_<double>(3,3) <<
        ext[0][0], ext[0][1], ext[0][2],
        ext[1][0], ext[1][1], ext[1][2],
        ext[2][0], ext[2][1], ext[2][2]);
    cv::Mat T = (cv::Mat_<double>(3,1) <<
        ext[0][3] / 100.0,
        ext[1][3] / 100.0,
        ext[2][3] / 100.0);

    cv::Mat R1, R2, P1, P2, Q;
    // balance=0.0 → crop to valid pixels only (same effect as alpha=0 in stereoRectify)
    cv::fisheye::stereoRectify(left->K, left->D, right->K, right->D,
                               cv::Size(640, 400), R, T,
                               R1, R2, P1, P2, Q,
                               cv::CALIB_ZERO_DISPARITY,
                               cv::Size(640, 400), 0.0);

    left->R_rect  = R1;
    left->P_rect  = P1;
    right->R_rect = R2;
    right->P_rect = P2;

    // T is in metres so P2[0,3] = -f * baseline_m
    *baseline_m = -P2.at<double>(0, 3) / P2.at<double>(0, 0);

    double f  = P1.at<double>(0, 0);
    double cx = P1.at<double>(0, 2);
    double cy = P1.at<double>(1, 2);
    std::cout << "Fisheye rectified: f=" << f << "  cx=" << cx << "  cy=" << cy
              << "  baseline=" << (*baseline_m * 1000.0) << " mm\n";
    std::cout << "  yaml body_T_cam0 y= " <<  (*baseline_m / 2.0) << "\n";
    std::cout << "  yaml body_T_cam1 y= " << -(*baseline_m / 2.0) << "\n";
}

int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    bool imu_ok = false;
    int ccc=0;
    enum DEV_TYPE {OAK_D, OAK_D_PRO} dev_type;

    struct sigaction act;
    memset(&act, 0, sizeof(act));
    act.sa_handler = sig_func;
    sigaction(SIGINT, &act, NULL);

    struct sockaddr_un ipc_local_addr, imu_addr, features_addr;
    memset(&ipc_local_addr, 0, sizeof(struct sockaddr_un));
    ipc_local_addr.sun_family = AF_UNIX;
    strcpy(ipc_local_addr.sun_path, "/tmp/chobits_2222");
    int ipc_sock = socket(AF_UNIX, SOCK_DGRAM, 0);
    unlink("/tmp/chobits_2222");
    bind(ipc_sock, (struct sockaddr*)&ipc_local_addr, sizeof(ipc_local_addr));
    memset(&imu_addr, 0, sizeof(struct sockaddr_un));
    imu_addr.sun_family = AF_UNIX;
    strcpy(imu_addr.sun_path, "/tmp/chobits_imu");
    memset(&features_addr, 0, sizeof(struct sockaddr_un));
    features_addr.sun_family = AF_UNIX;
    strcpy(features_addr.sun_path, "/tmp/chobits_features");

    // Create pipeline
    dai::Pipeline pipeline;

    // Define sources and outputs
    auto monoLeft = pipeline.create<dai::node::MonoCamera>();
    auto monoRight = pipeline.create<dai::node::MonoCamera>();
    auto featureTrackerLeft = pipeline.create<dai::node::FeatureTracker>();
    auto featureTrackerRight = pipeline.create<dai::node::FeatureTracker>();
    auto imu = pipeline.create<dai::node::IMU>();
    auto depth = pipeline.create<dai::node::StereoDepth>();

    // Properties
    monoLeft->setResolution(dai::MonoCameraProperties::SensorResolution::THE_400_P);
    monoLeft->setBoardSocket(dai::CameraBoardSocket::CAM_B);
    monoLeft->setFps(20);
    monoRight->setResolution(dai::MonoCameraProperties::SensorResolution::THE_400_P);
    monoRight->setBoardSocket(dai::CameraBoardSocket::CAM_C);
    monoRight->setFps(20);

    featureTrackerLeft->initialConfig->setNumTargetFeatures(200);
    featureTrackerRight->initialConfig->setNumTargetFeatures(200);
    /*dai::RawFeatureTrackerConfig config = featureTrackerLeft->initialConfig->get();
    config.cornerDetector.numMaxFeatures = 100;
    featureTrackerLeft->initialConfig->set(config);
    config = featureTrackerRight->initialConfig->get();
    config.cornerDetector.numMaxFeatures = 100;
    featureTrackerRight->initialConfig->set(config);*/
    // By default the least mount of resources are allocated
    // increasing it improves performance when optical flow is enabled
    featureTrackerLeft->setHardwareResources(2, 2);
    featureTrackerRight->setHardwareResources(2, 2);

    depth->setDefaultProfilePreset(dai::node::StereoDepth::PresetMode::ACCURACY);
    depth->initialConfig->setMedianFilter(dai::node::StereoDepth::MedianFilter::KERNEL_5x5);
    depth->setLeftRightCheck(true);
    depth->setExtendedDisparity(false);
    depth->setSubpixel(false);
    depth->setDepthAlign(dai::StereoDepthConfig::AlgorithmControl::DepthAlign::RECTIFIED_LEFT);
    depth->setAlphaScaling(0);

    // enable ACCELEROMETER at 125 hz rate
    imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER, 125);
    // enable GYROSCOPE_CALIBRATED at 100 hz rate
    imu->enableIMUSensor(dai::IMUSensor::GYROSCOPE_CALIBRATED, 100);
    // it's recommended to set both setBatchReportThreshold and setMaxBatchReports to 20 when integrating in a pipeline with a lot of input/output connections
    // above this threshold packets will be sent in batch of X, if the host is not blocked and USB bandwidth is available
    imu->setBatchReportThreshold(1);
    // maximum number of IMU packets in a batch, if it's reached device will block sending until host can receive it
    // if lower or equal to batchReportThreshold then the sending is always blocking on device
    // useful to reduce device's CPU load  and number of lost packets, if CPU load is high on device side due to multiple nodes
    imu->setMaxBatchReports(10);

    // Linking
    // StereoDepth still receives raw frames and rectifies internally (for disparity output).
    // Feature trackers receive raw unrectified frames; KB undistortion happens on the host.
    monoLeft->out.link(depth->left);
    monoLeft->out.link(featureTrackerLeft->inputImage);

    monoRight->out.link(depth->right);
    monoRight->out.link(featureTrackerRight->inputImage);

    // Create output queues directly on node outputs (replaces XLinkOut + getOutputQueue)
    auto outputFeaturesLeftQueue  = featureTrackerLeft->outputFeatures.createOutputQueue(1, false);
    auto outputFeaturesRightQueue = featureTrackerRight->outputFeatures.createOutputQueue(1, false);
    auto disp_queue = depth->disparity.createOutputQueue(1, false);
    auto imuQueue   = imu->out.createOutputQueue(5, false);

    // Build and start pipeline
    pipeline.build();
    pipeline.start();

    auto device = pipeline.getDefaultDevice();

    std::cout << "Usb speed: " << device->getUsbSpeed() << "\n";
    std::cout << "Device name: " << device->getDeviceName() << " Product name: " << device->getProductName() << "\n";
    const std::string devName = device->getDeviceName();
    if (devName == "OAK-D") {
        dev_type = OAK_D;
    } else {
        // Covers OAK-D-W, OAK-D-Pro, OAK-D-Pro-W, etc.
        dev_type = OAK_D_PRO;
    }

    dai::CalibrationHandler calibData = device->readCalibration2();
    CamData l_cam, r_cam;
    double baseline_m;
    calc_fisheye_cam_data(calibData, &l_cam, &r_cam, &baseline_m);

    int l_seq = -1, r_seq = -2, disp_seq = -3;
    std::vector<std::uint8_t> disp_frame;
    std::vector<dai::TrackedFeature> l_features, r_features;
    std::map<int, MyPoint2d> l_prv_features, r_prv_features;
    std::chrono::time_point<std::chrono::steady_clock, std::chrono::steady_clock::duration> features_tp, prv_features_tp;
    std::map<int, int> lr_id_mapping;

    // Wait for any queue event using waitAny, then poll each queue
    std::vector<std::reference_wrapper<dai::MessageQueue>> allQueues = {
        *outputFeaturesLeftQueue,
        *outputFeaturesRightQueue,
        *disp_queue,
        *imuQueue
    };

    while(gogogo) {
        dai::MessageQueue::waitAny(allQueues);

        if (auto data = outputFeaturesLeftQueue->tryGet<dai::TrackedFeatures>()) {
            l_features = data->trackedFeatures;
            l_seq = data->getSequenceNum();
            features_tp = data->getTimestampDevice();
        }
        if (auto data = outputFeaturesRightQueue->tryGet<dai::TrackedFeatures>()) {
            r_features = data->trackedFeatures;
            r_seq = data->getSequenceNum();
        }
        if (auto disp_data = disp_queue->tryGet<dai::ImgFrame>()) {
            disp_seq = disp_data->getSequenceNum();
            auto raw = disp_data->getData();
            disp_frame.assign(raw.begin(), raw.end());
        }
        if (auto imuData = imuQueue->tryGet<dai::IMUData>()) {
            auto imuPackets = imuData->packets;
            for(const auto& imuPacket : imuPackets) {
                auto& acc = imuPacket.acceleroMeter;
                auto& gyro = imuPacket.gyroscope;
                big_buf[0] = std::chrono::duration<double>(gyro.getTimestampDevice().time_since_epoch()).count();
                // translate to ros frame, easier to understand in rviz
                if (dev_type == OAK_D) {
                    big_buf[1] = acc.z;
                    big_buf[2] = acc.y;
                    big_buf[3] = -acc.x;
                    big_buf[4] = gyro.z;
                    big_buf[5] = gyro.y;
                    big_buf[6] = -gyro.x;
                } else {
                    // OAK-D-W: native Z=forward, Y=down, X=right
                    // body: x=forward(+Z), y=left(-X), z=up(-Y)
                    big_buf[1] = acc.z;
                    big_buf[2] = -acc.x;
                    big_buf[3] = -acc.y;
                    big_buf[4] = gyro.z;
                    big_buf[5] = -gyro.x;
                    big_buf[6] = -gyro.y;
                }
                sendto(ipc_sock, big_buf, 7*sizeof(double), 0, (struct sockaddr*)&imu_addr, sizeof(struct sockaddr_un));
            }
            if (!imu_ok) {
                imu_ok = true;
                std::cout<< "imu ok\n";
            }
        }

        if (l_seq == r_seq && r_seq == disp_seq) {
            l_seq = -1;
            r_seq = -2;
            disp_seq = -3;

            // Batch KB undistortion for this frame's features.
            // l_un / r_un → normalised bearing coords sent to VINS.
            // l_rect / r_rect → rectified pixel coords used only for disparity-based pairing.
            std::vector<cv::Point2f> l_raw, r_raw;
            l_raw.reserve(l_features.size());
            r_raw.reserve(r_features.size());
            for (const auto& f : l_features) l_raw.push_back({f.position.x, f.position.y});
            for (const auto& f : r_features) r_raw.push_back({f.position.x, f.position.y});

            std::vector<cv::Point2f> l_un, r_un, l_rect, r_rect;
            if (!l_raw.empty()) {
                cv::fisheye::undistortPoints(l_raw, l_un,   l_cam.K, l_cam.D);
                cv::fisheye::undistortPoints(l_raw, l_rect, l_cam.K, l_cam.D, l_cam.R_rect, l_cam.P_rect);
            }
            if (!r_raw.empty()) {
                cv::fisheye::undistortPoints(r_raw, r_un,   r_cam.K, r_cam.D);
                cv::fisheye::undistortPoints(r_raw, r_rect, r_cam.K, r_cam.D, r_cam.R_rect, r_cam.P_rect);
            }

            // Right feature id → index for O(log n) lookup
            std::map<int, size_t> r_id_idx;
            for (size_t i = 0; i < r_features.size(); ++i)
                r_id_idx[r_features[i].id] = i;

            std::map<int, MyPoint2d> features;
            int c = 0;
            big_buf[1] = std::chrono::duration<double>(features_tp.time_since_epoch()).count();
            double* buf_ptr = big_buf + 2;

            for (size_t i = 0; i < l_features.size(); ++i) {
                const auto& l_feature = l_features[i];
                float x = l_feature.position.x;
                float y = l_feature.position.y;
                double cur_un_x = l_un[i].x;
                double cur_un_y = l_un[i].y;
                features[l_feature.id] = MyPoint2d(cur_un_x, cur_un_y);

                auto lr_id = lr_id_mapping.find(l_feature.id);
                if (lr_id != lr_id_mapping.end()) {
                    auto r_it = r_id_idx.find(lr_id->second);
                    if (r_it != r_id_idx.end()) {
                        size_t ri = r_it->second;
                        double dt = std::chrono::duration<double>(features_tp - prv_features_tp).count();
                        double vx = 0, vy = 0;
                        auto prv_pos = l_prv_features.find(l_feature.id);
                        if (prv_pos != l_prv_features.end()) {
                            vx = (cur_un_x - prv_pos->second.x) / dt;
                            vy = (cur_un_y - prv_pos->second.y) / dt;
                        }
                        buf_ptr[0] = l_feature.id;
                        buf_ptr[1] = cur_un_x;
                        buf_ptr[2] = cur_un_y;
                        buf_ptr[3] = x;
                        buf_ptr[4] = y;
                        buf_ptr[5] = vx;
                        buf_ptr[6] = vy;

                        double r_un_x = r_un[ri].x;
                        double r_un_y = r_un[ri].y;
                        float rx = r_features[ri].position.x;
                        float ry = r_features[ri].position.y;
                        vx = 0; vy = 0;
                        prv_pos = r_prv_features.find(r_features[ri].id);
                        if (prv_pos != r_prv_features.end()) {
                            vx = (r_un_x - prv_pos->second.x) / dt;
                            vy = (r_un_y - prv_pos->second.y) / dt;
                        }
                        buf_ptr[7]  = r_un_x;
                        buf_ptr[8]  = r_un_y;
                        buf_ptr[9]  = rx;
                        buf_ptr[10] = ry;
                        buf_ptr[11] = vx;
                        buf_ptr[12] = vy;

                        if (c < 118) { ++c; buf_ptr += 13; }
                        continue;
                    }
                }

                // No existing lr match — use disparity to find right correspondent.
                // Disparity frame is in rectified space, so use l_rect coords for lookup.
                float rect_x = l_rect[i].x;
                float rect_y = l_rect[i].y;
                float row = roundf(rect_y);
                float col = roundf(rect_x);
                if (row < 0) row = 0;
                if (row > CAM_H - 1) row = CAM_H - 1;
                if (col < 0) col = 0;
                if (col > CAM_W - 1) col = CAM_W - 1;
                int disp = disp_frame[(int)row * CAM_W + (int)col];
                if (disp > 0) {
                    for (size_t ri = 0; ri < r_features.size(); ++ri) {
                        // Right feature positions compared in rectified space
                        float dy = rect_y - r_rect[ri].y;
                        float dx = rect_x - disp - r_rect[ri].x;
                        if (dy * dy + dx * dx <= PAIR_DIST_SQ) {
                            lr_id_mapping[l_feature.id] = r_features[ri].id;
                            double dt = std::chrono::duration<double>(features_tp - prv_features_tp).count();
                            double vx = 0, vy = 0;
                            auto prv_pos = l_prv_features.find(l_feature.id);
                            if (prv_pos != l_prv_features.end()) {
                                vx = (cur_un_x - prv_pos->second.x) / dt;
                                vy = (cur_un_y - prv_pos->second.y) / dt;
                            }
                            buf_ptr[0] = l_feature.id;
                            buf_ptr[1] = cur_un_x;
                            buf_ptr[2] = cur_un_y;
                            buf_ptr[3] = x;
                            buf_ptr[4] = y;
                            buf_ptr[5] = vx;
                            buf_ptr[6] = vy;

                            double r_un_x = r_un[ri].x;
                            double r_un_y = r_un[ri].y;
                            float rx = r_features[ri].position.x;
                            float ry = r_features[ri].position.y;
                            vx = 0; vy = 0;
                            prv_pos = r_prv_features.find(r_features[ri].id);
                            if (prv_pos != r_prv_features.end()) {
                                vx = (r_un_x - prv_pos->second.x) / dt;
                                vy = (r_un_y - prv_pos->second.y) / dt;
                            }
                            buf_ptr[7]  = r_un_x;
                            buf_ptr[8]  = r_un_y;
                            buf_ptr[9]  = rx;
                            buf_ptr[10] = ry;
                            buf_ptr[11] = vx;
                            buf_ptr[12] = vy;

                            if (c < 118) { ++c; buf_ptr += 13; }
                            break;
                        }
                    }
                }
            }

            ccc++;
            if (ccc > 60) {
                ccc = 0;
                std::cout << c << " features\n";
            }
            if (imu_ok && c > 0) {
                big_buf[0] = c;
                sendto(ipc_sock, big_buf, 13*sizeof(double)*c+2*sizeof(double), 0, (struct sockaddr*)&features_addr, sizeof(struct sockaddr_un));
            }
            l_prv_features = features;
            prv_features_tp = features_tp;
            r_prv_features.clear();
            for (size_t i = 0; i < r_features.size(); ++i)
                r_prv_features[r_features[i].id] = MyPoint2d(r_un[i].x, r_un[i].y);
        }
    }

    close(ipc_sock);
    printf("bye\n");

    return 0;
}
