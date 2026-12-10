// Unit tests for optional GazeboLidarDriver and lidar::makeLidarDriver("gazebo") seam, and for the camera source
// "gazebo" (GazeboCamera.h) over the same loopback fakes: its read and control bounds when the simulator stalls.

#include "fake_gazebo_endpoint.h"
#ifdef GAZEBO_SIM_HAS_CAMERA_SOURCES
#include "gazebo_sim/GazeboCamera.h"
#endif
#include "gazebo_sim/GazeboLidarDriver.h"
#include "LidarFactory.h"
#include "log_capture.h"

#include <gtest/gtest.h>

#ifdef GAZEBO_SIM_HAS_CAMERA_SOURCES
#include <linux/videodev2.h>
#endif

#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace gz   = agent_drive::gazebo_sim;
namespace fake = agent_drive::gazebo_sim::test;

namespace
{

gazebo_sim_link::LidarScanMsg fiveBeamCcw()
{
    gazebo_sim_link::LidarScanMsg msg;
    msg.scan_start_ns       = 5'000'000'000LL;
    msg.scan_end_ns         = 5'002'000'000LL;
    msg.angle_min_rad       = -0.5f;
    msg.angle_increment_rad = 0.25f;
    msg.sweep_direction     = 1;
    msg.range_min_m         = 0.05f;
    msg.range_max_m         = 25.0f;
    msg.ranges_m            = {1.5f, std::nanf(""), -2.0f, 24.75f, 3.25f};
    msg.intensities         = {35.0f, 0.0f, 0.0f, 200.0f, 255.0f};
    msg.beam_time_offset_us = {0, 500, 1000, 1500, 2000};
    return msg;
}

TEST(GazeboLidarScan, ConvertsMessageAndBeamOffsetsToScanData)
{
    gazebo_sim_link::Decoded<gazebo_sim_link::LidarScanMsg> scan{{}, fiveBeamCcw()};
    scan.header.seq           = 70001;
    scan.header.stamp_mono_ns = 5'002'000'000LL;
    bool        clamped       = true;
    std::string refusal;

    const auto out = gz::scanDataFromMessage(scan, 5'002'100, clamped, refusal);
    ASSERT_TRUE(out) << refusal;
    EXPECT_FALSE(clamped);
    EXPECT_EQ(out->num_points, 5u);
    EXPECT_EQ(out->ranges_m, (std::vector<float>{1.5f, 0.0f, 0.0f, 24.75f, 3.25f}));
    EXPECT_EQ(out->angles_rad, (std::vector<float>{-0.5f, -0.25f, 0.0f, 0.25f, 0.5f}));
    EXPECT_FLOAT_EQ(out->time_increment_s, 0.0005f);
    EXPECT_EQ(out->rx_steady_us, 5'002'000);
    EXPECT_EQ(out->acquisition_steady_us, 0);
    EXPECT_TRUE(out->receive_timing_checked);
    EXPECT_EQ(out->receive_earliest_us, 5'002'100 - 2000);
    EXPECT_EQ(out->receive_latest_us, 5'002'100);
    EXPECT_EQ(out->delivery_steady_us, 5'002'100);
    EXPECT_EQ(out->intensities, scan.payload.intensities);
}

TEST(GazeboLidarScan, ClampsFutureStampAndWrapsClockwiseFullTurn)
{
    gazebo_sim_link::Decoded<gazebo_sim_link::LidarScanMsg> scan{{}, fiveBeamCcw()};
    scan.header.stamp_mono_ns       = 9'000'000'000LL;
    scan.payload.ranges_m.assign(2160, 2.0f);
    scan.payload.intensities.clear();
    scan.payload.beam_time_offset_us.clear();
    scan.payload.angle_min_rad       = 0.0f;
    scan.payload.angle_increment_rad = static_cast<float>(2.0 * M_PI / 2160.0);
    scan.payload.sweep_direction     = -1;
    scan.payload.scan_start_ns       = 8'900'000'000LL;
    scan.payload.scan_end_ns         = 8'999'953'703LL;

    bool        clamped = false;
    std::string refusal;
    auto        out = gz::scanDataFromMessage(scan, 8'999'000, clamped, refusal);
    ASSERT_TRUE(out) << refusal;
    EXPECT_TRUE(clamped);
    EXPECT_EQ(out->rx_steady_us, 8'999'000);
    EXPECT_NEAR(out->angles_rad[540], -M_PI / 2.0, 1e-6);
    EXPECT_NEAR(out->angles_rad[1080], M_PI, 1e-6);
    lidar::mirrorScanUpsideDown(*out);
    EXPECT_NEAR(out->angles_rad[540], M_PI / 2.0, 1e-6);
}

TEST(GazeboLidarDriver, FactoryStreamsOverLoopbackAndHonorsStopCheck)
{
    // Declare callback-captured state before `driver` so ~LidarDriver() joins its receive thread first.
    std::atomic<bool>            stop{true};
    std::mutex                   mtx;
    std::vector<lidar::ScanData> scans;
    const std::thread::id        caller_tid = std::this_thread::get_id();
    std::thread::id              cb_tid     = caller_tid;
    fake::FakeStatePublisher     pub;
    fake::LogCapture             logs;

    lidar::LidarDriverSpec spec;
    spec.type        = "gazebo";
    spec.ip          = "127.0.0.1";
    spec.port        = pub.port();
    spec.id          = "lidar0";
    spec.upside_down = true;
    spec.reconnect   = false;
    auto driver      = lidar::makeLidarDriver(spec);
    ASSERT_TRUE(driver);

    driver->setStopCheck([&] { return stop.load(); });
    EXPECT_FALSE(driver->connect());

    stop.store(false);
    ASSERT_TRUE(driver->connect());
    EXPECT_TRUE(driver->isConnected());

    ASSERT_TRUE(driver->startScanning([&](lidar::ScanData s) {
        std::lock_guard<std::mutex> lock(mtx);
        cb_tid = std::this_thread::get_id();
        scans.push_back(std::move(s));
    }));

    // Malformed frame is dropped and logged; valid frame arrives mirrored (upside_down=true).
    pub.publish({0x00, 0x01, 0x02});
    auto msg        = fiveBeamCcw();
    msg.scan_end_ns = fake::monotonicNowNs();
    msg.scan_start_ns = msg.scan_end_ns - 2'000'000LL;
    const auto frame  = gazebo_sim_link::encodeFrame({0, 42, msg.scan_end_ns}, msg);
    ASSERT_TRUE(pub.publishUntil(frame, [&] {
        std::lock_guard<std::mutex> lock(mtx);
        return !scans.empty();
    }));

    driver->stopScanning();
    driver->disconnect();

    std::lock_guard<std::mutex> lock(mtx);
    EXPECT_NE(cb_tid, caller_tid);
    ASSERT_FALSE(scans.empty());
    EXPECT_FLOAT_EQ(scans.front().angles_rad[0], 0.5f);  // upside_down negated -0.5f -> +0.5f
    EXPECT_NE(logs.text().find("[LiDAR-Gazebo]"), std::string::npos);
}

#ifdef GAZEBO_SIM_HAS_CAMERA_SOURCES
/// A simulator's camera catalog and controls on an ephemeral REP socket, answered on its own thread until stop(): the
/// catalog holds camera 4 streaming at `frame_endpoint`; a set is read back by the next get.
class FakeCameraServer
{
public:
    explicit FakeCameraServer(const std::string &frame_endpoint) : socket_(context_, zmq::socket_type::rep)
    {
        socket_.set(zmq::sockopt::linger, 0);
        socket_.bind("tcp://127.0.0.1:*");
        endpoint_ = fake::boundEndpoint(socket_);
        thread_   = std::thread([this, frame_endpoint] { serve(frame_endpoint); });
    }
    ~FakeCameraServer() { stop(); }

    const std::string &endpoint() const { return endpoint_; }

    /// The simulator goes away: no request is answered from now on.
    void stop()
    {
        if (!thread_.joinable()) return;
        stop_ = true;
        thread_.join();
        socket_.close();
    }

private:
    void serve(const std::string &frame_endpoint)
    {
        namespace gzl = gazebo_sim_link;
        std::map<uint32_t, int32_t> controls;
        while (!stop_)
        {
            zmq::pollitem_t item{socket_.handle(), 0, ZMQ_POLLIN, 0};
            if (zmq::poll(&item, 1, std::chrono::milliseconds(20)) == 0) continue;
            zmq::message_t request;
            if (!socket_.recv(request, zmq::recv_flags::dontwait)) continue;
            std::string        why;
            const auto         asked = gzl::decodeCameraReq(request.data<uint8_t>(), request.size(), why);
            gzl::CameraRepMsg reply;
            if (asked)
            {
                reply.op = asked->payload.op;
                reply.ok = true;
                if (asked->payload.op == gzl::CameraOp::Catalog)
                    reply.cameras = {{4, 1, 1920, 1080, gzl::kFourccMjpg, 30.0, frame_endpoint}};
                if (asked->payload.op == gzl::CameraOp::Set) controls[asked->payload.cid] = asked->payload.value;
                reply.value = controls[asked->payload.cid];
            }
            else
                reply.text = why;
            const auto out = gzl::encodeFrame({}, reply);
            socket_.send(zmq::buffer(out), zmq::send_flags::none);
        }
    }

    zmq::context_t    context_{1};
    zmq::socket_t     socket_;
    std::string       endpoint_;
    std::atomic<bool> stop_{false};
    std::thread       thread_;
};

std::chrono::milliseconds msSince(std::chrono::steady_clock::time_point start)
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
}

TEST(GazeboCamera, AStalledStreamFailsTheReadInItsBoundAndTheControlsAskNothingOnceUnanswered)
{
    using Clock = std::chrono::steady_clock;
    using namespace std::chrono_literals;
    fake::LogCapture logs;
    auto             frames = std::make_unique<fake::FakeStatePublisher>();
    FakeCameraServer server(frames->endpoint());
    const gz::GazeboCameraTimes times;
    gz::GazeboCameraCapture     capture(server.endpoint(), times);
    agent_drive::camera::CaptureRequest request;
    request.device_id = 4;
    ASSERT_TRUE(capture.open(request));
    EXPECT_EQ(capture.negotiatedWidth(), 1920);
    EXPECT_DOUBLE_EQ(capture.negotiatedFps(), 30.0);

    // The simulator publishes a frame every 20 ms while `streaming`, each sequence number 5 past the one before.
    gazebo_sim_link::CameraFrameMsg sent;
    sent.width_px  = 1920;
    sent.height_px = 1080;
    sent.jpeg      = {0xFF, 0xD8, 0x01, 0x02, 0x03, 0xFF, 0xD9};
    std::atomic<bool> streaming{true};
    std::atomic<bool> quit{false};
    std::thread       publisher([&] {
        uint32_t seq = 0;
        while (!quit)
        {
            if (streaming) frames->publish(gazebo_sim_link::encodeFrame({1, seq += 5, fake::monotonicNowNs()}, sent));
            std::this_thread::sleep_for(20ms);
        }
    });
    cv::Mat frame;
    bool    got = false;
    for (int read = 0; read < 40 && !got; ++read) got = capture.read(frame);  // the subscription joins first
    ASSERT_TRUE(got);
    EXPECT_EQ(std::vector<uint8_t>(frame.data, frame.data + frame.total()), sent.jpeg);
    ASSERT_TRUE(capture.read(frame));
    EXPECT_GE(capture.seqGaps(), 4u) << "the frames' sequence numbers jump by 5";

    streaming = false;
    bool              stalled_read = true;
    Clock::time_point started;
    for (int read = 0; read < 5 && stalled_read; ++read)   // the newest frame already queued is read first
    {
        started      = Clock::now();
        stalled_read = capture.read(frame);
    }
    EXPECT_FALSE(stalled_read) << "a stream with no frame must fail the read: the camera goes offline";
    EXPECT_LT(msSince(started).count(), 400) << "the read bound is " << times.read.count() << " ms";
    streaming = true;
    got       = false;
    for (int read = 0; read < 20 && !got; ++read) got = capture.read(frame);
    EXPECT_TRUE(got) << "the stream resumes on the same subscription";

    gz::GazeboCameraControls controls(server.endpoint(), 4, times);
    EXPECT_EQ(controls.set(V4L2_CID_EXPOSURE_ABSOLUTE, 15), "");
    int value = 0;
    EXPECT_TRUE(controls.get(V4L2_CID_EXPOSURE_ABSOLUTE, value));
    EXPECT_EQ(value, 15);

    quit = true;
    publisher.join();
    server.stop();
    frames.reset();
    started = Clock::now();
    EXPECT_FALSE(controls.get(V4L2_CID_EXPOSURE_ABSOLUTE, value));
    EXPECT_LT(msSince(started).count(), 300) << "the control bound is " << times.control.count() << " ms";
    EXPECT_TRUE(controls.dead());
    EXPECT_NE(logs.text().find("[Camera-Gazebo] camera_source gazebo: camera 4 controls stop asking: simulator camera "
                               "controls no answer from " + server.endpoint() + " in 100 ms (bound 100 ms)"),
              std::string::npos) << logs.text();
    started = Clock::now();
    EXPECT_NE(controls.set(V4L2_CID_EXPOSURE_ABSOLUTE, 20), "");
    EXPECT_LT(msSince(started).count(), 20) << "a dead control port asks nothing more";

    std::string why;
    started = Clock::now();
    EXPECT_TRUE(gz::makeGazeboCameraSource(server.endpoint(), times).controls(4, "", why)) << why;
    EXPECT_LT(msSince(started).count(), 20) << "opening the control port asks the simulator nothing";
    started = Clock::now();
    capture.close();
    EXPECT_LT(msSince(started).count(), 50) << "a close with the simulator gone never waits for it";
    started = Clock::now();
    EXPECT_FALSE(capture.open(request));
    EXPECT_LT(msSince(started).count(), 400) << "the catalog bound is " << times.catalog.count() << " ms";
}

std::size_t occurrences(const std::string &text, const std::string &needle)
{
    std::size_t found = 0;
    for (std::size_t at = text.find(needle); at != std::string::npos; at = text.find(needle, at + 1)) ++found;
    return found;
}

// A simulator restarted within one read starts its sequence again: no frame counts as lost. A frame that took longer
// than a stall from render to read is dropped, not handed on as fresh; each change of the stream (stale, fresh again,
// stalled, sending again) is said once.
TEST(GazeboCamera, ARestartedSequenceLosesNoFrameAStaleFrameIsDroppedAndEachStreamChangeIsSaidOnce)
{
    using namespace std::chrono_literals;
    fake::LogCapture         logs;
    fake::FakeStatePublisher frames;
    FakeCameraServer         server(frames.endpoint());
    gz::GazeboCameraCapture  capture(server.endpoint());
    agent_drive::camera::CaptureRequest request;
    request.device_id = 4;
    ASSERT_TRUE(capture.open(request));

    gazebo_sim_link::CameraFrameMsg sent;
    sent.width_px  = 1920;
    sent.height_px = 1080;
    sent.jpeg      = {0xFF, 0xD8, 0x01, 0xFF, 0xD9};
    std::atomic<uint32_t> next_seq{1000};
    std::atomic<int64_t>  stamp_age_ns{0};
    std::atomic<bool>     streaming{true};
    std::atomic<bool>     quit{false};
    std::thread           publisher([&] {
        while (!quit)
        {
            if (streaming)
                frames.publish(gazebo_sim_link::encodeFrame(
                    {1, next_seq++, fake::monotonicNowNs() - stamp_age_ns.load()}, sent));
            std::this_thread::sleep_for(20ms);
        }
    });
    cv::Mat    frame;
    const auto readsAFrame = [&](int tries) {
        for (int read = 0; read < tries; ++read)
            if (capture.read(frame)) return true;
        return false;
    };
    ASSERT_TRUE(readsAFrame(40));
    next_seq = 5;   // the simulator restarted within one read
    ASSERT_TRUE(readsAFrame(10));
    ASSERT_TRUE(readsAFrame(10));
    EXPECT_LT(capture.seqGaps(), 1000u) << "a sequence that went back counted as lost frames";
    EXPECT_NE(logs.text().find("sequence restarted at"), std::string::npos) << logs.text();

    stamp_age_ns = 1'000'000'000LL;   // every frame now waited 1 s between render and read
    EXPECT_FALSE(readsAFrame(4)) << "a frame older than a stall was handed on";
    EXPECT_GT(capture.staleDropped(), 0u);
    stamp_age_ns = 0;
    EXPECT_TRUE(readsAFrame(10));
    EXPECT_EQ(occurrences(logs.text(), "dropping frames older than 250 ms from render to read"), 1u) << logs.text();
    EXPECT_EQ(occurrences(logs.text(), "frames are fresh again after"), 1u) << logs.text();

    streaming = false;
    capture.read(frame);   // the newest frame already queued
    EXPECT_FALSE(capture.read(frame));
    EXPECT_FALSE(capture.read(frame));
    EXPECT_EQ(occurrences(logs.text(), "no frame from " + frames.endpoint() + " in 250 ms"), 1u) << logs.text();
    streaming = true;
    EXPECT_TRUE(readsAFrame(10));
    EXPECT_EQ(occurrences(logs.text(), "sends frames again"), 1u) << logs.text();
    quit = true;
    publisher.join();
}
#endif  // GAZEBO_SIM_HAS_CAMERA_SOURCES

}  // namespace
