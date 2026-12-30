#include "pi_common/control_input.h"
#include "pi_common/control_safety.h"
#include "pi_common/imu_feed.h"
#include "pi_common/joint_map.h"
#include "pi_common/loop_scheduler.h"
#include "pi_common/monitor_publisher.h"
#include "pi_common/observation_history.h"
#include "pi_common/policy_backend.h"
#include "pi_common/policy_worker.h"
#include "pi_common/reset_trajectory.h"
#include "pi_common/sys_utils.h"
#include "pi_common/udp_transport.h"
#include "pi_locomotion_controller.h"
#include "pi_locomotion_policy.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{

int g_failures = 0;

#define CHECK(cond, msg)                                                         \
    do                                                                           \
    {                                                                            \
        if (!(cond))                                                             \
        {                                                                        \
            std::fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, msg); \
            ++g_failures;                                                        \
        }                                                                        \
    } while (0)

void testJointMapConfig()
{
    std::string err;
    const std::string cfgPath = "apps/locomotion/config/pi_locomotion.json";
    auto jm = pi_common::JointMapConfig::loadFromConfig(cfgPath);
    CHECK(jm.numJoints == 12, "JointMapConfig numJoints == 12");
    CHECK(jm.validateMotorCount(12, &err), "validateMotorCount(12) passes");
    CHECK(!jm.validateMotorCount(10, &err), "validateMotorCount(10) rejects");

    bool threwOnMissing = false;
    try { (void)pi_common::JointMapConfig::loadFromConfig("/nonexistent/config.json"); }
    catch (const std::exception&) { threwOnMissing = true; }
    CHECK(threwOnMissing, "JointMapConfig throws on missing file");

    for (int i = 0; i < jm.numJoints; ++i)
    {
        const double qRbt = -0.3 + 0.07 * i;
        const double qMtr = jm.robotToMotorPos(i, qRbt);
        CHECK(std::abs(jm.motorToRobotPos(i, qMtr) - qRbt) < 1e-12, "motorToRobotPos roundtrip");
        CHECK(std::abs(jm.motorToRobotVel(i, 1.5) - 1.5 * jm.motorDirection[static_cast<size_t>(i)]) < 1e-12,
              "motorToRobotVel direction");
    }
}

void testControlInputParsers()
{
    using namespace pi_common;

    const double curVel[3] = {0.1, -0.1, 0.2};
    CHECK(parseKeyboardKey('9', false, curVel).action == ControlAction::EnableReal, "key '9' -> EnableReal");
    CHECK(parseKeyboardKey('0', false, curVel).action == ControlAction::DisableReal, "key '0' -> DisableReal");
    CHECK(parseKeyboardKey('p', false, curVel).action == ControlAction::Reset, "key 'p' -> Reset");
    CHECK(parseKeyboardKey('R', false, curVel).action == ControlAction::ToggleRun, "key 'R' -> ToggleRun");
    CHECK(parseKeyboardKey(' ', true, curVel).action == ControlAction::EmergencyStop, "key ' ' -> E-stop");

    CHECK(parseKeyboardKey('w', false, curVel).action == ControlAction::None, "key 'w' ignored when not running");
    auto evW = parseKeyboardKey('w', true, curVel);
    CHECK(evW.action == ControlAction::SetVelocity && std::abs(evW.vx - 0.2) < 1e-9, "key 'w' increments vx");
    auto evX = parseKeyboardKey('x', true, curVel);
    CHECK(evX.action == ControlAction::SetVelocity && evX.vx == 0.0 && evX.vy == 0.0 && evX.dyaw == 0.0,
          "key 'x' zeroes cmd_vel");

    std::string unknown;
    CHECK(parseTextCommand("  ENABLE \n", &unknown).action == ControlAction::EnableReal, "cmd enable");
    CHECK(parseTextCommand("dry_run", &unknown).action == ControlAction::DisableReal, "cmd dry_run");
    CHECK(parseTextCommand("reset", &unknown).action == ControlAction::Reset, "cmd reset");
    CHECK(parseTextCommand("run", &unknown).action == ControlAction::Run, "cmd run");
    CHECK(parseTextCommand("standby", &unknown).action == ControlAction::Standby, "cmd standby");
    CHECK(parseTextCommand("toggle", &unknown).action == ControlAction::ToggleRun, "cmd toggle");
    CHECK(parseTextCommand("stop", &unknown).action == ControlAction::Quit, "cmd stop");

    auto evVel = parseTextCommand("vel 0.25 -0.1 0.3", &unknown);
    CHECK(evVel.action == ControlAction::SetVelocity &&
              std::abs(evVel.vx - 0.25) < 1e-9 &&
              std::abs(evVel.vy - (-0.1)) < 1e-9 &&
              std::abs(evVel.dyaw - 0.3) < 1e-9,
          "cmd vel parsing");

    auto evBad = parseTextCommand("bogus_cmd", &unknown);
    CHECK(evBad.action == ControlAction::None && unknown == "bogus_cmd", "unknown cmd captured");
}

void testImuFeedAndUdpLoopback()
{
    pi_common::ImuFeed feed;
    hightorque_hw::ImuSample sample;
    sample.valid = true;
    const double s = std::sqrt(0.5);
    sample.qw = s; sample.qx = 0.0; sample.qy = s; sample.qz = 0.0;
    sample.gxRadS = 0.1; sample.gyRadS = -0.2; sample.gzRadS = 0.3;

    CHECK(feed.ingestSample(sample), "ImuFeed ingest valid sample");
    pi_common::ImuSnapshot snap;
    CHECK(feed.getLatest(snap) && snap.received, "ImuFeed getLatest received");
    CHECK(std::abs(snap.projGx - 1.0) < 1e-6 &&
              std::abs(snap.projGy) < 1e-6 &&
              std::abs(snap.projGz) < 1e-6,
          "ImuFeed projected gravity +90 deg pitch");

    hightorque_hw::ImuSample bad = sample;
    bad.gxRadS = NAN;
    CHECK(!feed.ingestSample(bad), "ImuFeed rejects NaN sample");

    constexpr uint16_t kTestPort = 29872;
    std::atomic<bool> quit{false};
    std::string err;
    CHECK(feed.start(kTestPort, &quit, &err), ("ImuFeed UDP start failed: " + err).c_str());

    pi_common::UdpSender sender;
    CHECK(sender.init("127.0.0.1", kTestPort), "UdpSender init for IMU loopback");
    pi_common::ImuUdpPacket pkt;
    pkt.qw = 1.0; pkt.gxRadS = 0.42;
    sender.sendBytes(&pkt, sizeof(pkt));

    bool gotUdp = false;
    for (int i = 0; i < 40; ++i)
    {
        if (feed.getLatest(snap) && std::abs(snap.gxRadS - 0.42) < 1e-6)
        {
            gotUdp = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    CHECK(gotUdp, "ImuFeed received binary ImuUdpPacket over UDP");
    feed.stop();

    // Verify ensureBaseRunning detects an already-running pi_base via ping/pong
    constexpr uint16_t kTestBusPort = 29873;
    pi_common::UdpReceiver mockBase;
    CHECK(mockBase.bind(kTestBusPort, "127.0.0.1"), "mockBase bind");
    std::atomic<bool> stopMock{false};
    std::thread mockThread([&]() {
        char buf[64];
        struct sockaddr_in peer{};
        while (!stopMock.load())
        {
            const ssize_t n = mockBase.recvFrom(buf, sizeof(buf) - 1, 20, &peer);
            if (n > 0)
            {
                buf[n] = '\0';
                if (std::string(buf).find("ping") == 0) mockBase.replyTo(peer, "ok:pong");
            }
        }
    });
    CHECK(pi_common::ensureBaseRunning("apps/locomotion/config/pi_locomotion.json", "", kTestBusPort, &err, 500),
          "ensureBaseRunning succeeds when pi_base answers ping");
    stopMock.store(true);
    mockThread.join();
    mockBase.close();
}

void testResetTrajectoryAndHistory()
{
    pi_common::JointResetTrajectory traj;
    traj.configure(3, 2.0);
    const auto plan = traj.start(10.0, {0.0, 1.0, -0.2}, {0.0, 0.0, 0.2}, 2.0, 0.5);
    CHECK(plan.maxDeltaIdx == 1 && std::abs(plan.durationSec - 3.0) < 1e-9, "speed-limited duration == 3.0s");
    const auto mid = traj.evaluate(11.5);
    CHECK(!mid.completed && !mid.nonFiniteError && std::abs(mid.targetPos[1] - 0.5) < 1e-9,
          "smoothstep midpoint");
    const auto end = traj.evaluate(13.0);
    CHECK(end.completed && std::abs(end.targetPos[2] - 0.2) < 1e-9, "reaches target");

    // Observation history packing
    std::deque<Eigen::VectorXd> hist;
    bool init = false;
    Eigen::VectorXd f1(4); f1 << 1, 2, 10, 20;
    Eigen::VectorXd f2(4); f2 << 3, 4, 30, 40;
    pi_common::pushHistory(hist, f1, 2, init, true);
    pi_common::pushHistory(hist, f2, 2, init, true);
    std::vector<float> packed;
    pi_common::packObservationHistory(hist, {2, 2}, true, packed);
    CHECK(packed.size() == 8 && packed[0] == 1.f && packed[2] == 3.f && packed[4] == 10.f && packed[6] == 30.f,
          "term-major observation packing");
}

void testControlSafetyAndLoopScheduler()
{
    int worstIdx = -1;
    double worstDiff = 0.0;
    CHECK(pi_common::nearPose({0.0, 0.1, -0.2}, {0.0, 0.15, -0.1}, 0.35, &worstIdx, &worstDiff),
          "nearPose accepts valid pose");
    CHECK(!pi_common::nearPose({0.0, 0.6, 0.0}, {0.0, 0.0, 0.0}, 0.35, &worstIdx, &worstDiff),
          "nearPose rejects large diff");
    CHECK(worstIdx == 1 && std::abs(worstDiff - 0.6) < 1e-9, "nearPose reports worst joint");

    std::string err;
    CHECK(pi_common::validateUniqueIndices({2, 0, 1}, 3, &err), "valid permutation");
    CHECK(!pi_common::validateUniqueIndices({2, 0, 2}, 3, &err), "rejects duplicates");

    struct FakeClock
    {
        using duration = std::chrono::milliseconds;
        using time_point = std::chrono::time_point<FakeClock, duration>;
        static time_point now() { return time_point(duration(0)); }
    };
    pi_common::LoopScheduler<FakeClock> sched(
        std::chrono::milliseconds(20), FakeClock::time_point(std::chrono::milliseconds(100)));
    CHECK(sched.advance(FakeClock::time_point(std::chrono::milliseconds(105))).time_since_epoch().count() == 120,
          "LoopScheduler normal tick");
    CHECK(sched.advance(FakeClock::time_point(std::chrono::milliseconds(175))).time_since_epoch().count() == 180,
          "LoopScheduler skips missed periods");
}

void testPolicyWorkerMailboxAndWatchdog()
{
    using Worker = pi_common::PolicyWorker<int, int>;
    std::atomic<int> resetCalls{0};
    std::atomic<int> stepDelayMs{0};
    std::atomic<bool> failStep{false};

    Worker worker(
        [&](const int& obs, const Worker::Velocity& vel) -> int {
            const int delay = stepDelayMs.load();
            if (delay > 0) std::this_thread::sleep_for(std::chrono::milliseconds(delay));
            if (failStep.load()) throw std::runtime_error("injected failure");
            return obs * 10 + static_cast<int>(vel[0]);
        },
        [&]() { resetCalls.fetch_add(1); },
        std::chrono::milliseconds(10));

    worker.begin(false);
    worker.submit(7, {3.0, 0.0, 0.0});
    bool got73 = false;
    for (int i = 0; i < 40; ++i)
    {
        if (auto res = worker.latest()) { if (res->target == 73) { got73 = true; break; } }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    CHECK(got73 && resetCalls.load() == 1, "PolicyWorker normal async target");

    worker.pause();
    CHECK(!worker.latest().has_value(), "PolicyWorker empty after pause");

    worker.begin(false);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    bool caughtTimeout = false;
    try { (void)worker.latest(); } catch (const pi_common::PolicyTimeout&) { caughtTimeout = true; }
    CHECK(caughtTimeout, "PolicyWorker 3-period watchdog throws PolicyTimeout");
    worker.pause();

    stepDelayMs.store(20);
    worker.begin(true);
    worker.submit(1, {0.0, 0.0, 0.0});
    bool caughtDeadline = false;
    for (int i = 0; i < 30; ++i)
    {
        try { (void)worker.latest(); } catch (const std::runtime_error&) { caughtDeadline = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
    }
    CHECK(caughtDeadline, "PolicyWorker strict mode catches over-period inference");
    stepDelayMs.store(0);
    worker.pause();

    failStep.store(true);
    worker.begin(false);
    worker.submit(2, {0.0, 0.0, 0.0});
    bool caughtErr = false;
    for (int i = 0; i < 20; ++i)
    {
        try { (void)worker.latest(); } catch (const std::runtime_error&) { caughtErr = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    CHECK(caughtErr, "PolicyWorker propagates exceptions");
    worker.pause();
}

void testCheckPolicyEndToEnd()
{
    class MockBackend final : public pi_common::PolicyBackend
    {
    public:
        bool load(const std::string&, int obsDim, int actDim, std::string*) override
        {
            return obsDim == 235 && actDim == 12;
        }
        bool infer(const float*, int obsSize, float* rawOut, int actSize) override
        {
            if (obsSize != 235 || actSize != 12) return false;
            for (int i = 0; i < actSize; ++i) rawOut[i] = 0.2f;
            return true;
        }
        void release() override {}
        const char* backendName() const override { return "Mock"; }
    };

    pi_locomotion::Options opts;
    opts.mode = pi_locomotion::Mode::CheckPolicy;
    opts.configFile = "apps/locomotion/config/pi_locomotion.json";
    CHECK(pi_locomotion::runController(opts, std::make_unique<MockBackend>()) == 0,
          "runController(CheckPolicy) succeeds with MockBackend");
}

} // namespace

int main()
{
    testJointMapConfig();
    testControlInputParsers();
    testImuFeedAndUdpLoopback();
    testResetTrajectoryAndHistory();
    testControlSafetyAndLoopScheduler();
    testPolicyWorkerMailboxAndWatchdog();
    testCheckPolicyEndToEnd();

    if (g_failures == 0)
    {
        std::printf("ALL RUNTIME COMPONENT TESTS PASSED!\n");
        return 0;
    }
    std::fprintf(stderr, "%d runtime test(s) FAILED!\n", g_failures);
    return 1;
}
