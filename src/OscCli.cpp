#include "OnlyKinect.h"
#include "VrchatOsc.h"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

volatile std::sig_atomic_t gStopRequested = 0;

void OnSignal(int) { gStopRequested = 1; }

void OnKinectLog(int level, const char* message, void* user) {
    (void)level;
    (void)user;
    if (message) std::cerr << "[kinect] " << message << '\n';
}

struct Options {
    std::string target;
    uint16_t port = 9000;
    bool print = false;
    bool once = false;
    bool help = false;
    vrchat_osc::MapperOptions mapper;
};

void PrintUsage(std::ostream& out) {
    out <<
        "oscok " << okLibrary_GetVersion() << " - send OnlyKinect skeleton data to VRChat as OSC Trackers\n\n"
        "Usage:\n"
        "  oscok --target <quest-ip> [options]\n"
        "  oscok --print [options]\n\n"
        "Options:\n"
        "  --target <ip|host>       Quest running VRChat (required to send)\n"
        "  --port <n>               UDP port (default 9000)\n"
        "  --trackers <list>        hip, left_foot, right_foot, left_knee, right_knee, chest,\n"
        "                           left_elbow, right_elbow; groups: all, feet, knees, elbows\n"
        "                           (default hip,feet; head alignment is always included)\n"
        "  --yaw <degrees>          Constant sender yaw (default 180)\n"
        "  --scale <factor>         Position scale (default 1.0)\n"
        "  --min-confidence <0..1>  Minimum joint confidence (default 0.05)\n"
        "  --print                  Print a tab-separated header and one row per frame\n"
        "  --once                   Exit after the first emitted frame\n"
        "  -h, --help               Show this help\n";
}

bool ParseLong(const std::string& text, long minimum, long maximum, long& out) {
    if (text.empty()) return false;
    errno = 0;
    char* end = nullptr;
    const long value = std::strtol(text.c_str(), &end, 10);
    if (errno != 0 || end != text.c_str() + text.size() || value < minimum || value > maximum) return false;
    out = value;
    return true;
}

bool ParseFloat(const std::string& text, float& out) {
    if (text.empty()) return false;
    errno = 0;
    char* end = nullptr;
    const double value = std::strtod(text.c_str(), &end);
    if (errno != 0 || end != text.c_str() + text.size() || !std::isfinite(value)) return false;
    out = static_cast<float>(value);
    return true;
}

bool ParseOptions(int argc, char** argv, Options& options, std::string& error) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto value = [&]() -> const char* {
            if (i + 1 >= argc) return nullptr;
            return argv[++i];
        };
        if (arg == "-h" || arg == "--help") {
            options.help = true;
        } else if (arg == "--print") {
            options.print = true;
        } else if (arg == "--once") {
            options.once = true;
        } else if (arg == "--target") {
            const char* text = value();
            if (!text || !*text) {
                error = "--target requires a host name or IP address";
                return false;
            }
            options.target = text;
        } else if (arg == "--port") {
            const char* text = value();
            long port = 0;
            if (!text || !ParseLong(text, 1, 65535, port)) {
                error = "--port must be an integer from 1 to 65535";
                return false;
            }
            options.port = static_cast<uint16_t>(port);
        } else if (arg == "--trackers") {
            const char* text = value();
            if (!text || !vrchat_osc::ParseRoles(text, options.mapper.rolesMask, error)) {
                if (error.empty()) error = "--trackers requires a value";
                return false;
            }
        } else if (arg == "--yaw") {
            const char* text = value();
            if (!text || !ParseFloat(text, options.mapper.yawDegrees)) {
                error = "--yaw must be a finite number";
                return false;
            }
        } else if (arg == "--scale") {
            const char* text = value();
            if (!text || !ParseFloat(text, options.mapper.scale) || !(options.mapper.scale > 0.0f)) {
                error = "--scale must be a positive number";
                return false;
            }
        } else if (arg == "--min-confidence") {
            const char* text = value();
            if (!text || !ParseFloat(text, options.mapper.minConfidence) ||
                options.mapper.minConfidence < 0.0f || options.mapper.minConfidence > 1.0f) {
                error = "--min-confidence must be a number from 0 to 1";
                return false;
            }
        } else {
            error = "unknown option '" + arg + "'";
            return false;
        }
    }
    if (!options.help && options.target.empty() && !options.print) {
        error = "--target is required unless --print is used";
        return false;
    }
    return true;
}

const OkSkeleton* NearestSkeleton(const OkSkeleton* skeletons, int count) {
    const OkSkeleton* best = nullptr;
    float bestDistance = std::numeric_limits<float>::infinity();
    for (int i = 0; i < count; ++i) {
        const OkJoint& spine = skeletons[i].joints[OK_JOINT_SPINE_BASE];
        const float distance = std::isfinite(spine.x) && std::isfinite(spine.z) ? std::sqrt(spine.x * spine.x + spine.z * spine.z)
                                                                               : std::numeric_limits<float>::infinity();
        if (distance < bestDistance) {
            bestDistance = distance;
            best = &skeletons[i];
        }
    }
    if (!best && count > 0) best = &skeletons[0];
    return best;
}

} // namespace

int main(int argc, char** argv) {
    Options options;
    std::string error;
    if (!ParseOptions(argc, argv, options, error)) {
        std::cerr << "error: " << error << "\nTry --help.\n";
        return 2;
    }
    if (options.help) {
        PrintUsage(std::cout);
        return 0;
    }

    std::signal(SIGINT, OnSignal);
    std::signal(SIGTERM, OnSignal);
    okLibrary_SetLogCallback(OnKinectLog, nullptr);

    std::streambuf* const tableBuffer = options.print ? std::cout.rdbuf() : nullptr;
    if (options.print) std::cout.rdbuf(std::cerr.rdbuf());
    auto writeTableLine = [&](const std::string& line) {
        if (!tableBuffer) return;
        std::ostream table(tableBuffer);
        table << line << '\n';
        table.flush();
    };

    if (okLibrary_GetCapabilities() == 0) {
        std::cerr << "error: this OnlyKinect library has no Kinect backend\n";
        return 1;
    }
    writeTableLine(vrchat_osc::TabularHeader(options.mapper.rolesMask));
    std::cerr << "OnlyKinect " << okLibrary_GetVersion() << " OSC Trackers -> "
              << (options.target.empty() ? std::string("print only") : options.target + ":" + std::to_string(options.port)) << '\n';
    std::cerr << "roles: " << vrchat_osc::DescribeRoles(options.mapper.rolesMask)
              << "  yaw: " << options.mapper.yawDegrees << " deg  scale: " << options.mapper.scale
              << "  min-confidence: " << options.mapper.minConfidence << '\n';

    vrchat_osc::UdpSender sender;
    if (!options.target.empty() && !sender.Open(options.target, options.port, error)) {
        std::cerr << "error: " << error << '\n';
        return 1;
    }

    OkDeviceList* devices = nullptr;
    OkStream* stream = nullptr;
    OkTracker* tracker = nullptr;
    auto cleanup = [&]() {
        if (tracker) {
            okTracker_Stop(tracker);
            okTracker_Destroy(tracker);
            tracker = nullptr;
        }
        if (stream) {
            okStream_Destroy(stream);
            stream = nullptr;
        }
        if (devices) {
            okDeviceList_Destroy(devices);
            devices = nullptr;
        }
    };
    auto fail = [&](const std::string& message, int code) {
        std::cerr << "error: " << message << '\n';
        cleanup();
        return code;
    };

    if (okDeviceList_Create(&devices) != OK_SUCCESS) return fail("could not create the Kinect device list", 1);
    const int detected = okDeviceList_Detect(devices);
    if (detected <= 0) {
        const char* detail = okLibrary_GetLastError();
        return fail(detected == 0 ? "no Kinect found" : std::string("Kinect detection failed: ") + (detail ? detail : ""), 1);
    }
    OkDevice* device = okDeviceList_GetDevice(devices, 0);
    if (!device) return fail("could not access the Kinect", 1);

    OkDeviceInfo info{};
    okDevice_GetInfo(device, &info);
    std::cerr << "sensor: " << (info.sensor == OK_SENSOR_KINECT_V2 ? "Kinect V2" : "Kinect V1") << "  serial: " << info.serial << '\n';
    if (okStream_CreateForDevice(device, &stream) != OK_SUCCESS) return fail(std::string("could not create stream: ") + okLibrary_GetLastError(), 1);

    OkTrackerConfig config;
    okTracker_GetDefaultConfig(&config);
    config.frameRate = 30;
    config.estimateSkeletons = 1;
    config.handStates = 0;
    config.maxSkeletons = 1;
    if (okTracker_Create(stream, &config, &tracker) != OK_SUCCESS) return fail(std::string("could not create tracker: ") + okLibrary_GetLastError(), 1);
    if (okTracker_Start(tracker) != OK_SUCCESS) return fail(std::string("could not start tracking: ") + okLibrary_GetLastError(), 1);
    std::cerr << "Tracking started. Press Ctrl+C to stop.\n";

    bool reportedNoPerson = false;
    int announcedPerson = -1;
    bool emittedAny = false;
    bool kinectStreamFailed = false;
    uint64_t lastFrame = 0;
    uint64_t selectedFrames = 0;
    uint64_t messagesEmitted = 0;
    uint64_t messagesSent = 0;
    uint64_t sendErrors = 0;
    std::chrono::steady_clock::time_point lastErrorLog{};
    const auto started = std::chrono::steady_clock::now();
    auto lastStatus = started;
    std::vector<OkSkeleton> skeletons(64);

    while (!gStopRequested) {
        if (!okTracker_WaitForFrame(tracker, lastFrame, 100)) {
            if (!okTracker_IsRunning(tracker)) {
                if (!gStopRequested) {
                    std::cerr << "error: Kinect stream stopped unexpectedly\n";
                    kinectStreamFailed = true;
                }
                break;
            }
            continue;
        }
        OkFrame* frame = nullptr;
        if (okTracker_AcquireFrame(tracker, &frame) != OK_SUCCESS || !frame) continue;
        lastFrame = okFrame_GetNumber(frame);
        int count = okFrame_GetSkeletons(frame, skeletons.data(), static_cast<int>(skeletons.size()));
        if (count < 0) count = 0;
        if (count > static_cast<int>(skeletons.size())) count = static_cast<int>(skeletons.size());
        const OkSkeleton* chosen = NearestSkeleton(skeletons.data(), count);

        if (!chosen) {
            if (!reportedNoPerson) {
                if (options.print) {
                    writeTableLine(vrchat_osc::FormatNoPersonRow(lastFrame, options.mapper.rolesMask));
                } else {
                    std::cerr << "[tracker] waiting for a person to be tracked with a skeleton in front of the Kinect...\n";
                }
                reportedNoPerson = true;
            }
            announcedPerson = -1;
            okFrame_Release(frame);
            continue;
        }
        reportedNoPerson = false;
        if (announcedPerson != chosen->personId) {
            announcedPerson = chosen->personId;
            if (!options.print) std::cerr << "[tracker] selected person #" << announcedPerson << '\n';
        }

        const std::vector<vrchat_osc::TrackerPose> poses = vrchat_osc::MapSkeleton(*chosen, options.mapper);
        if (options.print) {
            writeTableLine(vrchat_osc::FormatTrackedRow(lastFrame, chosen->personId, poses, options.mapper.rolesMask));
        }
        const std::vector<vrchat_osc::OscMessage> messages = vrchat_osc::BuildMessages(poses);
        if (!messages.empty()) {
            ++selectedFrames;
            emittedAny = true;
            for (const vrchat_osc::OscMessage& message : messages) {
                ++messagesEmitted;
                if (sender.IsOpen()) {
                    const std::vector<uint8_t> packet = vrchat_osc::EncodeOscMessage(message);
                    std::string sendError;
                    if (packet.empty() || !sender.Send(packet.data(), packet.size(), sendError)) {
                        ++sendErrors;
                        const auto now = std::chrono::steady_clock::now();
                        if (now - lastErrorLog >= std::chrono::seconds(1)) {
                            lastErrorLog = now;
                            std::cerr << "warning: " << (sendError.empty() ? "could not encode OSC message" : sendError) << '\n';
                        }
                    } else {
                        ++messagesSent;
                    }
                }
            }
        }
        okFrame_Release(frame);

        if (options.once && emittedAny) break;
        const auto now = std::chrono::steady_clock::now();
        if (now - lastStatus >= std::chrono::seconds(2)) {
            lastStatus = now;
            const double seconds = std::chrono::duration<double>(now - started).count();
            std::cerr << "[status] frames=" << selectedFrames << " emitted=" << messagesEmitted << " sent=" << messagesSent
                      << " errors=" << sendErrors << " elapsed=" << std::fixed << std::setprecision(1) << seconds << "s\n";
        }
    }

    cleanup();
    std::cerr << "Stopped. OSC messages emitted: " << messagesEmitted << ", UDP datagrams sent: " << messagesSent
              << ", send errors: " << sendErrors << '\n';
    if (kinectStreamFailed) return 1;
    if (options.once && !emittedAny && !gStopRequested) {
        std::cerr << "error: tracking stopped before any OSC message could be emitted\n";
        return 1;
    }
    return 0;
}
