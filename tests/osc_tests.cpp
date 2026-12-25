#include "VrchatOsc.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#endif

using namespace vrchat_osc;

namespace {

int gFailures = 0;
int gChecks = 0;
const char* gTest = "";

#define CHECK(condition) do { ++gChecks; if (!(condition)) { ++gFailures; std::cerr << "FAIL [" << gTest << "] " << __FILE__ << ':' << __LINE__ << ": " #condition << '\n'; } } while (0)

bool Near(float a, float b, float tolerance = 0.01f) { return std::fabs(a - b) <= tolerance; }
bool Near(Vec3 a, Vec3 b, float tolerance = 0.001f) {
    return Near(a.x, b.x, tolerance) && Near(a.y, b.y, tolerance) && Near(a.z, b.z, tolerance);
}
bool NearAngle(float a, float b, float tolerance = 0.05f) {
    return std::fabs(std::fmod(a - b + 540.0f, 360.0f) - 180.0f) <= tolerance;
}

uint32_t Bit(TrackerRole role) { return 1u << static_cast<unsigned>(role); }

std::vector<std::string> SplitTabs(const std::string& line) {
    std::vector<std::string> cells;
    std::size_t start = 0;
    while (true) {
        const std::size_t tab = line.find('\t', start);
        if (tab == std::string::npos) {
            cells.push_back(line.substr(start));
            return cells;
        }
        cells.push_back(line.substr(start, tab - start));
        start = tab + 1;
    }
}

void SetJoint(OkSkeleton& s, OkJointType type, float x, float y, float z,
              OkTrackingState state = OK_TRACKING_TRACKED, float confidence = 0.9f) {
    OkJoint& j = s.joints[static_cast<std::size_t>(type)];
    j.x = x;
    j.y = y;
    j.z = z;
    j.state = state;
    j.confidence = confidence;
}

OkSkeleton StandingFacingCamera() {
    OkSkeleton s{};
    s.personId = 1;
    s.trackedJoints = OK_JOINT_COUNT;
    s.facing = OK_FACING_TOWARD;
    SetJoint(s, OK_JOINT_SPINE_BASE, 0.00f, -0.40f, 2.00f);
    SetJoint(s, OK_JOINT_SPINE_MID, 0.00f, -0.15f, 2.00f);
    SetJoint(s, OK_JOINT_SPINE_SHOULDER, 0.00f, 0.15f, 2.00f);
    SetJoint(s, OK_JOINT_NECK, 0.00f, 0.30f, 2.00f);
    SetJoint(s, OK_JOINT_HEAD, 0.00f, 0.55f, 2.00f);
    SetJoint(s, OK_JOINT_SHOULDER_LEFT, 0.20f, 0.15f, 2.00f);
    SetJoint(s, OK_JOINT_ELBOW_LEFT, 0.20f, -0.30f, 2.00f);
    SetJoint(s, OK_JOINT_WRIST_LEFT, 0.20f, -0.60f, 2.00f);
    SetJoint(s, OK_JOINT_HAND_LEFT, 0.20f, -0.70f, 2.00f);
    SetJoint(s, OK_JOINT_SHOULDER_RIGHT, -0.20f, 0.15f, 2.00f);
    SetJoint(s, OK_JOINT_ELBOW_RIGHT, -0.20f, -0.30f, 2.00f);
    SetJoint(s, OK_JOINT_WRIST_RIGHT, -0.20f, -0.60f, 2.00f);
    SetJoint(s, OK_JOINT_HAND_RIGHT, -0.20f, -0.70f, 2.00f);
    SetJoint(s, OK_JOINT_HIP_LEFT, 0.10f, -0.40f, 2.00f);
    SetJoint(s, OK_JOINT_KNEE_LEFT, 0.10f, -0.90f, 2.00f);
    SetJoint(s, OK_JOINT_ANKLE_LEFT, 0.10f, -1.25f, 2.00f);
    SetJoint(s, OK_JOINT_FOOT_LEFT, 0.10f, -1.27f, 1.90f);
    SetJoint(s, OK_JOINT_HIP_RIGHT, -0.10f, -0.40f, 2.00f);
    SetJoint(s, OK_JOINT_KNEE_RIGHT, -0.10f, -0.90f, 2.00f);
    SetJoint(s, OK_JOINT_ANKLE_RIGHT, -0.10f, -1.25f, 2.00f);
    SetJoint(s, OK_JOINT_FOOT_RIGHT, -0.10f, -1.27f, 1.90f);
    return s;
}

const TrackerPose& PoseFor(const std::vector<TrackerPose>& poses, TrackerRole role) {
    static const TrackerPose missing;
    for (const TrackerPose& pose : poses) {
        if (pose.role == role) return pose;
    }
    return missing;
}

std::string AddressOf(const std::vector<uint8_t>& packet) {
    std::string address;
    for (uint8_t byte : packet) {
        if (byte == 0) break;
        address.push_back(static_cast<char>(byte));
    }
    return address;
}

float FloatAt(const std::vector<uint8_t>& packet, std::size_t offset) {
    const uint32_t bits = (static_cast<uint32_t>(packet[offset]) << 24) | (static_cast<uint32_t>(packet[offset + 1]) << 16) |
                          (static_cast<uint32_t>(packet[offset + 2]) << 8) | static_cast<uint32_t>(packet[offset + 3]);
    float value = 0.0f;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

void TestOscEncoding() {
    gTest = "OSC encoding";
    const float one[] = {1.0f};
    CHECK(EncodeOscMessage("/test", one, 1) == std::vector<uint8_t>({'/', 't', 'e', 's', 't', 0, 0, 0, ',', 'f', 0, 0, 0x3f, 0x80, 0x00, 0x00}));

    const float three[] = {0.25f, -2.5f, 1.0f};
    const std::vector<uint8_t> ms = EncodeOscMessage("/a", three, 3);
    CHECK(ms.size() == 24);
    CHECK(ms[4] == ',' && ms[5] == 'f' && ms[6] == 'f' && ms[7] == 'f' && ms[8] == 0 && ms[11] == 0);
    CHECK(Near(FloatAt(ms, 12), 0.25f, 0.0f) && Near(FloatAt(ms, 16), -2.5f, 0.0f) && Near(FloatAt(ms, 20), 1.0f, 0.0f));

    const OscMessage message{"/tracking/trackers/head/position", {1.0f, 2.0f, 3.0f}};
    const std::vector<uint8_t> packet = EncodeOscMessage(message);
    CHECK(AddressOf(packet) == message.address && packet.size() % 4 == 0);
    CHECK(Near(FloatAt(packet, packet.size() - 12), 1.0f, 0.0f) && Near(FloatAt(packet, packet.size() - 8), 2.0f, 0.0f) &&
          Near(FloatAt(packet, packet.size() - 4), 3.0f, 0.0f));
    CHECK(EncodeOscMessage("", nullptr, 0).empty());
    CHECK(EncodeOscMessage("no-leading-slash", nullptr, 0).empty());
    CHECK(EncodeOscMessage("/x", nullptr, 1).empty());
    const std::vector<uint8_t> empty = EncodeOscMessage("/x", nullptr, 0);
    CHECK(empty.size() == 8 && empty[4] == ',' && empty[5] == 0);
}

void TestAddresses() {
    gTest = "addresses";
    const TrackerRole order[] = {TrackerRole::Hip, TrackerRole::LeftFoot, TrackerRole::RightFoot, TrackerRole::LeftKnee,
                                 TrackerRole::RightKnee, TrackerRole::Chest, TrackerRole::LeftElbow, TrackerRole::RightElbow};
    for (int i = 0; i < 8; ++i) {
        const std::string slot = std::to_string(i + 1);
        CHECK(TrackerAddress(order[i], false) == "/tracking/trackers/" + slot + "/position");
        CHECK(TrackerAddress(order[i], true) == "/tracking/trackers/" + slot + "/rotation");
    }
    CHECK(TrackerAddress(TrackerRole::Head, false) == "/tracking/trackers/head/position");
    CHECK(TrackerAddress(TrackerRole::Head, true) == "/tracking/trackers/head/rotation");
}

void TestDefaultPose() {
    gTest = "default pose";
    const OkSkeleton skeleton = StandingFacingCamera();
    const std::vector<TrackerPose> poses = MapSkeleton(skeleton, MapperOptions{});
    CHECK(poses.size() == 4);
    CHECK(poses[0].role == TrackerRole::Hip && poses[1].role == TrackerRole::LeftFoot &&
          poses[2].role == TrackerRole::RightFoot && poses[3].role == TrackerRole::Head);
    for (const TrackerPose& pose : poses) CHECK(pose.valid);
    CHECK(Near(PoseFor(poses, TrackerRole::Hip).position, {0.0f, -0.40f, -2.0f}));
    CHECK(Near(PoseFor(poses, TrackerRole::LeftFoot).position, {-0.10f, -1.27f, -1.9f}));
    CHECK(Near(PoseFor(poses, TrackerRole::RightFoot).position, {0.10f, -1.27f, -1.9f}));
    CHECK(Near(PoseFor(poses, TrackerRole::Head).position, {0.0f, 0.55f, -2.0f}));
    for (const TrackerPose& pose : poses) {
        CHECK(Near(pose.rotation.x, 0.0f, 0.2f) && NearAngle(pose.rotation.y, 0.0f, 0.2f) && NearAngle(pose.rotation.z, 0.0f, 0.2f));
    }
}

void TestCalibrationAndLimbs() {
    gTest = "calibration and limbs";
    const OkSkeleton skeleton = StandingFacingCamera();
    MapperOptions raw;
    raw.yawDegrees = 0.0f;
    const TrackerPose rawHip = PoseFor(MapSkeleton(skeleton, raw), TrackerRole::Hip);
    CHECK(rawHip.valid && Near(rawHip.position, {0.0f, -0.40f, 2.0f}) && NearAngle(rawHip.rotation.y, 180.0f));
    MapperOptions doubled;
    doubled.scale = 2.0f;
    const std::vector<TrackerPose> scaled = MapSkeleton(skeleton, doubled);
    CHECK(Near(PoseFor(scaled, TrackerRole::Hip).position, {0.0f, -0.80f, -4.0f}));
    CHECK(Near(PoseFor(scaled, TrackerRole::Head).position, {0.0f, 1.10f, -4.0f}));

    MapperOptions all;
    all.rolesMask = kAllTrackersMask;
    OkSkeleton tPose = skeleton;
    SetJoint(tPose, OK_JOINT_ELBOW_LEFT, 0.45f, 0.15f, 2.00f);
    SetJoint(tPose, OK_JOINT_WRIST_LEFT, 0.70f, 0.15f, 2.00f);
    SetJoint(tPose, OK_JOINT_ELBOW_RIGHT, -0.45f, 0.15f, 2.00f);
    SetJoint(tPose, OK_JOINT_WRIST_RIGHT, -0.70f, 0.15f, 2.00f);
    const std::vector<TrackerPose> arms = MapSkeleton(tPose, all);
    CHECK(arms.size() == 9);
    CHECK(Near(PoseFor(arms, TrackerRole::Chest).position, {0.0f, 0.045f, -2.0f}));
    CHECK(Near(PoseFor(arms, TrackerRole::LeftElbow).position, {-0.45f, 0.15f, -2.0f}));
    CHECK(Near(PoseFor(arms, TrackerRole::RightElbow).position, {0.45f, 0.15f, -2.0f}));
    CHECK(NearAngle(PoseFor(arms, TrackerRole::LeftElbow).rotation.z, -90.0f));
    CHECK(NearAngle(PoseFor(arms, TrackerRole::RightElbow).rotation.z, 90.0f));

    OkSkeleton sitting = skeleton;
    SetJoint(sitting, OK_JOINT_KNEE_LEFT, 0.10f, -0.40f, 1.55f);
    SetJoint(sitting, OK_JOINT_ANKLE_LEFT, 0.10f, -0.85f, 1.60f);
    const TrackerPose knee = PoseFor(MapSkeleton(sitting, all), TrackerRole::LeftKnee);
    CHECK(knee.valid && Near(knee.position, {-0.10f, -0.40f, -1.55f}) && Near(knee.rotation.x, -90.0f));
}

void TestOrientationRobustness() {
    gTest = "orientation robustness";
    const MapperOptions options;

    // A clearly visible lateral hip line still supplies the pelvis yaw.
    OkSkeleton turnedHips = StandingFacingCamera();
    SetJoint(turnedHips, OK_JOINT_HIP_LEFT, 0.0866f, -0.40f, -0.05f);
    SetJoint(turnedHips, OK_JOINT_HIP_RIGHT, -0.0866f, -0.40f, 0.05f);
    const TrackerPose hipTurned = PoseFor(MapSkeleton(turnedHips, options), TrackerRole::Hip);
    CHECK(hipTurned.valid && NearAngle(hipTurned.rotation.y, 30.0f, 0.2f));

    // Foreshortening can leave the hip line almost entirely in noisy depth.
    // The reliable shoulder line should keep the torso orientation stable.
    OkSkeleton noisyHips = StandingFacingCamera();
    SetJoint(noisyHips, OK_JOINT_HIP_LEFT, 0.001f, -0.40f, 2.000f);
    SetJoint(noisyHips, OK_JOINT_HIP_RIGHT, -0.001f, -0.40f, 1.990f);
    const TrackerPose hipFallback = PoseFor(MapSkeleton(noisyHips, options), TrackerRole::Hip);
    CHECK(hipFallback.valid && NearAngle(hipFallback.rotation.y, 0.0f, 0.5f));

    // Low confidence in the hip joints should not outweigh a clean shoulder line.
    OkSkeleton uncertainHips = turnedHips;
    SetJoint(uncertainHips, OK_JOINT_HIP_LEFT, 0.0866f, -0.40f, -0.05f, OK_TRACKING_TRACKED, 0.10f);
    SetJoint(uncertainHips, OK_JOINT_HIP_RIGHT, -0.0866f, -0.40f, 0.05f, OK_TRACKING_TRACKED, 0.10f);
    const TrackerPose hipIgnored = PoseFor(MapSkeleton(uncertainHips, options), TrackerRole::Hip);
    CHECK(hipIgnored.valid && NearAngle(hipIgnored.rotation.y, 0.0f, 0.5f));

    // Chest yaw should fall back to the hips when the shoulder line is foreshortened.
    MapperOptions withChest = options;
    withChest.rolesMask |= Bit(TrackerRole::Chest);
    OkSkeleton noisyShoulders = StandingFacingCamera();
    SetJoint(noisyShoulders, OK_JOINT_SHOULDER_LEFT, 0.001f, 0.15f, 2.000f);
    SetJoint(noisyShoulders, OK_JOINT_SHOULDER_RIGHT, -0.001f, 0.15f, 1.990f);
    const std::vector<TrackerPose> chestPoses = MapSkeleton(noisyShoulders, withChest);
    const TrackerPose chestFallback = PoseFor(chestPoses, TrackerRole::Chest);
    CHECK(chestFallback.valid && NearAngle(chestFallback.rotation.y, 0.0f, 0.5f));
    CHECK(NearAngle(PoseFor(chestPoses, TrackerRole::Hip).rotation.y, 0.0f, 0.5f));

    // A one-degree lateral bend in an otherwise straight arm is noise, not a
    // roll hint. It must not swing the upper-arm rotation by tens of degrees.
    MapperOptions all;
    all.rolesMask = kAllTrackersMask;
    OkSkeleton nearlyStraight = StandingFacingCamera();
    SetJoint(nearlyStraight, OK_JOINT_WRIST_LEFT, 0.205f, -0.60f, 2.00f);
    const TrackerPose straightElbow = PoseFor(MapSkeleton(nearlyStraight, all), TrackerRole::LeftElbow);
    CHECK(straightElbow.valid && NearAngle(straightElbow.rotation.y, 0.0f, 0.2f));

    // A real elbow bend still determines upper-arm orientation.
    OkSkeleton bent = StandingFacingCamera();
    SetJoint(bent, OK_JOINT_WRIST_LEFT, 0.50f, -0.30f, 2.00f);
    const TrackerPose bentElbow = PoseFor(MapSkeleton(bent, all), TrackerRole::LeftElbow);
    CHECK(bentElbow.valid && NearAngle(bentElbow.rotation.y, -90.0f, 0.2f));
}

void TestValidityAndMessages() {
    gTest = "validity and messages";
    OkSkeleton skeleton = StandingFacingCamera();
    const std::vector<OscMessage> defaults = BuildMessages(skeleton, MapperOptions{});
    const std::vector<std::string> expected = {
        "/tracking/trackers/1/position", "/tracking/trackers/1/rotation",
        "/tracking/trackers/2/position", "/tracking/trackers/2/rotation",
        "/tracking/trackers/3/position", "/tracking/trackers/3/rotation",
        "/tracking/trackers/head/position"
    };
    CHECK(defaults.size() == expected.size());
    for (std::size_t i = 0; i < defaults.size() && i < expected.size(); ++i) CHECK(defaults[i].address == expected[i]);
    CHECK(Near(defaults[0].args[1], -0.40f) && Near(defaults[2].args[0], -0.10f) && Near(defaults[6].args[1], 0.55f));
    for (const OscMessage& message : defaults) {
        const std::vector<uint8_t> packet = EncodeOscMessage(message);
        CHECK(!packet.empty() && packet.size() % 4 == 0 && AddressOf(packet) == message.address);
        for (int a = 0; a < 3; ++a) CHECK(Near(FloatAt(packet, packet.size() - 12 + static_cast<std::size_t>(a) * 4), message.args[a], 0.0f));
    }

    MapperOptions all;
    all.rolesMask = kAllTrackersMask;
    CHECK(BuildMessages(skeleton, all).size() == 17);
    skeleton.joints[OK_JOINT_FOOT_LEFT].state = OK_TRACKING_NOT_TRACKED;
    for (const OscMessage& message : BuildMessages(skeleton, MapperOptions{})) {
        CHECK(message.address.find("/2/") == std::string::npos);
    }
    CHECK(BuildMessages(skeleton, MapperOptions{}).size() == 5);
    skeleton.joints[OK_JOINT_FOOT_LEFT].state = OK_TRACKING_INFERRED;
    skeleton.joints[OK_JOINT_FOOT_LEFT].confidence = 0.2f;
    MapperOptions strict;
    strict.minConfidence = 0.25f;
    CHECK(!PoseFor(MapSkeleton(skeleton, strict), TrackerRole::LeftFoot).valid);
    skeleton.joints[OK_JOINT_FOOT_RIGHT].x = std::nanf("");
    CHECK(!PoseFor(MapSkeleton(skeleton, MapperOptions{}), TrackerRole::RightFoot).valid);

    skeleton = StandingFacingCamera();
    MapperOptions selected;
    selected.rolesMask = Bit(TrackerRole::Chest) | Bit(TrackerRole::Hip) | Bit(TrackerRole::Head);
    const std::vector<TrackerPose> poses = MapSkeleton(skeleton, selected);
    CHECK(poses.size() == 3 && poses[0].role == TrackerRole::Hip && poses[1].role == TrackerRole::Chest && poses[2].role == TrackerRole::Head);
    const std::vector<OscMessage> messages = BuildMessages(skeleton, selected);
    CHECK(messages.size() == 5);
    for (const OscMessage& message : messages) CHECK(message.address != "/tracking/trackers/head/rotation");
}

void TestTabularPrint() {
    gTest = "tabular print";
    const MapperOptions options;
    const std::vector<std::string> expectedHeader = {
        "frame", "person", "status",
        "hip_x", "hip_y", "hip_z", "hip_rx", "hip_ry", "hip_rz",
        "left_foot_x", "left_foot_y", "left_foot_z", "left_foot_rx", "left_foot_ry", "left_foot_rz",
        "right_foot_x", "right_foot_y", "right_foot_z", "right_foot_rx", "right_foot_ry", "right_foot_rz",
        "head_x", "head_y", "head_z"
    };
    CHECK(SplitTabs(TabularHeader(options.rolesMask)) == expectedHeader);

    const std::vector<TrackerPose> poses = MapSkeleton(StandingFacingCamera(), options);
    const std::vector<std::string> row = SplitTabs(FormatTrackedRow(123, 7, poses, options.rolesMask));
    CHECK(row.size() == expectedHeader.size());
    if (row.size() == expectedHeader.size()) {
        CHECK(row[0] == "123" && row[1] == "7" && row[2] == "tracked");
        CHECK(row[3] == "0.0000" && row[4] == "-0.4000" && row[5] == "-2.0000");
        CHECK(row[9] == "-0.1000" && row[10] == "-1.2700" && row[11] == "-1.9000");
        CHECK(row[15] == "0.1000" && row[16] == "-1.2700" && row[17] == "-1.9000");
        CHECK(row[21] == "0.0000" && row[22] == "0.5500" && row[23] == "-2.0000");
        for (int index : {6, 7, 8, 12, 13, 14, 18, 19, 20}) CHECK(!row[static_cast<std::size_t>(index)].empty());
    }

    OkSkeleton partialSkeleton = StandingFacingCamera();
    partialSkeleton.joints[OK_JOINT_FOOT_LEFT].state = OK_TRACKING_NOT_TRACKED;
    const std::vector<std::string> partial = SplitTabs(FormatTrackedRow(124, 8, MapSkeleton(partialSkeleton, options), options.rolesMask));
    CHECK(partial.size() == expectedHeader.size());
    if (partial.size() == expectedHeader.size()) {
        for (std::size_t index = 9; index <= 14; ++index) CHECK(partial[index].empty());
        CHECK(partial[4] == "-0.4000" && partial[15] == "0.1000" && partial[22] == "0.5500");
    }

    const std::vector<std::string> none = SplitTabs(FormatNoPersonRow(456, options.rolesMask));
    CHECK(none.size() == expectedHeader.size());
    if (none.size() == expectedHeader.size()) {
        CHECK(none[0] == "456" && none[1].empty() && none[2] == "no_person");
        for (std::size_t index = 3; index < none.size(); ++index) CHECK(none[index].empty());
    }

    CHECK(SplitTabs(TabularHeader(kAllTrackersMask)).size() == 54);
    const uint32_t minimalMask = Bit(TrackerRole::Hip) | kHeadMask;
    const std::vector<std::string> minimalHeader = SplitTabs(TabularHeader(minimalMask));
    CHECK(minimalHeader.size() == 12 && minimalHeader[9] == "head_x" && minimalHeader[11] == "head_z");
    CHECK(SplitTabs(FormatTrackedRow(1, 0, poses, minimalMask)).size() == minimalHeader.size());
    CHECK(SplitTabs(FormatNoPersonRow(2, minimalMask)).size() == minimalHeader.size());
}

void TestRoles() {
    gTest = "roles";
    uint32_t mask = 0;
    std::string error;
    CHECK(ParseRoles("", mask, error) && mask == kDefaultTrackersMask && error.empty());
    CHECK(ParseRoles("  ", mask, error) && mask == kDefaultTrackersMask);
    CHECK(ParseRoles(" Hip , LEFT_FOOT, elbows, Chest ", mask, error));
    CHECK(mask == (Bit(TrackerRole::Hip) | Bit(TrackerRole::LeftFoot) | Bit(TrackerRole::LeftElbow) |
                   Bit(TrackerRole::RightElbow) | Bit(TrackerRole::Chest) | Bit(TrackerRole::Head)));
    CHECK(ParseRoles("feet,knees", mask, error));
    CHECK(mask == (Bit(TrackerRole::LeftFoot) | Bit(TrackerRole::RightFoot) | Bit(TrackerRole::LeftKnee) |
                   Bit(TrackerRole::RightKnee) | Bit(TrackerRole::Head)));
    CHECK(ParseRoles("all", mask, error) && mask == kAllTrackersMask);
    CHECK(ParseRoles("hip,,head,", mask, error) && mask == (Bit(TrackerRole::Hip) | Bit(TrackerRole::Head)));
    CHECK(!ParseRoles("hip,not_a_tracker", mask, error));
    CHECK(mask == 0 && error.find("not_a_tracker") != std::string::npos);
    CHECK(DescribeRoles(kAllTrackersMask) == "hip,left_foot,right_foot,left_knee,right_knee,chest,left_elbow,right_elbow,head");
    CHECK(DescribeRoles(kDefaultTrackersMask) == "hip,left_foot,right_foot,head");
    CHECK(DescribeRoles(0) == "none");
}

void TestUdpRoundTrip() {
    gTest = "UDP loopback";
#if defined(_WIN32)
    WSADATA wsaData;
    if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) { CHECK(false); return; }
    SOCKET receiver = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (receiver == INVALID_SOCKET) { CHECK(false); WSACleanup(); return; }
#else
    const int receiver = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (receiver < 0) { CHECK(false); return; }
#endif
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = 0;
    CHECK(bind(receiver, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
#if defined(_WIN32)
    int length = sizeof(address);
#else
    socklen_t length = sizeof(address);
#endif
    CHECK(getsockname(receiver, reinterpret_cast<sockaddr*>(&address), &length) == 0);
    const uint16_t port = ntohs(address.sin_port);
    CHECK(port != 0);
#if defined(_WIN32)
    DWORD timeoutMs = 1500;
    setsockopt(receiver, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeoutMs), sizeof(timeoutMs));
#else
    timeval timeout{};
    timeout.tv_sec = 1;
    timeout.tv_usec = 500000;
    setsockopt(receiver, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
#endif

    const float args[] = {1.25f, -0.5f, 3.75f};
    const std::vector<uint8_t> packet = EncodeOscMessage("/tracking/trackers/6/position", args, 3);
    UdpSender sender;
    std::string error;
    CHECK(sender.Open("127.0.0.1", port, error) && error.empty() && sender.IsOpen());
    CHECK(sender.Send(packet.data(), packet.size(), error) && error.empty());
    std::vector<uint8_t> received(256, 0);
    auto bytes = recvfrom(receiver, reinterpret_cast<char*>(received.data()), static_cast<int>(received.size()), 0, nullptr, nullptr);
    CHECK(bytes == static_cast<int>(packet.size()));
    if (bytes == static_cast<int>(packet.size())) {
        received.resize(packet.size());
        CHECK(received == packet);
    }
    CHECK(sender.Send(packet.data(), packet.size(), error));
    bytes = recvfrom(receiver, reinterpret_cast<char*>(received.data()), static_cast<int>(received.size()), 0, nullptr, nullptr);
    CHECK(bytes == static_cast<int>(packet.size()));
    sender.Close();
    CHECK(!sender.IsOpen());
    CHECK(!sender.Send(packet.data(), packet.size(), error) && !error.empty());
    CHECK(!sender.Open("", port, error) && !error.empty());
#if defined(_WIN32)
    closesocket(receiver);
    WSACleanup();
#else
    close(receiver);
#endif
}

} // namespace

int main() {
    TestOscEncoding();
    TestAddresses();
    TestDefaultPose();
    TestCalibrationAndLimbs();
    TestOrientationRobustness();
    TestValidityAndMessages();
    TestTabularPrint();
    TestRoles();
    TestUdpRoundTrip();
    if (gFailures != 0) {
        std::cerr << gFailures << " of " << gChecks << " checks FAILED\n";
        return 1;
    }
    std::cout << "osc_tests: all " << gChecks << " checks passed\n";
    return 0;
}
