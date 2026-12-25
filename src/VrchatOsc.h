#ifndef ONLYKINECT_VRCHATOSC_H
#define ONLYKINECT_VRCHATOSC_H

#include "OnlyKinect.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace vrchat_osc {

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct Euler {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

enum class TrackerRole : uint8_t {
    Hip = 1,
    LeftFoot = 2,
    RightFoot = 3,
    LeftKnee = 4,
    RightKnee = 5,
    Chest = 6,
    LeftElbow = 7,
    RightElbow = 8,
    Head = 9
};

constexpr uint32_t kHeadMask = 1u << static_cast<unsigned>(TrackerRole::Head);
constexpr uint32_t kAllTrackersMask = 0x3FEu;
constexpr uint32_t kDefaultTrackersMask =
    (1u << static_cast<unsigned>(TrackerRole::Hip)) |
    (1u << static_cast<unsigned>(TrackerRole::LeftFoot)) |
    (1u << static_cast<unsigned>(TrackerRole::RightFoot)) | kHeadMask;

struct MapperOptions {
    float yawDegrees = 180.0f;
    float scale = 1.0f;
    float minConfidence = 0.05f;
    uint32_t rolesMask = kDefaultTrackersMask;
};

struct TrackerPose {
    TrackerRole role = TrackerRole::Hip;
    bool valid = false;
    Vec3 position;
    Euler rotation;
};

struct OscMessage {
    std::string address;
    float args[3] = {0.0f, 0.0f, 0.0f};
};

std::vector<TrackerPose> MapSkeleton(const OkSkeleton& skeleton, const MapperOptions& options);
const char* RoleName(TrackerRole role);
bool ParseRoles(const std::string& text, uint32_t& mask, std::string& error);
std::string DescribeRoles(uint32_t mask);
std::string TrackerAddress(TrackerRole role, bool rotation);
std::vector<uint8_t> EncodeOscMessage(const std::string& address, const float* args, std::size_t argCount);
inline std::vector<uint8_t> EncodeOscMessage(const OscMessage& message) {
    return EncodeOscMessage(message.address, message.args, 3);
}
std::vector<OscMessage> BuildMessages(const std::vector<TrackerPose>& poses);
std::vector<OscMessage> BuildMessages(const OkSkeleton& skeleton, const MapperOptions& options);
std::string TabularHeader(uint32_t rolesMask);
std::string FormatTrackedRow(uint64_t frameNumber, int32_t personId, const std::vector<TrackerPose>& poses, uint32_t rolesMask);
std::string FormatNoPersonRow(uint64_t frameNumber, uint32_t rolesMask);

class UdpSender {
public:
    UdpSender() = default;
    ~UdpSender();
    UdpSender(const UdpSender&) = delete;
    UdpSender& operator=(const UdpSender&) = delete;

    bool Open(const std::string& host, uint16_t port, std::string& error);
    bool Send(const uint8_t* data, std::size_t size, std::string& error);
    void Close();
    bool IsOpen() const;

private:
    std::intptr_t handle = -1;
#if defined(_WIN32)
    bool startedWinsock = false;
#endif
};

} // namespace vrchat_osc

#endif
