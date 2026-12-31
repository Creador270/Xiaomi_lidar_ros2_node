#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace XiaomiLidar_cpp {

using SteadyTime = std::chrono::steady_clock::time_point;

constexpr size_t kPacketSize = 22;
constexpr size_t kReadingsPerPacket = 4;
constexpr size_t kPacketsPerRevolution = 90;
constexpr size_t kReadingsPerRevolution = kPacketsPerRevolution * kReadingsPerPacket;

struct Reading {
    uint16_t distance_mm;  // 14 bits on the wire
    uint16_t intensity;
    bool invalid;          // no distance; distance_mm is meaningless
    bool weak;             // distance is there, but the echo was weaker than expected
};

struct Packet {
    size_t index;  // 0..89, each one covers 4 degrees
    float rpm;
    std::array<Reading, kReadingsPerPacket> readings;
};

/// Finds valid packets in a raw byte stream, resynchronising after garbage.
///
/// Layout: 0xFA, 0xA0+index, rpm*64 (2), 4 x [distance+flags (2), intensity (2)],
/// checksum (2). All words are little-endian.
class PacketParser {
public:
    /// Returns a packet when this byte completes one.
    std::optional<Packet> push(uint8_t byte);

    void reset() { size_ = 0; }
    uint64_t checksum_errors() const { return checksum_errors_; }

private:
    bool plausible() const;
    void drop_to_next_start();

    std::array<uint8_t, kPacketSize> buffer_{};
    size_t size_ = 0;
    uint64_t checksum_errors_ = 0;
};

/// One turn of the lidar. Angles without a usable reading are NaN.
struct Revolution {
    std::array<float, kReadingsPerRevolution> ranges_m;
    std::array<float, kReadingsPerRevolution> intensities;
    SteadyTime start;    // when reading 0 was taken
    double duration_s;   // time for the full turn
    size_t packets;      // out of 90
};

/// Collects packets into revolutions.
class ScanAssembler {
public:
    explicit ScanAssembler(bool keep_weak_readings) : keep_weak_(keep_weak_readings) { clear(); }

    /// @param sent when the last byte of the packet left the lidar
    /// Returns a revolution when this packet ends one.
    std::optional<Revolution> add(const Packet& packet, SteadyTime sent);

private:
    void clear();
    Revolution finish();

    bool keep_weak_;
    Revolution current_{};
    size_t last_index_ = 0;
    SteadyTime last_time_{};
    double rpm_sum_ = 0.0;
};

}  // namespace XiaomiLidar_cpp
