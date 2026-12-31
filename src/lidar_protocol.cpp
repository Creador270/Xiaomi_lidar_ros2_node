#include <XiaomiLidar_cpp/lidar_protocol.h>

#include <algorithm>
#include <limits>

namespace XiaomiLidar_cpp {
namespace {

constexpr uint8_t kStartByte = 0xFA;
constexpr uint8_t kFirstIndex = 0xA0;
constexpr uint8_t kLastIndex = 0xF9;
constexpr uint16_t kInvalidFlag = 0x8000;
constexpr uint16_t kWeakFlag = 0x4000;
constexpr uint16_t kDistanceMask = 0x3FFF;

uint16_t word(const std::array<uint8_t, kPacketSize>& bytes, size_t at) {
    return static_cast<uint16_t>(bytes[at] | (bytes[at + 1] << 8));
}

uint16_t checksum(const std::array<uint8_t, kPacketSize>& bytes) {
    uint32_t sum = 0;
    for (size_t i = 0; i < kPacketSize - 2; i += 2) {
        sum = (sum << 1) + word(bytes, i);
    }
    return static_cast<uint16_t>(((sum & 0x7FFF) + (sum >> 15)) & 0x7FFF);
}

}  // namespace

std::optional<Packet> PacketParser::push(uint8_t byte) {
    buffer_[size_++] = byte;
    while (size_ > 0 && !plausible()) {
        drop_to_next_start();
    }
    if (size_ < kPacketSize) {
        return std::nullopt;
    }

    Packet packet;
    packet.index = static_cast<size_t>(buffer_[1] - kFirstIndex);
    packet.rpm = static_cast<float>(word(buffer_, 2)) / 64.0F;
    for (size_t i = 0; i < kReadingsPerPacket; ++i) {
        const uint16_t raw = word(buffer_, 4 + 4 * i);
        packet.readings[i] = {static_cast<uint16_t>(raw & kDistanceMask),
                              word(buffer_, 6 + 4 * i),
                              (raw & kInvalidFlag) != 0,
                              (raw & kWeakFlag) != 0};
    }
    size_ = 0;
    return packet;
}

/// Could the buffered bytes still be the beginning of (or a whole) valid packet?
bool PacketParser::plausible() const {
    if (buffer_[0] != kStartByte) {
        return false;
    }
    if (size_ >= 2 && (buffer_[1] < kFirstIndex || buffer_[1] > kLastIndex)) {
        return false;
    }
    return size_ < kPacketSize || checksum(buffer_) == word(buffer_, kPacketSize - 2);
}

/// Discard as little as possible: a real packet may start inside a bad one.
void PacketParser::drop_to_next_start() {
    if (size_ == kPacketSize) {
        ++checksum_errors_;
    }
    const auto end = buffer_.begin() + static_cast<std::ptrdiff_t>(size_);
    const auto next = std::find(buffer_.begin() + 1, end, kStartByte);
    std::copy(next, end, buffer_.begin());
    size_ = static_cast<size_t>(end - next);
}

std::optional<Revolution> ScanAssembler::add(const Packet& packet, SteadyTime sent) {
    std::optional<Revolution> result;

    if (current_.packets > 0) {
        if (sent - last_time_ > std::chrono::milliseconds(200)) {
            clear();  // the stream paused: do not mix old and new data
        } else if (packet.index <= last_index_) {
            result = finish();  // a new turn began and packet 89 was lost
        }
    }

    if (current_.packets == 0) {
        // Work back to reading 0, in case the first packets of the turn were lost.
        const double packet_period =
            packet.rpm > 0.0F ? 60.0 / static_cast<double>(packet.rpm) / kPacketsPerRevolution : 0.0;
        current_.start = sent - std::chrono::duration_cast<SteadyTime::duration>(
            std::chrono::duration<double>(packet_period * static_cast<double>(packet.index + 1)));
    }

    for (size_t i = 0; i < kReadingsPerPacket; ++i) {
        const Reading& reading = packet.readings[i];
        if (!reading.invalid && reading.distance_mm > 0 && (keep_weak_ || !reading.weak)) {
            const size_t angle = packet.index * kReadingsPerPacket + i;
            current_.ranges_m[angle] = static_cast<float>(reading.distance_mm) / 1000.0F;
            current_.intensities[angle] = static_cast<float>(reading.intensity);
        }
    }
    ++current_.packets;
    rpm_sum_ += static_cast<double>(packet.rpm);
    last_index_ = packet.index;
    last_time_ = sent;

    if (packet.index == kPacketsPerRevolution - 1 && !result) {
        result = finish();  // publish right away instead of waiting for the next turn
    }
    return result;
}

void ScanAssembler::clear() {
    current_.ranges_m.fill(std::numeric_limits<float>::quiet_NaN());
    current_.intensities.fill(0.0F);
    current_.packets = 0;
    rpm_sum_ = 0.0;
}

Revolution ScanAssembler::finish() {
    Revolution done = current_;
    done.duration_s = rpm_sum_ > 0.0 ? 60.0 * static_cast<double>(done.packets) / rpm_sum_ : 0.0;
    clear();
    return done;
}

}  // namespace XiaomiLidar_cpp
