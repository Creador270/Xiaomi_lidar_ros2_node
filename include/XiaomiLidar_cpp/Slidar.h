#pragma once

#include <XiaomiLidar_cpp/lidar_protocol.h>

#include <boost/asio.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>

namespace XiaomiLidar_cpp {

/// Reads the lidar's serial port on its own thread, so that no byte waits for
/// the rest of the node. Reopens the port by itself if it is unplugged.
class Slidar {
public:
    /// Both handlers run on the reader thread.
    using PacketHandler = std::function<void(const Packet&, SteadyTime sent)>;
    using ErrorHandler = std::function<void(const std::string&)>;

    Slidar(std::string serial_port, uint32_t baud_rate,
           PacketHandler on_packet, ErrorHandler on_error);
    ~Slidar();  // stops the thread and closes the port

    Slidar(const Slidar&) = delete;
    Slidar& operator=(const Slidar&) = delete;

private:
    void open();
    void read();
    void on_bytes(size_t count);
    void retry_later(const std::string& reason);

    std::string serial_port_;
    uint32_t baud_rate_;
    PacketHandler on_packet_;
    ErrorHandler on_error_;

    boost::asio::io_context io_;  // must outlive serial_ and retry_timer_
    boost::asio::serial_port serial_;
    boost::asio::steady_timer retry_timer_;
    std::array<uint8_t, 512> chunk_{};
    PacketParser parser_;
    std::thread thread_;          // last: starts once everything else exists
};

}  // namespace XiaomiLidar_cpp
