#include <XiaomiLidar_cpp/Slidar.h>

#include <termios.h>

#include <chrono>
#include <utility>

namespace XiaomiLidar_cpp {

namespace asio = boost::asio;

Slidar::Slidar(std::string serial_port, uint32_t baud_rate,
               PacketHandler on_packet, ErrorHandler on_error)
    : serial_port_(std::move(serial_port)),
      baud_rate_(baud_rate),
      on_packet_(std::move(on_packet)),
      on_error_(std::move(on_error)),
      serial_(io_),
      retry_timer_(io_) {
    asio::post(io_, [this] { open(); });
    thread_ = std::thread([this] { io_.run(); });
}

Slidar::~Slidar() {
    io_.stop();
    thread_.join();
}

void Slidar::open() {
    try {
        using Port = asio::serial_port_base;
        serial_.open(serial_port_);
        serial_.set_option(Port::baud_rate(baud_rate_));
        serial_.set_option(Port::character_size(8));
        serial_.set_option(Port::parity(Port::parity::none));
        serial_.set_option(Port::stop_bits(Port::stop_bits::one));
        serial_.set_option(Port::flow_control(Port::flow_control::none));
    } catch (const boost::system::system_error& error) {
        retry_later(error.code().message());
        return;
    }
    ::tcflush(serial_.native_handle(), TCIFLUSH);  // drop bytes that are already old
    parser_.reset();
    read();
}

void Slidar::read() {
    serial_.async_read_some(asio::buffer(chunk_),
        [this](const boost::system::error_code& error, size_t count) {
            if (error) {
                retry_later(error.message());
                return;
            }
            on_bytes(count);
            read();
        });
}

void Slidar::on_bytes(size_t count) {
    // One read can return several packets. Bytes still behind a packet in the
    // chunk were sent after it, so subtract their time on the wire (10 bits each).
    const auto now = std::chrono::steady_clock::now();
    for (size_t i = 0; i < count; ++i) {
        if (const auto packet = parser_.push(chunk_[i])) {
            const double seconds_ago = 10.0 * static_cast<double>(count - 1 - i) / baud_rate_;
            on_packet_(*packet, now - std::chrono::duration_cast<SteadyTime::duration>(
                                          std::chrono::duration<double>(seconds_ago)));
        }
    }
}

void Slidar::retry_later(const std::string& reason) {
    on_error_(serial_port_ + ": " + reason);
    boost::system::error_code ignored;
    serial_.close(ignored);
    retry_timer_.expires_after(std::chrono::seconds(1));
    retry_timer_.async_wait([this](const boost::system::error_code& error) {
        if (!error) {
            open();
        }
    });
}

}  // namespace XiaomiLidar_cpp
