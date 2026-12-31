#include <sensor_msgs/LaserScan.h>
#include <boost/asio.hpp>
#include <boost/array.hpp>
#include <string>

namespace XiaomiLidar_cpp {
    class Slidar{
        private:
            std::string serial_port_;
            uint32_t baud_rate_;
            //serial port state
            bool shutdown_;
            boost::asio::serial_port serial_; //serial base class
        
        public:
            unit16_t rpm;
            
            // constructor of the serial port laser class
            Slidar(const std::string& serial_port, uint32_t baud_rate,
                    boost::asio::io_service& io //ASIO IO  service used for the serial port
                    );

            ~Slidar(){}; //destructor
            
            void get_scan(sensor_msgs::LaserScan::Ptr scan); //calling to fill the data from each scan
            
            //close the port
            void close_port(){shutting_down_ = true;};

        uint16_t speed_;
    };
};
