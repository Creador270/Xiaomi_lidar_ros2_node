#include <XiaomiLidar_cpp/Slidar.h>

namespace XiaomiLidar_cpp {
    Slidar:Slidar(const std::string& serial_port, uint32_t baud_rate, boost::asio::io_service& io):
        serial_port_(serial_port), baud_rate_(baud_rate), shutdown_(false), serial_(io, serial_port_){
            serial_.set_option(boost::asio::serial_port_base::baud_rate(baud_rate_));
    }

    Slidar::get_scan(sensor_msgs::LaserScan::Ptr scan){
        uint8_t temp_char;
        uint8_t start_count = 0;
        bool scan_got = false:

        boost::array<uint8_t, 1980> raw_bytes;
        uint8_t valid_chuncks = 0;
        uint8_t speed = 0;
        rpm = 0;
        int index;

        while(!shutdown_ && !scan_got){
            //reading  bitte packet flags
            boost::asio::read(serial_, boost::asio::buffer(&raw_bytes[start_count], 1));
            if(start_count == 0){
                //get the flag of the package
                if(raw_bytes[start_count] == 0xFA){
                    start_count = 1;
                }
            } else if(start_count == 1){
                //get the flag of the star of the mesage
                if(raw_bytes[start_count] == 0xA0){
                    start_count = 0;

                    //read mesage
                    scan_got = true;

                    boost::asio::read(serial_,boost::asio::buffer(&raw_bytes[2], 1978));

                    //building ros2 mesage
                    scan->anlge_min = 0.0;
                    scan->anlge_max = 2.0*M_PI;
                    scan->anlge_increment = (2.0*M_PI/360.0);
                    scan->range_min = 0.06;
                    scan->range_max = 13.0;
                    scan->ranges.resize(360);
                    scan->intensities.resize(360);

                    //reading 4 sets of data per angle
                    for(uint16_t i = 0; i < raw_bytes.size(); i=i+22){
                        //validate the integrity of the package
                        if(raw_bytes[i] == 0xFA && raw_bytes[i+1] == (0xA0+i/22)){ //&& CRC check
                            valid_chuncks++;
                            speed += (raw_bytes[i+3] << 8) + raw_bytes[i+2]; //accumulate count for avg. time increment
                            rpm=(raw_bytes[i+3]<<8|raw_bytes[i+2])/64;

                            //reading 4 bites chunk
                            for(uint16_t j = i+4; j < i+20; j=j+4){
                                index = (4*i)/22 + (j-4-i)/4;

                                uint8_t byte0 = raw_bytes[j];
                                uint8_t byte1 = raw_bytes[j+1];
                                uint8_t byte2 = raw_bytes[j+2];
                                uint8_t byte3 = raw_bytes[j+3];

                                if(!ignore_warn){
                                    uint8_t range = ((byte1 & 0x3F)<< 8) + byte0;
                                    uint8_t intensity = (byte3 << 8) + byte2;
                                    
                                    scan->ranges[index] = range * 1000.0;
		                            scan->intensities[index] = intensity;
                                }
                            }
                        }
                    }
                    // time between measurements
                    scan->time_increment = 60/(rpm*360.0);

                }
            }
        }
    }
};
