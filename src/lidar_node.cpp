#include <boost/asio.hpp>
#include <std_msgs/UInt16.h>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/LaserScan.h"

#include <XiaomiLidar_cpp/Slidar.h>


class LidarNode : public rclcpp::Node{
    private:
        std::string port;
        int baud_rate;

        boost::asio::io_service io;
        rclcpp::Publisher<<sensor_msgs::LaserScan>>SharedPtr publisher_;
        rclcpp::TimerBase::SharedPtr timer_;

    public:
        //constructor
        LidarNode() : Node("Lidar_node"), time(this->now()) // start time
        {
            //param
            declare_parameter<std::string>("serial_port", "/dev/ttyS0");
            get_parameter("serial_port", port).as_string();
            
            XiaomiLidar_cpp::Slidar Slidar(port, 115200, io);
            
            //publisher
            publisher_ = this->create_publisher<sensor_msgs::LaserScan>("scan", 1000);
            
            timer_ = this->create_wall_timer(
                    500ms, std::bind(&LidarNode::timer_callback, this)
                    );
        }

        void timer_callback(){

            //building message
            sensor_msgs::LaserScan::Ptr scan(new sensor_msgs::LaserScan);
            scan->header.frame_id = "Xiaomi_lidar";
            scan->header.stamp = ros::Time::now();
        }
}
int main(int argc, char ** argv){
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarNode>());
  rclcpp::shutdown();
  return 0;
}
