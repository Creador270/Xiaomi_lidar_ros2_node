# XiaomiLidar_cpp

ROS 2 driver for Xiaomi LDS01RR / LDS02RR XV11 lidar. It publishes the
scan and holds the motor at a constant speed with a PID and a PWM pin.

| Topic | Type | |
|---|---|---|
| `scan` | `sensor_msgs/LaserScan` | one per turn, NaN where there is no reading |
| `lidar/rpm` | `std_msgs/Float32` | measured speed |
| `lidar/pwm_duty` | `std_msgs/Float32` | 0 to 1 |

```bash
colcon build --packages-select XiaomiLidar_cpp
colcon test --packages-select XiaomiLidar_cpp && colcon test-result --verbose
ros2 launch XiaomiLidar_cpp lidar.launch.py
```

Settings are in `config/lidar.yaml`.

## PWM pin

Currentrly using lgpio and kernel pwm otion the default option is using the lgpio library to control the pwm it is plan to add a library to suport pwm control on the Jetson Orin Nano

## Tuning

Plot `lidar/rpm` and `lidar/pwm_duty` (for example with `rqt_plot`) and change gains live:

```bash
ros2 param set /lidar_node motor.ki 0.004
```
- Set `motor.initial_duty` to the duty it settles at, so that it starts near the target.

## Credits and thanks to

[https://github.com/Roborock-OpenSource/Cullinan.git](https://github.com/Roborock-OpenSource/Cullinan.git)
[https://github.com/kaiaai/lds2d](https://github.com/kaiaai/lds2d.giti)
[https://github.com/n1kn4x/xv11_lidar_python](https://github.com/n1kn4x/xv11_lidar_python.git)

