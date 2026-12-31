# XiaomiLidar_cpp

ROS 2 driver for Xiaomi LDS01RR / LDS02RR and Neato XV11 lidars. It publishes the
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

The default backend uses the kernel's hardware PWM. Enable it for your board (usually a
device tree overlay), check that `/sys/class/pwm/pwmchip*` exists, and set `pwm.chip`
and `pwm.channel`. The user running the node needs write access to those files.

The node turns the PWM off when it exits. If it is killed with `kill -9`, the kernel
keeps the last duty and the motor keeps turning.

## Using another PWM library

1. Implement the interface in `pwm_output.h`:

   ```cpp
   class MyPwm : public XiaomiLidar_cpp::PwmOutput {
   public:
       explicit MyPwm(int pin);
       ~MyPwm() override { stop(); }
       void start(double frequency_hz) override;  // output on, 0 % duty
       void set_duty(double duty) override;       // 0.0 to 1.0
       void stop() noexcept override;             // output off
   };
   ```

2. Add a branch to `make_pwm()` in `main.cpp`:

   ```cpp
   if (backend == "mypwm") {
       return std::make_unique<MyPwm>(static_cast<int>(node.declare_parameter<int>("pwm.pin", 18)));
   }
   ```

3. Add the source file and library to `CMakeLists.txt`, and set `pwm.backend: mypwm`.

## Tuning

Plot `lidar/rpm` and `lidar/pwm_duty` (for example with `rqt_plot`) and change gains live:

```bash
ros2 param set /lidar_node motor.ki 0.004
```

- Speed oscillates: lower `kp`, then `ki`.
- Slow to reach the target: raise `ki`.
- Set `motor.initial_duty` to the duty it settles at, so that it starts near the target.
- Leave `kd` at 0 unless you have a reason; it amplifies noise.
