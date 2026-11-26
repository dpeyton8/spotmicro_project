# Full SpotMicro ESP32/PCA9685 serial firmware

Open `full_robot_esp32_bridge.ino` in Arduino IDE, select the ESP32 board and
port, and install Adafruit's **PWM Servo Driver Library** (and **Adafruit
BusIO** if prompted). The sketch expects a PCA9685 at I2C address `0x40`,
connected to ESP32 SDA GPIO 21 and SCL GPIO 22.

The Serial Monitor uses **115200 baud** and a newline line ending. Commands:

```text
set <channel> <microseconds>
center <channel>
off <channel>
offall
channels
help
```

All 12 outputs start OFF. The accepted `500..2500 us` range is a broad
commissioning envelope, not a verified mechanical or electrical limit. Verify
each servo's safe pulse limits on the actual robot before assembled motion.

The PCA9685 channel order follows `spot_micro_motion_cmd.yaml`. Cometyang servo
numbers are one-based; PCA9685 output channels are zero-based:

| PCA9685 channel | Servo | Joint |
| ---: | --- | --- |
| 0 | RF_3 | Right-front knee |
| 1 | RF_2 | Right-front hip |
| 2 | RF_1 | Right-front shoulder |
| 3 | RB_3 | Right-back knee |
| 4 | RB_2 | Right-back hip |
| 5 | RB_1 | Right-back shoulder |
| 6 | LB_3 | Left-back knee |
| 7 | LB_2 | Left-back hip |
| 8 | LB_1 | Left-back shoulder |
| 9 | LF_3 | Left-front knee |
| 10 | LF_2 | Left-front hip |
| 11 | LF_1 | Left-front shoulder |

This is the ESP32 serial receiver firmware. A ROS 2 host-side bridge that
forwards Cometyang commands to this sketch is separate; the one-leg bridge
currently supports only three outputs.
