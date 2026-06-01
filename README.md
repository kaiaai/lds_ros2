# lds_ros2

A small **ROS 2** driver that reads a 2D LiDAR straight from a **Raspberry Pi**
serial port and publishes [`sensor_msgs/LaserScan`](https://docs.ros.org/en/jazzy/p/sensor_msgs/interfaces/msg/LaserScan.html)
— no microcontroller in the middle. One node, one parameter file per LiDAR.

Supported today:

| Model | Motor | Default baud | Notes |
|---|---|---|---|
| **LDROBOT LD14P** | self-spinning; speed set over UART | 230400 | command-driven motor |
| **Xiaomi LDS02RR** | **host-driven** (Pi spins it via GPIO PWM + PID) | 115200 | Neato XV11 family |
| **3irobotix Delta-2A** | **host-driven** (GPIO PWM + PID) | 115200 | 230400 variant: set `baud: 230400` |

It reuses the packet decoders from [`kaiaai/LDS`](https://github.com/kaiaai/LDS)
(as vendored by [`kaiaai_telemetry`](https://github.com/kaiaai/kaiaai_telemetry))
and the same `LaserScan` assembly, then adds the motor control that the on-robot
ESP32 normally does — so a bare Pi can drive these LiDARs directly. It's the ROS 2
companion to the [lds2d](https://github.com/kaiaai/lds2d) Python library and the
makerspet.com LiDAR-on-a-Pi tutorials.

## How it works

```
serial bytes ──► LDS decoder ──► (angle, dist, quality) ──► LaserScan bins ──► /scan
                    ▲                                          per rotation
                    │
  motor:  LD14P → UART start/stop/speed commands on the same port
          LDS02RR / Delta-2A → GPIO PWM duty trimmed by a PID to hold the target Hz
```

The scan stream comes in over the serial RX line; for the host-driven LiDARs the
motor is spun over a **separate GPIO PWM pin**, so reading and spinning happen in
one process with no conflict.

## Wiring (Raspberry Pi)

LD14P (3.3 V logic, no level shifter):

| LiDAR | Pi pin | GPIO | For |
|---|---|---|---|
| 5V  | 2 / 4 | — | power |
| GND | 6 | — | power |
| TX  | 10 | GPIO15 / RXD | scan data |
| RX  | 8  | GPIO14 / TXD | motor commands |

LDS02RR / Delta-2A use the Maker's Pet adapter: LiDAR **TX → Pi GPIO15/pin 10**
(data), and **MOT_EN → Pi GPIO18/pin 12** (the PWM that spins the motor), plus 5V
and GND. See the tutorials linked at the bottom for photos and the full pinout.

### One-time Pi serial setup

On a Pi 5 free the GPIO UART from the console (details in the tutorials):

- add `enable_uart=1` and `dtparam=uart0=on` to `/boot/firmware/config.txt`
- remove `console=serial0,115200` from `/boot/firmware/cmdline.txt`
- `sudo systemctl disable --now serial-getty@ttyAMA0.service`
- add yourself to the device groups, then reboot:
  `sudo usermod -aG dialout,gpio $USER`

The GPIO UART is then `/dev/ttyAMA0` (and usually `/dev/serial0`).

## Run it with Podman (ROS 2 Jazzy)

ROS 2 doesn't need to be installed on the Pi — it runs in a container. One-time
install of rootless Podman:

```bash
sudo apt update && sudo apt install -y podman
```

Build the image and the workspace, then launch:

```bash
git clone https://github.com/kaiaai/lds_ros2 ~/lds_ros2
cd ~/lds_ros2

./docker/build.sh                      # build the ROS 2 Jazzy image (once)
./docker/run.sh colcon build           # compile the package (persists in the container)
./docker/run.sh ros2 launch lds_ros2 lds.launch.py params:=ld14p.yaml
```

`docker/run.sh` keeps a persistent container named `lds_ros2_dev`, mounts this
repo as a colcon package, and passes the serial port and GPIO chip through —
exposing the serial device inside as `/dev/serial0` (the config default) and,
under Podman, keeping your `dialout`/`gpio` group membership. It sources ROS and
the workspace overlay for you. Press **Ctrl-C** to stop (the motor is switched
off on shutdown); `./docker/run.sh down` removes the container.

Override the host devices if yours differ:

```bash
SERIAL_DEV=/dev/ttyUSB0 GPIOCHIP=/dev/gpiochip4 ./docker/run.sh ros2 launch ...
```

Prefer Docker? `CONTAINER_ENGINE=docker ./docker/build.sh` (you may need
`--privileged` or to be in the `dialout`/`gpio` groups for device access).

### The other LiDARs

```bash
# Xiaomi LDS02RR — the Pi spins the motor (needs the GPIO chip passed through)
./docker/run.sh ros2 launch lds_ros2 lds.launch.py params:=lds02rr.yaml

# 3irobotix Delta-2A
./docker/run.sh ros2 launch lds_ros2 lds.launch.py params:=delta_2a.yaml
```

### See the scan

In another terminal:

```bash
./docker/run.sh ros2 topic hz /scan         # ~5-6 Hz
./docker/run.sh ros2 topic echo /scan --no-arr   # message header / metadata
```

To view it as a radar, run **RViz2** on a desktop on the same network with the
included config (top-down, green points, Best-Effort QoS to match the publisher):

```bash
rviz2 -d $(ros2 pkg prefix lds_ros2)/share/lds_ros2/rviz/lds.rviz
```

It uses Fixed Frame `laser`; publish a transform for it if you don't already have
one, e.g. `ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id laser`.
RViz on a headless Pi needs a virtual display (Xvfb + software GL) — running it on
a networked desktop is far simpler.

## Parameters

Per-LiDAR defaults live in `config/*.yaml`. The ones you'll touch most:

| Parameter | Meaning |
|---|---|
| `model` | `LDROBOT-LD14P` / `XIAOMI-LDS02RR` / `3IROBOTIX-DELTA-2A` |
| `port`, `baud` | serial device and rate (`baud: 0` = model default) |
| `frame_id`, `topic` | `LaserScan` frame and topic (default `laser`, `scan`) |
| `scan_size` | bins per published scan (angular resolution) |
| `angle_offset_deg`, `clockwise` | orient the scan to your robot (flip `clockwise` if RViz mirrors it) |
| `range_min`, `range_max` | clamp reported range (meters) |
| `intensities` | also publish per-point signal strength |
| `mask_radius` | drop returns closer than this (meters) — hides the robot body |
| `motor.control` | let the node run the motor (set `false` to leave it alone) |
| `motor.scan_freq` | target rotation rate (Hz) |
| `motor.pwm_gpio`, `motor.pwm_freq`, `motor.gpiochip` | host-driven motor PWM (LDS02RR/Delta-2A) |
| `motor.kp`, `motor.ki`, `motor.kd` | host-driven motor PID gains (RPM domain) |

> **Pi 5 GPIO chip:** on recent kernels the 40-pin header is `/dev/gpiochip0`
> (`motor.gpiochip: 0`); on some setups it's `gpiochip4`. If motor init fails,
> try the other (`ls /dev/gpiochip*`).

## Testing status

- **Decoders + LD14P motor frames:** unit-tested with no hardware
  (`test/test_decoders.cpp`, also run by `colcon test`). The decoders are the
  same ones used in production by `kaiaai_telemetry`.
- **Host-driven motor PWM/PID (LDS02RR, Delta-2A):** ported from the
  hardware-verified `lds2d` gains; the C++ GPIO path is build-tested — verify on
  your hardware and tune `motor.*` if needed.

## Adding a LiDAR

Drop the matching host-side `lds_*.h` decoder from `kaiaai_telemetry` into `src/`,
include it and add a branch in `make_decoder()`, then add a `Profile` entry in
`lds_node.cpp`. `points()`/`LaserScan` assembly come for free.

## License

Apache License 2.0 — see [LICENSE](LICENSE).

## Tutorials

- [Connect the LD14P to a Raspberry Pi](https://makerspet.com/blog/tutorial-connect-ldrobot-ld14p-lidar-to-raspberry-pi-python/)
- [Control the LD14P motor](https://makerspet.com/blog/tutorial-control-ldrobot-ld14p-lidar-motor-raspberry-pi-python/)
- [Visualize the LD14P in a browser](https://makerspet.com/blog/tutorial-visualize-ldrobot-ld14p-lidar-raspberry-pi-python/)
- [Connect the Xiaomi LDS02RR](https://makerspet.com/blog/tutorial-connect-xiaomi-lds02rr-lidar-to-raspberry-pi-python/)
- [Connect the 3irobotix Delta-2A](https://makerspet.com/blog/tutorial-connect-3irobotix-delta-2a-lidar-to-raspberry-pi-python/)
