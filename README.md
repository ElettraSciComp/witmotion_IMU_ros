# [Witmotion IMU sensor driver for ROS](https://wiki.ros.org/witmotion_ros)
[![ROS1 CI](https://github.com/ElettraSciComp/witmotion_IMU_ros/actions/workflows/main.yml/badge.svg)](https://github.com/ElettraSciComp/witmotion_IMU_ros/actions/workflows/main.yml)
|`focal-source`|`focal-amd64`|`focal-armhf`|`focal-arm64`|`dev`|`doc`|
|--------------|-------------|-------------|-------------|-----|-----|
|[![focal-source](http://build.ros.org/buildStatus/icon?job=Nsrc_uF__witmotion_ros__ubuntu_focal__source)](https://build.ros.org/view/Nsrc_uF/job/Nsrc_uF__witmotion_ros__ubuntu_focal__source)|[![focal-amd64](http://build.ros.org/buildStatus/icon?job=Nbin_uF64__witmotion_ros__ubuntu_focal_amd64__binary)](https://build.ros.org/view/Nbin_uF64/job/Nbin_uF64__witmotion_ros__ubuntu_focal_amd64__binary)|[![focal-armhf](http://build.ros.org/buildStatus/icon?job=Nbin_ufhf_uFhf__witmotion_ros__ubuntu_focal_armhf__binary)](https://build.ros.org/view/Nbin_ufhf_uFhf/job/Nbin_ufhf_uFhf__witmotion_ros__ubuntu_focal_armhf__binary)|[![focal-arm64](http://build.ros.org/buildStatus/icon?job=Nbin_ufv8_uFv8__witmotion_ros__ubuntu_focal_arm64__binary)](https://build.ros.org/view/Nbin_ufv8_uFv8/job/Nbin_ufv8_uFv8__witmotion_ros__ubuntu_focal_arm64__binary)|[![dev](http://build.ros.org/buildStatus/icon?job=Ndev__witmotion_ros-release__ubuntu_focal_amd64)](https://build.ros.org/view/Ndev/job/Ndev__witmotion_ros-release__ubuntu_focal_amd64)|[![doc](http://build.ros.org/buildStatus/icon?job=Ndoc__witmotion_ros-release__ubuntu_focal_amd64)](https://build.ros.org/view/Ndoc/job/Ndoc__witmotion_ros-release__ubuntu_focal_amd64)|

`witmotion_ros` module implements a ROS 1 wrapper for [Witmotion IMU](https://github.com/ElettraSciComp/witmotion_IMU_QT) driver library. It reads the data from the family of TTL-compatible inertial pose estimation units (IMUs) manufactured by [WitMotion Shenzhen Co.,Ltd](https://www.wit-motion.com) publishing the information in ROS-native way using [`sensor_msgs`](http://wiki.ros.org/sensor_msgs) and [`std_msgs`](http://wiki.ros.org/std_msgs) message definition packages. The module is focused on read-only access, so calibration and bias regulation functions are implemented in the underlying library. Port access model is implemented in monopolistic way acccording to UNIX specification, so only one instance of the module can be executed for the dedicated virtual device.

## Datasheets and official documentation
The module is developed according to the specifications released by Witmotion, the presented snapshot has download date is 23.02.2022. The official website https://wiki.wit-motion.com is not always accessible, so the PDF snapshots are placed under [IPFS web directory](https://bafybeie4dvr3mjax4f2qbf25etizzfkofpepffvpx5nejcx6bu6g53kcji.ipfs.twdragon.net/).

## ROS2 branch
The ROS2 compatible implementation of the driver is WIP under [`ros2`](https://github.com/ElettraSciComp/witmotion_IMU_ros/tree/ros2) branch. The initial migration made by [`@fllay`](https://github.com/fllay) (pull request [#12](https://github.com/ElettraSciComp/witmotion_IMU_ros/pull/12)).

### Marking ROS2-related issues and pull requests
The contributors are strongly encouraged to mark the names of their ROS2-related issues and pull requests with `[ROS2]` prefix.

## Installation

### Prerequisites
The package requires QtSerialPort development package from Qt 5.2+
```sh
sudo apt-get install libqt5serialport5-dev
```

### Building
```sh
cd catkin_ws
git clone --recursive https://github.com/ElettraSciComp/witmotion_IMU_ros.git src/witmotion_ros
catkin_make
```
If compilation fails, first check the directory `src/witmotion_ros/witmotion-uart-qt`. If it is empty, the recursive clone failed, and you should manually clone the underlying library from the repository https://github.com/ElettraSciComp/witmotion_IMU_QT into this directory. **IMPORTANT!** Please beware of the directory name, the `CMakeLists` file refers exactly to the name `witmotion-uart-qt` specified in the target import section.


## Usage
```sh
roslaunch witmotion_ros witmotion.launch
```

## Configuration
Configuration of the node is done by default via the configuration YAML file [`config.yml`](./config/config.yml). But it also can be done using [`roslaunch` XML syntax](https://wiki.ros.org/roslaunch/XML) under the node's internal namespace. The single value measurements, like pressure and temperature, are enabled for the linear calibration because there can be differences in decoding coefficients between the sensors (proven for WT31N and JY901B sensors).

### Parameters
- `port` - the virtual kernel device name for a port, `ttyUSB0` by default
- `baud_rate` - port rate value to be used by the library for opening the port, _9600 baud_ by default
- `polling_interval` - the sensor polling interval in milliseconds. If this parameter is omitted, the default value is set up by the library (50 ms).
- `timeout_ms` - the sensor timeout period in milliseconds.  If no data is received from the sensor after this period, then an error is raised and the node terminates. If this parameter is omitted, a default value of 3 times the polling interval is used.  If this parameter is zero, the timeout check is disabled.
- `restart_service_name` - the service name used to restart the sensor connection after an error.
- `imu_publisher:`
    - `topic_name` - the topic name for IMU data publisher, `imu` in the node's namespace by default
    - `frame_id` - IMU message header [frame ID](https://wiki.ros.org/tf)
    - `use_native_orientation` - instructs the node to use the native quaternion orientation measurement from the sensor instead of synthesized from Euler angles. **NOTE**: if this setting is enabled bu the sensor does not produce orientation in the quaternion format, the IMU message will never be published!
    - `measurements` - every measurement in IMU message data pack can be enabled or disabled. If the measurement is disabled, the corresponding covariance matrix is set to begin from `-1` as it is described in the [message definition](https://docs.ros.org/en/lunar/api/sensor_msgs/html/msg/Imu.html).
        - `acceleration`
            - `enabled`
            - `covariance` - row-major matrix 3x3, all zeros for unknown covariation
        - `angular_velocity`
            - `enabled`
            - `covariance` - row-major matrix 3x3, all zeros for unknown covariation
        - `orientation`
            - `enabled`
            - `covariance` - row-major matrix 3x3, all zeros for unknown covariation
- `temperature_publisher`
    - `enabled` - enable or disable temperature measurement extraction
    - `topic_name` - the topic name for publishing temperature data
    - `frame_id` - message header frame ID
    - `from_message` - the message type string to determine from which type of Witmotion measurement message the temperature data should be extracted (please refer to the original documentation for detailed description). The possible values are: `acceleration`, `angular_vel`, `orientation` or `magnetometer`.
    - `variance` - the constant variance, if applicable, otherwise 0
    - `coefficient` - linear calibration multiplier, 1.0 by default
    - `addition` - linear calibration addendum, 0 by default
- `magnetometer_publisher`
    - `enabled` - enable or disable magnetometer measurement extraction
    - `topic_name` - the topic name for publishing the data
    - `frame_id` - message header frame ID
    - `coefficient` - linear calibration multiplier, 1.0 by default
    - `addition` - linear calibration addendum, 0 by default
    - `covariance` - row-major matrix 3x3, all zeros for unknown covariation
- `barometer_publisher`
    - `enabled` - enable or disable barometer measurement extraction
    - `topic_name` - the topic name for publishing the data
    - `frame_id` - message header frame ID
    - `coefficient` - linear calibration multiplier, 1.0 by default
    - `addition` - linear calibration addendum, 0 by default
    - `variance` - the constant variance, if applicable, otherwise 0
- `altimeter_publisher`
    - `enabled` - enable or disable altitude measurement extraction
    - `topic_name` - the topic name for publishing the data
    - `coefficient` - linear calibration multiplier, 1.0 by default
    - `addition` - linear calibration addendum, 0 by default
- `orientation_publisher`
    - `enabled` - enable or disable orientation measurement extraction
    - `topic_name` - the topic name for publishing the data
- `gps_publisher`
    - `enabled` - enables/disables all GPS receiver measurements extraction
    - `navsat_fix_frame_id` - frame ID for GPS fixed position publisher
    - `navsat_fix_topic_name` - topic name for GPS fixed position publisher
    - `navsat_altitude_topic_name` - topic name for GPS altitude publisher
    - `navsat_satellites_topic_name` - topic name for GPS active satellites number publisher
    - `navsat_variance_topic_name` - topic name for GPS diagonal variance publisher
    - `ground_speed_topic_name` - topic name for GPS ground speed publisher
- `rtc_publisher`
    - `enabled` - enables/disables realtime clock information decoder
    - `topic_name` - topic name for realtime clock publisher
    - `presync` - instructs the node to perform an attempt to pre-synchronize sensor's internal realtime clock

## Overview

![width="100%"](doc/witmotion.jpg)

This package implements a ROS 1 wrapper for
[Witmotion IMU driver library](https://github.com/ElettraSciComp/witmotion_IMU_QT).
It reads the data from the family of TTL-compatible inertial pose
estimation units (IMUs) manufactured by
[WitMotion Shenzhen Co.,Ltd](https://www.wit-motion.com) publishing the
information in a ROS-native way using
[sensor_msgs](https://index.ros.org/p/sensor_msgs),
[geometry_msgs](https://index.ros.org/p/geometry_msgs) and
[std_msgs](https://index.ros.org/p/std_msgs) message definition
packages. The port access model is implemented in a monopolistic way
according to UNIX specifications, so only one instance of the module can
be executed for the dedicated virtual device. The library allows
programming of any control over the Witmotion sensors. There is native
support for baud rates up to 115200 baud, and polling frequencies up to
200 Hz. Please refer to the
[example controller application](https://github.com/ElettraSciComp/witmotion_IMU_QT/blob/main/src/wt31n-control.cpp)
to learn how to program a sensor that is not supported now.

- **Package** URL: <https://github.com/ElettraSciComp/witmotion_IMU_ros>
- **Underlying library** URL:
  <https://github.com/ElettraSciComp/witmotion_IMU_QT>
- **Online autogenerated documentation** URL:
  <https://elettrascicomp.github.io/witmotion_IMU_QT>

The package was developed under Remotization and Robotization Initiative
at [Elettra Sincrotrone Trieste](https://www.elettra.eu) by the members
of the ICT Group.

## Installation



```
sudo apt install ros-${ROS_DISTRO}-witmotion-ros
```



## Supported/tested Devices

The initial tests of the module were done using the following Witmotion
sensor devices:

- **WT31N 3-Axis Accelerometer/Gyroscope**(Linear accelerations + 2-axis
  Euler angles gravity tracking) - tested on baud rates 9600 and 115200
  baud, polling frequencies up to 100 Hz.
- **JY901B 9-Axis Combined IMU/Magnetometer/Altimeter** (Linear
  accelerations, angular velocities, Euler angles, magnetic field,
  barometry, altitude)
- **WT901 9-Axis Combined Open Circuit IMU/Magnetometer** (Linear
  accelerations, angular velocities, Euler angles, magnetic field) -
  tested on baud rates from 2400 to 115200 baud, polling frequencies up
  to 150 Hz.



```wiki
The polling frequency of 200 Hz declared by Witmotion is actually a packet drop frequency which is slightly higher than the maximal possible measurement frequency.
```



### Community-driven tests

- **HWT905 TTL 9-Axis IP67 Enclosed Combined
  IMU/Magnetometer/Altimeter/Inclinometer** (Linear accelerations,
  angular velocities, Euler angles, magnetic field, barometry, altitude,
  calibrated native quaternion), equipped with original USB
  transceiver - tested by
  [Vincent Foucault](https://github.com/ElettraSciComp/witmotion_IMU_ros/issues/16#issuecomment-1369213640)
  on 115200 baud, measurement frequencies from 10 up to 200 Hz and
  polling frequencies up to 100 Hz.
- **WTGAHRS1 TTL 10-Axis IP-54-Enclosed Combined
  IMU/Magnetometer/Altimeter/Barometer/Inclinometer/GPS receiver** -
  tested (also as a GPS receiver) by
  [Qing Joe Wong](https://github.com/ElettraSciComp/witmotion_IMU_ros/issues/16#issuecomment-1552572309)
  on baudrates from 4800 to 230400 baud, polling frequencies up to 200
  Hz.

### Actual bandwidth and measurement frequencies

According to the official Witmotion
[command table](https://bafybeie4dvr3mjax4f2qbf25etizzfkofpepffvpx5nejcx6bu6g53kcji.ipfs.dweb.link/Witmotion%209-axis%20IMU%20special%20commands.pdf),
the available bandwidth values and connected measurement frequencies are
the following:

  -- --------------------------- -- -------------------- -- ------ -- ------ -- ------ -- ------ -- ------ -- ------ -- ------- --
     **Measurement frequency**      256 (if supported)      184       94        44        21        10        5         *Hz*    
     **ID value**                   0x00                    0x01      0x02      0x03      0x04      0x05      0x06      *HEX*   
  -- --------------------------- -- -------------------- -- ------ -- ------ -- ------ -- ------ -- ------ -- ------ -- ------- --

## Datasheets and official documentation

The module is developed according to the specifications released by
Witmotion, the presented snapshot has a download date is 23.02.2022. The
official website <https://wiki.wit-motion.com> is not always accessible,
so the PDF snapshots are placed under
[IPFS web directory](https://bafybeie4dvr3mjax4f2qbf25etizzfkofpepffvpx5nejcx6bu6g53kcji.ipfs.dweb.link):

- [JY901 9-Axis Combined IMU/Magnetometer/Altimeter Sensor](https://bafybeie4dvr3mjax4f2qbf25etizzfkofpepffvpx5nejcx6bu6g53kcji.ipfs.dweb.link/Witmotion%20JY901%20Datasheet.pdf)
- [WT61C 3-Axis Combined Accelerometer/Gyroscope Sensor](https://bafybeie4dvr3mjax4f2qbf25etizzfkofpepffvpx5nejcx6bu6g53kcji.ipfs.dweb.link/Witmotion%20WT61C%20Datasheet.pdf)
- [WT31N 3-Axis Accelerometer/Gyroscope Sensor](https://bafybeie4dvr3mjax4f2qbf25etizzfkofpepffvpx5nejcx6bu6g53kcji.ipfs.dweb.link/Witmotion%20WT31N%20Datasheet.pdf)
- [WT901C 9-Axis Enclosed Inclinometer Sensor](https://bafybeie4dvr3mjax4f2qbf25etizzfkofpepffvpx5nejcx6bu6g53kcji.ipfs.dweb.link/Witmotion%20WT901C%20Datasheet.pdf)
- [WT901 9-Axis Open Circuit Inclinometer/Magnetometer Sensor](https://bafybeie4dvr3mjax4f2qbf25etizzfkofpepffvpx5nejcx6bu6g53kcji.ipfs.dweb.link/Witmotion%20WT901%20Datasheet.pdf)
- [WT931N 9-Axis Inclinometer Sensor](https://bafybeie4dvr3mjax4f2qbf25etizzfkofpepffvpx5nejcx6bu6g53kcji.ipfs.dweb.link/Witmotion%20WT931N%20Datasheet.pdf)
- [HWT905 RS232/TTL 9-Axis IP67-Enclosed Combined IMU/Magnetometer/Altimeter/Inclinometer](https://bafybeie4dvr3mjax4f2qbf25etizzfkofpepffvpx5nejcx6bu6g53kcji.ipfs.dweb.link/Witmotion%20HWT905%20RS232%20Datasheet.pdf)
- [WTGAHRS1 TTL 10-Axis IP-54-Enclosed Combined IMU/Magnetometer/Altimeter/Barometer/Inclinometer/GPS receiver](https://bafybeie4dvr3mjax4f2qbf25etizzfkofpepffvpx5nejcx6bu6g53kcji.ipfs.dweb.link/Witmotion%20WTGAHRS1%20Datasheet.pdf)

As additional material, there is the
[command table](https://bafybeie4dvr3mjax4f2qbf25etizzfkofpepffvpx5nejcx6bu6g53kcji.ipfs.dweb.link/Witmotion%209-axis%20IMU%20special%20commands.pdf),
consisting of the list of special commands used to configure 9XX series
of sensors.

## Published message types

The module published the following message types (once the incoming data
is available from the sensor, all the topic names and publisher
availability are configurable):

- [sensor_msgs/msg/Imu](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/Imu.html)
  for accelerometer/gyroscope data
- [sensor_msgs/msg/Temperature](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/Temperature.html)
  for thermal observation
- [sensor_msgs/msg/MagneticField](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/MagneticField.html)
  for magnetometer data
- [sensor_msgs/msg/FluidPressure](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/FluidPressure.html)
  for barometer output
- [std_msgs/msg/Float64](https://docs.ros.org/en/rolling/p/std_msgs/msg/Float64.html)
  for altimeter output
- [geometry_msgs/msg/Quaternion](https://docs.ros.org/en/rolling/p/geometry_msgs/msg/Quaternion.html)
  for orientation output
- [sensor_msgs/msg/NavSatFix](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/NavSatFix.html)
  for GPS position output
- [geometry_msgs/msg/Twist](https://docs.ros.org/en/rolling/p/geometry_msgs/msg/Twist.html)
  for GPS ground speed output
- [geometry_msgs/msg/Vector3](https://docs.ros.org/en/rolling/p/geometry_msgs/msg/Vector3.html)
  for GPS accuracy (diagonal covariance) output
- [std_msgs/msg/UInt32](https://docs.ros.org/en/rolling/p/std_msgs/msg/UInt32.html)
  for GPS active satellite IDs counter messages
- [std_msgs/msg/Float32](https://docs.ros.org/en/rolling/p/std_msgs/msg/Float32.html)
  for GPS altitude output
- [rosgraph_msgs/msg/Clock](https://docs.ros.org/en/rolling/p/rosgraph_msgs/msg/Clock.html)
  for realtime clock output

## Nodes



```wiki
All the topic names listed here are '''configurable'''. The general rule is the following: the topic name is taken from the configuration parameter naming the corresponding '''publisher''': `<measurement-name>_publisher/topic_name`. One can adjust the topic names using a config file. Also, all publishers of the node except IMU, orientation and GPS publishers, are ready for '''linear calibration''' because there can be differences in decoding coefficients between the sensors (proven for WT31N and JY901B sensors). To set the linear calibration for a publisher, use ''coefficient'' and ''addition'' parameters in the dedicated configuration namespace (see the [[https://github.com/ElettraSciComp/witmotion_IMU_ros/blob/main/config/config.yml|sample config file]]).
```



### witmotion_imu

Opens a serial port to read data from Witmotion sensor.

#### Published Topics

- `imu`
  ([sensor_msgs/msg/Imu](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/Imu.html)):
  IMU measurement output.
- `temperature`
  ([sensor_msgs/msg/Temperature](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/Temperature.html)):
  Temperature observation.
- `magnetometer`
  ([sensor_msgs/msg/MagneticField](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/MagneticField.html)):
  Magnetometer output.
- `barometer`
  ([sensor_msgs/msg/FluidPressure](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/FluidPressure.html)):
  Athmospheric pressure.
- `altitude`
  ([std_msgs/msg/Float64](https://docs.ros.org/en/rolling/p/std_msgs/msg/Float64.html)):
  Geographic altitude.
- `orientation`
  ([geometry_msgs/msg/Quaternion](https://docs.ros.org/en/rolling/p/geometry_msgs/msg/Quaternion.html)):
  Raw orientation.
- `gps`
  ([sensor_msgs/msg/NavSatFix](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/NavSatFix.html)):
  GPS fix position.
- `gps_altitude`
  ([std_msgs/msg/Float32](https://docs.ros.org/en/rolling/p/std_msgs/msg/Float32.html)):
  GPS altimeter.
- `gps_satellites`
  ([std_msgs/msg/UInt32](https://docs.ros.org/en/rolling/p/std_msgs/msg/UInt32.html)):
  Number of the GPS active satellite IDs.
- `gps_variance`
  ([geometry_msgs/msg/Vector3](https://docs.ros.org/en/rolling/p/geometry_msgs/msg/Vector3.html)):
  GPS position variance vector (ENU orientation).
- `gps_ground_speed`
  ([geometry_msgs/msg/Twist](https://docs.ros.org/en/rolling/p/geometry_msgs/msg/Twist.html)):
  GPS ground speed.
- `witmotion_clock`
  ([rosgraph_msgs/msg/Clock](https://docs.ros.org/en/rolling/p/rosgraph_msgs/msg/Clock.html)):
  Realtime clock information provided by the sensor (if available).

#### Services

- `restart_imu`
  ([std_srvs/srv/Empty](https://docs.ros.org/en/rolling/p/std_srvs/srv/Empty.html)):
  Call this service to restart the UART kernel bridge after sensor error
  is occurred.

#### Parameters

- `restart_service_name` (`string`, default: `/restart_imu`): Service
  name to advertise the after-error-restart function.
- `port` (`string`, default: `ttyUSB0`): The virtual kernel device name
  for a serial port.
- `baud_rate` (`integer`, default: `9600`): Port rate value to be used
  by the library for opening the port.
- `polling_interval` (`integer`, default: `50`): The sensor polling
  interval in milliseconds. If this parameter is omitted, the default
  value is set up by the library (50 ms).
- `timeout_ms` (`integer`, default: `50`): Sensor timeout period in
  milliseconds. If no data is received from the sensor after this
  period, then an error is raised and the node terminates. If this
  parameter is omitted, a default value of 3 times the polling interval
  is used. If this parameter is zero, the timeout check is disabled.
- `imu_publisher/topic_name` (`string`, default: `/imu`): Topic name for
  IMU data publisher.
- `imu_publisher/frame_id` (`string`, default: `imu`): IMU message
  header frame.
- `imu_publisher/use_native_orientation` (`bool`, default: `false`):
  Instructs the node to use the native quaternion orientation
  measurement from the sensor instead of the one synthesized from Euler
  angles.
- `imu_publisher/measurements` (`group`): Includes presence control for
  IMU components: *acceleration*, *angular_velocity*, *orientation*.
  Every component includes *enabled* flag and row-major 3x3 matrix
  defining *covariance* (see the
  [sample config file](https://github.com/ElettraSciComp/witmotion_IMU_ros/blob/main/config/config.yml))
- `temperature_publisher/topic_name` (`string`, default:
  `/temperature`): Temperature topic name.
- `temperature_publisher/frame_id` (`string`, default: `base_link`):
  Temperature message header frame.
- `temperature_publisher/enabled` (`bool`, default: `true`):
  Enables/disables temperature measurement extraction.
- `temperature_publisher/from_message` (`string`, default:
  `acceleration`): Message type string to determine from which type of
  Witmotion measurement message the temperature data should be extracted
  (please refer to the original documentation for a detailed
  description). The possible values are: *acceleration*, *angular_vel*,
  *orientation* or *magnetometer*.
- `temperature_publisher/variance` (`float`, default: `0`): Constant
  variance, if applicable, otherwise 0.
- `magnetometer_publisher/topic_name` (`string`, default:
  `/magnetometer`): Magnetometer topic name.
- `magnetometer_publisher/frame_id` (`string`, default: `base_link`):
  Magnetometer message header frame.
- `magnetometer_publisher/enabled` (`bool`, default: `true`):
  Enables/disables magnetic measurement extraction.
- `magnetometer_publisher/covariance` (`Row-major matrix 3x3`): Static
  covariance, all zeros for unknown
- `barometer_publisher/enabled` (`bool`, default: `true`):
  Enables/disables barometer measurement extraction.
- `barometer_publisher/variance` (`float`, default: `0`): Constant
  variance, if applicable, otherwise 0.
- `barometer_publisher/frame_id` (`string`, default: `base_link`):
  Pressure message header frame.
- `barometer_publisher/topic_name` (`string`, default: `/barometer`):
  Barometer topic name.
- `altimeter_publisher/enabled` (`bool`, default: `true`):
  Enables/disables altimeter measurement extraction.
- `altimeter_publisher/topic_name` (`string`, default: `/altimeter`):
  Altimeter topic name.
- `orientation_publisher/topic_name` (`string`, default:
  `/orientation`): Orientation topic name.
- `orientation_publisher/enabled` (`bool`, default: `false`):
  Enables/disables orientation measurement extraction.
- `gps_publisher/enabled` (`bool`, default: `false`): Enables/disables
  **all** GPS receiver measurements extraction.
- `gps_publisher/navsat_fix_frame_id` (`string`, default: `world`):
  Frame ID for GPS fixed position publisher.
- `gps_publisher/navsat_fix_topic_name` (`string`, default: `/gps`):
  Topic name for GPS fixed position publisher.
- `gps_publisher/navsat_altitude_topic_name` (`string`, default:
  `/gps_altitude`): Topic name for GPS altitude publisher.
- `gps_publisher/navsat_satellites_topic_name` (`string`, default:
  `/gps_satellites`): Topic name for GPS active satellites number
  publisher.
- `gps_publisher/navsat_variance_topic_name` (`string`, default:
  `/gps_variance`): Topic name for GPS diagonal variance publisher.
- `gps_publisher/ground_speed_topic_name` (`string`, default:
  `/gps_ground_speed`): Topic name for GPS ground speed publisher.
- `rtc_publisher/enabled` (`bool`, default: `false`): Enables/disables
  realtime clock decoder/publisher.
- `rtc_publisher/topic_name` (`string`, default: `/witmotion_clock`):
  Topic name for realtime clock information publisher.
- `rtc_publisher/presync` (`bool`, default: `true`): Instructs the node
  to perform an attempt to pre-synchronize the sensor's internal
  realtime clock.

## Report a Bug

- **ROS driver** -
- **Underlying library** -

## Usage of controller applications

The underlying library is shipped with a
[set of controller applications](https://elettrascicomp.github.io/witmotion_IMU_QT/da/dec/unified_applications.html).
They allow the users to set up sensors' internal parameters and specify
output data. These applications could be run using *rosrun*. Here only
the brief list and set of usage examples is presented. Please refer to
the
[underlying library documentation](https://elettrascicomp.github.io/witmotion_IMU_QT)
for a detailed description of controller applications and their options.

#### Message Enumerator

This application enumerates and catalogizes all messages emitted by the
sensor once they comply with Witmotion 11-byte serial protocol. Use this
[message_enumerator](https://elettrascicomp.github.io/witmotion_IMU_QT/da/dec/unified_applications.html#message_enumerator)
to determine the desired baudrate, port and exact message set your
sensor produces. The following example demonstrates the running of
enumeration from */dev/ttyUSB0* port on 115200 baud with a polling
interval of 10 ms. 

```
rosrun witmotion_ros message-enumerator -d ttyUSB0 -b 115200 -p 10
```



## Troubleshooting

Please refer to the dedicated
[Troubleshooting](#troubleshooting-1) wiki
page.

## Citation

### ROS module

**DOI**: 10.5281/zenodo.7682518

#### Modern BibTeX



```
@software{witmotion_ros_2023,
  author       = {Vukolov, Andrey and Kitagawa, Shingo and ElettraSciComp and
                  Baskara and
                  zacharykratochvil},
  title        = {{ElettraSciComp/witmotion\_IMU\_ros: Version 1.2.27}},
  month        = August,
  year         = 2023,
  publisher    = {Zenodo},
  version      = {1.2.27},
  doi          = {10.5281/zenodo.7682518},
  url          = {https://doi.org/10.5281/zenodo.7682518}
}
```



#### Plain BibTeX



```
@misc{witmotion_ros_2023,
  author       = {Vukolov, Andrey and Kitagawa, Shingo and ElettraSciComp and
                  Baskara and
                  zacharykratochvil},
  title        = {{ElettraSciComp/witmotion\_IMU\_ros: Version 1.2.27}},
  year         = 2023,
  publisher    = {Zenodo},
  doi          = {10.5281/zenodo.7682518},
  howpublished = {Github Releases \url{https://github.com/ElettraSciComp/witmotion_IMU_ros/tree/1.2.27}}
}
```



### Library

**DOI**: 10.5281/zenodo.7017118

#### Modern BibTeX



```
@software{andrei_vukolov_2022_7017118,
  author       = {Vukolov, Andrey},
  title        = {ElettraSciComp/witmotion\_IMU\_QT: Version 0.9.17},
  month        = August,
  year         = 2022,
  publisher    = {Zenodo},
  version      = {v0.9.17-alpha},
  doi          = {10.5281/zenodo.7017118},
  url          = {https://doi.org/10.5281/zenodo.7017118}
}
```



#### Plain BibTeX



```
@misc{andrei_vukolov_2022_7017118,
  author       = {Vukolov, Andrey},
  title        = {ElettraSciComp/witmotion\_IMU\_QT: Version 0.9.17},
  year         = 2022,
  publisher    = {Zenodo},
  doi          = {10.5281/zenodo.7017118},
  howpublished = {Github Releases \url{https://github.com/ElettraSciComp/witmotion_IMU_QT/releases/tag/v0.9.17-alpha}}
}
```

## Troubleshooting

### Message builder setup

If the node does not publish any IMU information, ensure at first that
you set up **enabled** parameters properly for all the inertial
measurements your sensor actually provides! Otherwise, the IMU data pack
will never be considered complete and the node will not publish on the
*imu* topic. If, for example, the WT31N sensor does not provide angular
velocities, set the *enabled* parameter in the
*imu_publisher/measurements/angular_velocity* config file section to
**false**.

### Absence of quaternion orientation output

If *imu_publisher/use_native_orientation* parameter is set to **true**
and the sensor does not provide orientation information in native
quaternion format, the IMU information will *never* be published, as it
is demonstrated in
[this issue](https://github.com/ElettraSciComp/witmotion_IMU_ros/issues/19#issuecomment-1327865456).
If the native quaternion is required, enable it in the sensor's
internal settings using the controller application.

### Polling interval crash

If you see a lot of messages like *QSocketNotifier: Invalid socket <N>
and type 'read', disabling\...*, check the value of the
**polling_interval** parameter. These messages appear when the polling
interval is too small (usually less than 20 ms), and it is not enough
for the kernel port driver to become ready for accumulating data.

### Locked configuration registers

On some Witmotion sensors from the 9xx series, the configuration
registers are "locked". These sensors require unlocking for every
reconfiguration session, so the special command should be sent before
any other configuration packet to let it work. According to the
[document](https://drive.google.com/file/d/1fVVwEexoAw2FlnFOt6xPmLsHk6bXjJnV/view?usp=sharing)
shared by Witmotion by request, the binary formulation of the command
that should be sent to "unlock" the configuration registers is the
following (5 bytes should be sent via UART channel): 0xFF 0xAA 0x69 0x88
0xB5

### Non-standard baudrates

The baud rates over 256000 baud are considered non-standard and they are
not supported officially by the underlying Qt backend. However, the
official Windows controller application by Witmotion
[allows to set up the baudrate to values up to 921600 baud](https://github.com/ElettraSciComp/witmotion_IMU_ros/issues/20#issuecomment-1369174406).
If this was occasionally done, and the node cannot connect to the
sensor, the user is strongly advised to reduce the baud rate via the
same Windows controller application to 115200 baud and then try to run
the node again.

### Distinguish between several identical USB devices

This case usually happens when several sensors (not always they are
identical themselves) are connected to the same machine via identical
USB-to-serial adaptors. Linux kernel does not have ID persistence policy
when the USB devices are enumerated during the boot, so the referral
paths like `/dev/ttyUSB0`, `/dev/ttyUSB1` may easily change on the
next boot when the identical device is connected to the same machine on
the different USB port, despite the physical ports themselves are never
changed.

To distinguish between such devices there are several ways to do. The
most convenient way is to find a detailed description of the USB
connection the device has through `udevadm`: 

```
lsusb
udevadm info -a -n /dev/<DEVICE> | grep -e '{serial}'
```


The output will include a list of vendor IDs, product IDs and the serial
numbers assigned to the device. Repeating this for all the devices
connected to the machine, the different serial numbers would be
revealed. Then the `udev` rules list could be created as something
like this: 

```
SUBSYSTEM=="tty", ATTRS{idVendor}=="<VendorID>", ATTRS{idProduct}=="<ProductID>", ATTRS{serial}=="<SerialNumber>", SYMLINK+="device_name"
```

 This will create the dedicated
virtual file with the name `/dev/device_name` persistent for the
device with the mentioned `SerialNumber`. However, some cheap devices
(especially, USB-RS232 adaptors) do not have identical serial numbers,
so this approach is not always usable.

------------------------------------------------------------------------

The second approach is to examine the USB bus ID assigned to the device:


```
lsusb -tvv
```

 This will show the tree of USB bus connections
with paths assigned in `/dev/bus` and `/sys/bus` namespaces. Then it
is possible to access the device directly by the listed path.

------------------------------------------------------------------------

The third approach is to examine the driver subsystem name to
distinguish the devices by a unique name. To do that, examine the
`/dev` directory for subdirectories created by the driver, like, for
example, `serial/` for TTY devices, or `v4l/` for web cameras. Then
enter the subdirectory to access the device by its persistent ID, like
this: 

```
/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_919E375F-video-index0
```





```wiki
The approaches described here are '''not portable!'''

All the described approaches described here to distinguish between several identical USB devices are not portable. Usage of them makes the setup always machine-specific. Please thoroughly revise your setup and enumerate your devices correctly to avoid changing IDs and indices!
```
