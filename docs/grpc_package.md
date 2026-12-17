# luci_grpc_interface

## Summary

This is the primary package used in the SDK. This package also allows for the bidirectional transfer of information between LUCI and the ROS ecosystem. This package's node allows you to read sensor data as well as send remote joystick commands to the system.

This package points at a LUCI gRPC server and operates on a multi-threaded approach which will grab all specified LUCI sensor streams then pass them through a message type conversion and then publish them on ROS topics.

You are likely to always use this node if using the LUCI SDK.

## Requirements

Only the chair pose on `/luci/odom` needs LuciCore 3.2.1 or newer. Earlier LuciCore versions do not send the pose, so `/luci/odom` is never published with them. Everything else in this package works with the LuciCore versions listed for it in the interdependency chart. See the interdependency chart in the [SDK README](https://github.com/lucimobility/luci-ros2-sdk/blob/main/README.md#luci-core-software-and-sdk-interdependency-chart) for compatible versions of the other packages.

## Use

To run a basic interface with no IR frames, you need to run `ros2 run luci_grpc_interface grpc_interface_node -a <chairs-ip-address>`

To run the node while streaming IR frames add the -f flag followed by the rate you would like.

Example of streaming at 5fps per camera `ros2 run luci_grpc_interface grpc_interface_node -a <chairs-ip-address> -f 5`

To also broadcast the `odom` to `base_link` transform on `/tf`, add the `--publish-odom-tf` flag. It is off by default.

All the flags:

|Flag|Meaning|Default|
|----|-------|-------|
|`-a`, `--host-address`|Address of the chair. Required|none|
|`-p`, `--gRPC-port`|Port of the LUCI gRPC server|`50051`|
|`-f`, `--frame-rate`|IR frame rate per camera, in frames per second. See the Notes below|`0`|
|`-l`, `--log-level`|`debug`, `info` or `error`. Any other value is treated as `info`|`info`|
|`--publish-odom-tf`|Broadcast the `odom` to `base_link` transform on `/tf`|off|

The transform can also be turned on and off while the node is running, with the `publish_odom_tf` parameter of the `/interface` node: `ros2 param set /interface publish_odom_tf true`. The flag only sets the starting value.

The node reads its command line with its own parser, so ROS arguments are not accepted. `--ros-args` stops the node with a parse error, and `-p` is the port flag, so `-p publish_odom_tf:=true` is read as the port number, not as a ROS parameter. Use `ros2 param set` instead.

## Running Modes

There are 6 ROS services set up for the user. Four of them set and remove two drive modes, which are Autonomous Remote and Shared Remote. The other two disable and enable the radar filter (see the table below).

- Autonomous Remote - This mode allows for a fully autonomous control of the chair by publishing a joystick message on the `/luci/remote_joystick` topic. The physical joystick won't stream any information and can't be used when this mode is activated. This mode can be set or removed by using `ros2 service call /luci/<set/remove>_auto_remote_input std_srvs/srv/Empty`. **Note:** While setting remote joystick, don't forget to set the input source to 1. If the input source is not set right, LUCI will disregard the command.
- Shared Remote - This mode allows for a shared autonomous control of the chair. This mode will allow the user joystick to still stream on `/luci/joystick_position` topic. This allows for a shared autonomy where the input joystick data can be used for processing and new data to control the chair can be published on the `/luci/remote_joystick` topic. This mode can be set or removed by using `ros2 service call /luci/<set/remove>_shared_remote_input std_srvs/srv/Empty`. **Note:** While setting remote joystick, don't forget to set the input source to 5. If the input source is not set right, LUCI will disregard the command.

### Notes

- The -f flag is optional and if nothing is passed in, the IR frames and the camera info will "stream" at 0 fps. You will not see the ROS topics if the flag is not set.
- The best way to see the IR frames is with foxglove. See the main LUCI SDK docs for more information.
- Camera info topic streams camera intrinsics, translations, and rotation and can be checked by performing `ros2 topic echo /luci/<camera_position>_camera_info` where ROS is sourced. The `camera_position` parameter can be `left`, `right`, `rear`.
- The maximum frame rate that can be sent is 15fps. This is the rate LUCI cameras naturally stream at.
- All requested frame rates are best effort requests. This means that LUCI will do its best to maintain the FPS but network and other factors may slow the actual observed rate. In addition any rate that is not cleanly divided into 15 will not be guaranteed.
  For example a rate request of 5 will be honored minus any network delay but a request of 7 will result in either 7 or 8 fps.

|Implemented|Topics|ROS2 Type|Message Type|Description|
|---------------------|----------------------|----------------------|----------------------------------|------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
|yes|luci/set_auto_remote_input|service|std_srvs::srv::Empty|Sets the input source to the autonomous remote source for joystick commands|
|yes|luci/remove_auto_remote_input|service|std_srvs::srv::Empty|Removes the autonomous remote joystick input source and set it to default|
|yes|luci/set_shared_remote_input|service|std_srvs::srv::Empty|Sets the input source to the shared remote source for joystick commands|
|yes|luci/remove_shared_remote_input|service|std_srvs::srv::Empty|Removes the shared remote joystick input source and set it to default|
|yes|luci/disable_radar_filter|service|std_srvs::srv::Empty|Disable the radar filters for more points being streamed|
|yes|luci/enable_radar_filter|service|std_srvs::srv::Empty|Enable the radar filters to match luci streams|
|yes|luci/remote_joystick|subscription|luci_messages::msg::LuciJoystick|Remote joystick values used to drive the chair (forward_back:xxx, left_right: xxx, joystick_zone: y, input_source: z). xxx range: [-100, 100], y range: [0, 8], input_source: [0, 5]. **Note:** Publishing to this topic should be faster than 10Hz, or else chair will engage and disengage brakes constantly|
|yes|luci/joystick_position|publisher|luci_messages::msg::LuciJoystick|Joystick values of the chair (forward_back:xxx, left_right: xxx, joystick_zone: y, input_source: z). xxx range: [-100, 100], y range: [0, 8], input_source: [0, 5]|
|partially|luci/odom|publisher|nav_msgs::msg::Odometry|Pose, speed and turn rate in ROS axes (x forward, y left, z up). Only published while LUCI sends a pose. See [luci/odom details](#luciodom-details)|
|yes|luci/imu|publisher|luci_messages::msg::LuciImu|Raw IMU data from the LUCI system (MPU source only), not converted to ROS axes. See [luci/imu details](#luciimu-details)|
|yes|luci/ultrasonic_points|publisher|sensor_msgs::msg::PointCloud2|Ultrasonic pointcloud|
|yes|luci/radar_points|publisher|sensor_msgs::msg::PointCloud2|Radar pointcloud|
|yes|luci/camera_points|publisher|sensor_msgs::msg::PointCloud2|Fused and Decimated pointcloud from all the LUCI cameras|
|yes|luci/collision_points|publisher|sensor_msgs::msg::PointCloud2|Collision points extracted from camera points|
|yes|luci/dropoff_points|publisher|sensor_msgs::msg::PointCloud2|Dropoff points extracted from camera points|
|yes|luci/scaling|publisher|luci_messages::msg::LuciZoneScaling|Scaling percentage of each zone LUCI sees. [0, 1] output for each zone (percentage scaling)|
|yes|luci/joystick_scaling|publisher|luci_messages::msg::LuciJoystickScaling|Scaled final Joystick values of the chair including the scaling applied|
|yes|luci/encoders|publisher|luci_messages::msg::LuciEncoders|Raw Encoder data from the LUCI system|
|yes|luci/chair_profile|publisher|std_msgs::msg::Int32|Streams wheelchair drive profile. Only streams when new data is available|
|yes|luci/speed_setting|publisher|std_msgs::msg::Int32|Streams wheelchair drive speed. Only streams when new data is available|
|yes|luci/override_button_data|publisher|std_msgs::msg::Int32|Streams whether the override button is pressed or released (pressed: 0, released: 1). Only streams when new data is available|
|yes|luci/override_button_press_count_data|publisher|std_msgs::msg::Int32|Streams the button pressed event and how many times it was pressed in the time interval. Only streams when new data is available|
|yes|luci/depth_left_camera|publisher|sensor_msgs::msg::Image|Left camera's depth image frame|
|yes|luci/depth_right_camera|publisher|sensor_msgs::msg::Image|Right camera's depth image frame|
|yes|luci/depth_rear_camera|publisher|sensor_msgs::msg::Image|Rear camera's depth image frame|

**Note:** The following topics will only be published when the -f flag is set.

|Implemented|Topics|ROS2 Type|Message Type|Description|
|---------------------|----------------------|----------------------|----------------------------------|------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
|yes|luci/ir_left_camera|publisher|sensor_msgs::msg::Image|Left camera's IR frame|
|yes|luci/ir_right_camera|publisher|sensor_msgs::msg::Image|Right camera's IR frame|
|yes|luci/ir_rear_camera|publisher|sensor_msgs::msg::Image|Rear camera's IR frame|
|yes|luci/left_camera_info|publisher|luci_messages::msg::LuciCameraInfo|Left camera's IR frame meta data|
|yes|luci/right_camera_info|publisher|luci_messages::msg::LuciCameraInfo|Right camera's IR frame meta data|
|yes|luci/rear_camera_info|publisher|luci_messages::msg::LuciCameraInfo|Rear camera's IR frame meta data|

### luci/odom details

- **Pose:** `pose.pose` is relative to the odom frame (`odom`, child `base_link`) and starts at zero when luci-sensors starts. Position is in metres. The orientation is a unit quaternion (a left turn is counter-clockwise, so positive about z).
- **Twist:** `linear.x` is forward speed in m/s. `linear.y` is leftward speed and is always 0, because LUCI reports only forward speed. `angular.z` is turn rate in rad/s. `angular.x` and `angular.y` are raw gyro values, not converted to ROS axes. Covariance is not provided.
- **When it is not published:** while LUCI sends no pose, which is before the first IMU heading arrives and while encoder data is missing. A chair without wheel encoders never publishes `/luci/odom`. While nothing is published, speed, turn rate and the transform are withheld too, and the node logs `AHRS pose is not valid, not publishing /luci/odom` every 5 seconds.
- **Transform:** the same pose can also be broadcast as the `odom` to `base_link` transform on `/tf`. This is off by default. Turn it on by starting the node with `--publish-odom-tf`, or while running with `ros2 param set /interface publish_odom_tf true`.
- **Relation to `/encoder/odom`:** `/luci/odom` and `/encoder/odom` (from the `encoder-to-odom-node` package) both use the `odom` frame, but each starts at zero when its own source starts, so they do not share an origin.
- **Changed in 3.0.0:**
  - Pose added (needs LuciCore 3.2.1 or newer, which sends the pose).
  - The header frame is `odom` (was `base_link`).
  - Forward speed is `linear.x` (was `linear.y`), and `linear.y` is now leftward speed.
  - No longer published while the pose is invalid (earlier versions always published).

### luci/imu details

- The header frame is `base_link`, but the values are passed on as LUCI sends them and are not converted to ROS axes.
- `cal_system`, `cal_gyroscope`, `cal_accelerometer` and `cal_magnetometer` are the sensor calibration status: 0 not calibrated, 1 in progress, 2 usable, 3 complete.
- **Changed in 3.0.0:** `gyro_y`, `gyro_z` and the four `cal_*` fields now carry the values LUCI sends. Earlier versions left them unset, so they held arbitrary values.

### Removed Implementations

|Topics|ROS2 Type|Message Type|Description|
|----------------------|----------------------|----------------------------------|------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
|luci/drive_mode|subscription|luci_messages::msg::LuciDriveMode|Mode of chair for drive controls (USER = user drives with joystick, ENGAGED = remote command drive the chair if user is holding joystick forward, AUTO = remote commands drive chair no matter what user is doing)|

### Future Implementations

|Topics|ROS2 Type|Message Type|Description|
|----------------------|----------------------|----------------------------------|------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
|luci/chair_velocity|publisher|geometry_msgs::msg::Twist|Linear and angular velocity of the chair according to onboard AHRS. **Note:** "linear velocity" will be speed, not velocity|
|luci/all_sensor_points|publisher|sensor_msgs::msg::PointCloud2|Full pointcloud (All LUCI sensors)|
