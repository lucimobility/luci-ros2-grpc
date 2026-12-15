/**
 * @file luci_grpc_types.h
 *
 * @brief Struct definitions of LUCI standard data types
 *
 * @copyright Copyright 2026 LUCI Mobility, Inc
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *    https://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
#pragma once
#include <string>
#include <vector>

enum class JoystickZone
{
    Front = 0,
    FrontLeft = 1,
    FrontRight = 2,
    Left = 3,
    Right = 4,
    BackLeft = 5,
    BackRight = 6,
    Back = 7,
    Origin = 8,
};

enum class RadarFilter
{
    RANGE_CHOP = 0,
};

enum class InputSource
{
    RampAssist = 0,
    AutonomousRemote = 1,
    WDI = 2,
    ChairVirtual = 3,
    ChairPhysical = 4,
    SharedRemote = 5,
};

/**
 * @brief LUCI joystick
 *
 */
struct SystemJoystick
{
    int forward_back;
    int left_right;
    JoystickZone joystick_zone;
    InputSource input_source;

    inline SystemJoystick(int forward_back, int left_right, JoystickZone joystick_zone,
                          InputSource input_source)
        : forward_back(forward_back), left_right(left_right), joystick_zone(joystick_zone),
          input_source(input_source)
    {
    }
};

/**
 * @brief LUCI zone scaling
 *
 */
struct LuciZoneScaling
{
    float front_fb;
    float front_rl;
    float front_right_fb;
    float front_right_rl;
    float front_left_fb;
    float front_left_rl;
    float right_fb;
    float right_rl;
    float left_fb;
    float left_rl;
    float back_right_fb;
    float back_right_rl;
    float back_left_fb;
    float back_left_rl;
    float back_fb;
    float back_rl;

    inline LuciZoneScaling(float front_fb, float front_rl, float front_right_fb,
                           float front_right_rl, float front_left_fb, float front_left_rl,
                           float right_fb, float right_rl, float left_fb, float left_rl,
                           float back_right_fb, float back_right_rl, float back_left_fb,
                           float back_left_rl, float back_fb, float back_rl)
        : front_fb(front_fb), front_rl(front_rl), front_right_fb(front_right_fb),
          front_right_rl(front_right_rl), front_left_fb(front_left_fb),
          front_left_rl(front_left_rl), right_fb(right_fb), right_rl(right_rl), left_fb(left_fb),
          left_rl(left_rl), back_right_fb(back_right_fb), back_right_rl(back_right_rl),
          back_left_fb(back_left_fb), back_left_rl(back_left_rl), back_fb(back_fb), back_rl(back_rl)
    {
    }
};

/**
 * @brief LUCI joystick scaling
 *
 */
struct LuciJoystickScaling
{
    int forward_back;
    int left_right;
    JoystickZone joystick_zone;
    InputSource input_source;
    float forward_back_scaling;
    float left_right_scaling;

    inline LuciJoystickScaling(int forward_back, int left_right, JoystickZone joystick_zone,
                               InputSource input_source, float forward_back_scaling,
                               float left_right_scaling)
        : forward_back(forward_back), left_right(left_right), joystick_zone(joystick_zone),
          input_source(input_source), forward_back_scaling(forward_back_scaling),
          left_right_scaling(left_right_scaling)
    {
    }
};

/**
 * @brief LUCI AHRS data
 *
 */
struct AhrsInfo
{
    float linear_velocity_x;
    float linear_velocity_y;
    float linear_velocity_z;
    float angular_velocity_x;
    float angular_velocity_y;
    float angular_velocity_z;
    /// Position (m) in the LUCI start frame: x right, y forward, z up.
    float pose_position_x;
    float pose_position_y;
    float pose_position_z;
    /// Rotation since the start as a unit quaternion, in the LUCI start frame.
    float pose_orientation_w;
    float pose_orientation_x;
    float pose_orientation_y;
    float pose_orientation_z;
    /// False while luci-sensors sends no pose, or one missing its position or orientation. The
    /// pose fields above are not meaningful then.
    bool pose_valid;

    inline AhrsInfo(float linear_velocity_x, float linear_velocity_y, float linear_velocity_z,
                    float angular_velocity_x, float angular_velocity_y, float angular_velocity_z,
                    float pose_position_x, float pose_position_y, float pose_position_z,
                    float pose_orientation_w, float pose_orientation_x, float pose_orientation_y,
                    float pose_orientation_z, bool pose_valid)
        : linear_velocity_x(linear_velocity_x), linear_velocity_y(linear_velocity_y),
          linear_velocity_z(linear_velocity_z), angular_velocity_x(angular_velocity_x),
          angular_velocity_y(angular_velocity_y), angular_velocity_z(angular_velocity_z),
          pose_position_x(pose_position_x), pose_position_y(pose_position_y),
          pose_position_z(pose_position_z), pose_orientation_w(pose_orientation_w),
          pose_orientation_x(pose_orientation_x), pose_orientation_y(pose_orientation_y),
          pose_orientation_z(pose_orientation_z), pose_valid(pose_valid)
    {
    }
};

/**
 * @brief LUCI IMU Data
 *
 */
struct ImuData
{
    float quaternion_x = 0.0f;
    float quaternion_y = 0.0f;
    float quaternion_z = 0.0f;
    float quaternion_w = 0.0f;

    float acceleration_x = 0.0f;
    float acceleration_y = 0.0f;
    float acceleration_z = 0.0f;

    float gyro_x = 0.0f;
    float gyro_y = 0.0f;
    float gyro_z = 0.0f;

    float euler_x = 0.0f;
    float euler_y = 0.0f;
    float euler_z = 0.0f;

    float accelerometer_x = 0.0f;
    float accelerometer_y = 0.0f;
    float accelerometer_z = 0.0f;

    float magnetometer_x = 0.0f;
    float magnetometer_y = 0.0f;
    float magnetometer_z = 0.0f;

    float gravity_x = 0.0f;
    float gravity_y = 0.0f;
    float gravity_z = 0.0f;

    int cal_system = 0;
    int cal_gyroscope = 0;
    int cal_accelerometer = 0;
    int cal_magnetometer = 0;

    int source = 0;

    ImuData(float quaternion_x, float quaternion_y, float quaternion_z, float quaternion_w,
            float acceleration_x, float acceleration_y, float acceleration_z, float gyro_x,
            float gyro_y, float gyro_z, float euler_x, float euler_y, float euler_z,
            float accelerometer_x, float accelerometer_y, float accelerometer_z,
            float magnetometer_x, float magnetometer_y, float magnetometer_z, float gravity_x,
            float gravity_y, float gravity_z, int cal_system, int cal_gyroscope,
            int cal_accelerometer, int cal_magnetometer, int source)
        : quaternion_x(quaternion_x), quaternion_y(quaternion_y), quaternion_z(quaternion_z),
          quaternion_w(quaternion_w), acceleration_x(acceleration_x),
          acceleration_y(acceleration_y), acceleration_z(acceleration_z), gyro_x(gyro_x),
          gyro_y(gyro_y), gyro_z(gyro_z), euler_x(euler_x), euler_y(euler_y), euler_z(euler_z),
          accelerometer_x(accelerometer_x), accelerometer_y(accelerometer_y),
          accelerometer_z(accelerometer_z), magnetometer_x(magnetometer_x),
          magnetometer_y(magnetometer_y), magnetometer_z(magnetometer_z), gravity_x(gravity_x),
          gravity_y(gravity_y), gravity_z(gravity_z), cal_system(cal_system),
          cal_gyroscope(cal_gyroscope), cal_accelerometer(cal_accelerometer),
          cal_magnetometer(cal_magnetometer), source(source)
    {
    }
};

/**
 * @brief LUCI Encoder data
 *
 */
struct EncoderData
{
    float left_angle;
    float right_angle;
    float fl_caster_degrees;
    float bl_caster_degrees;
    float fr_caster_degrees;
    float br_caster_degrees;
    int edge_timestamp;

    inline EncoderData(float left_angle, float right_angle, float fl_caster_degrees,
                       float bl_caster_degrees, float fr_caster_degrees, float br_caster_degrees,
                       int edge_timestamp)
        : left_angle(left_angle), right_angle(right_angle), fl_caster_degrees(fl_caster_degrees),
          bl_caster_degrees(bl_caster_degrees), fr_caster_degrees(fr_caster_degrees),
          br_caster_degrees(br_caster_degrees), edge_timestamp(edge_timestamp)
    {
    }
};

struct CameraIntrinsics
{
    float fx;
    float fy;
    float ppx;
    float ppy;

    inline CameraIntrinsics(float fx, float fy, float ppx, float ppy)
        : fx(fx), fy(fy), ppx(ppx), ppy(ppy)
    {
    }
};

struct CameraTransform
{
    std::vector<float> rotation;
    std::vector<float> translation;
};

/**
 * @brief Luci Ir Camera Data
 *
 */
struct CameraIrData
{
    int width;
    int height;
    CameraIntrinsics intrinsics;
    CameraTransform transform;
    std::vector<uint8_t> data;
    int rotationType;
    int32_t timestamp_sec;
    uint32_t timestamp_nsec;

    inline CameraIrData(int width, int height, CameraIntrinsics intrinsics,
                        CameraTransform transform, int rotationType, std::vector<uint8_t> data,
                        int32_t timestamp_sec, uint32_t timestamp_nsec)
        : width(width), height(height), intrinsics(intrinsics), transform(transform),
          data(data), rotationType(rotationType), timestamp_sec(timestamp_sec),
          timestamp_nsec(timestamp_nsec)
    {
    }
};

/**
 * @brief LUCI Depth Camera Data
 *
 */
struct CameraDepthData
{
    int width;
    int height;
    std::vector<uint8_t> data;
    int32_t timestamp_sec;
    uint32_t timestamp_nsec;

    inline CameraDepthData(int width, int height, std::vector<uint8_t> data,
                           int32_t timestamp_sec, uint32_t timestamp_nsec)
        : width(width), height(height), data(data), timestamp_sec(timestamp_sec),
          timestamp_nsec(timestamp_nsec)
    {
    }
};

/**
 * @brief LUCI Chair Profile Data
 *
 */
struct ChairProfile
{
    int profile;

    inline ChairProfile(int profile) : profile(profile) {}
};

/**
 * @brief LUCI Speed Setting Data
 *
 */
struct SpeedSetting
{
    int speed_setting;

    inline SpeedSetting(int speed_setting) : speed_setting(speed_setting) {}
};

/**
 * @brief Override button stream data
 *
 */
struct OverrideButtonData
{
    int button_status;

    inline OverrideButtonData(int button_status) : button_status(button_status) {}
};
/**
 * @brief Override button press count data
 *
 */
struct OverrideButtonPressCountData
{
    int press_count;

    inline OverrideButtonPressCountData(int press_count) : press_count(press_count) {}
};
