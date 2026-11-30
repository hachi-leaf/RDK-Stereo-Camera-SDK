/**
 * @file dsc_define.h
 * @brief Optional preset configurations for supported DSC modules.
 * @brief 受支持 DSC 模组的可选预置配置。
 *
 * Include dstereo_cam.h, string.h, stdio.h, and stdlib.h before this header.
 * 使用本头文件前请先包含 dstereo_cam.h、string.h、stdio.h 和 stdlib.h。
 *
 * @warning Preset values may change between SDK releases. This header does not
 *          provide a backward-compatible configuration ABI; use the presets flexibly.
 * @warning 预置值可能随 SDK 版本变化。本头文件不提供向后兼容的配置 ABI，建议开发者灵活使用。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#ifndef DSTEREO_CAM_DEFINE_H
#define DSTEREO_CAM_DEFINE_H

#define DSC_CONFIG(device, mode, w, h, fps, odr) DSC_CONFIG_PLATFORM(dsc_platform(), device, mode, w, h, fps, odr)

#define DSC_CONFIG_PLATFORM(platform, device, mode, w, h, fps, odr) \
    strcmp((platform), "RDKX5") == 0 && strcmp((device), "U211A")             == 0 ? (dsc_config_t) DSC_CONFIG_RDKX5_U211A((mode), (w), (h), (fps), (odr)) : \
    strcmp((platform), "RDKX5") == 0 && strcmp((device), "RDKDUCK")           == 0 ? (dsc_config_t) DSC_CONFIG_RDKX5_RDKDUCK((mode), (w), (h), (fps), (odr)) : \
    (fprintf(stderr, "unsupported platform/device: %s %s\n", (platform), (device)), exit(1), (dsc_config_t){0})

/* U211A: 御光定制双目，左目 0x33（I2C 4），右目 0x32（I2C 6），无 IMU。
   U211A: Youguang stereo pair, left eye 0x33 on I2C 4, right eye 0x32 on I2C 6, no IMU. */
#define DSC_CONFIG_RDKX5_U211A(mode_, width_, height_, fps_, odr_) {         \
    .camera_config = {                                                      \
        .bus = {6, 4}, .bus_num = 2,                                        \
        .left_addr = 0x33, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = NULL,                                                \
        .output_width = (width_), .output_height = (height_),               \
        .mode = (mode_),                                                    \
        .stereo_layout = DSC_STEREO_LAYOUT_NONE,                            \
        .bus_mipi_rx    = { [0 ... 3] = 0xFF, [4] = 2, [5] = 0xFF, [6] = 0, [7 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0 ... 3] = -1, [4] = 351, [5] = -1, [6] = 353, [7 ... 31] = -1 }, \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus_num = 0, .addr = 0x68,                                         \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .bw_sel = 0,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {4, 6}, .bus_num = 2, .addr = 0x50, .from_file = "" }, \
    .camera_fifo = { .depth = 4,    .mode = DSC_FIFO_DROP_OLD },            \
}

/* RDK DUCK: U211A 双目加板载 ICM-42607-P（I2C 6，0x69），FSYNC 接左目。
   RDK DUCK: the same U211A pair with an onboard ICM-42607-P on I2C 6 at 0x69;
   its FSYNC input is wired to the left eye. */
#define DSC_CONFIG_RDKX5_RDKDUCK(mode_, width_, height_, fps_, odr_) {      \
    .camera_config = {                                                      \
        .bus = {6, 4}, .bus_num = 2,                                        \
        .left_addr = 0x33, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = NULL,                                                \
        .output_width = (width_), .output_height = (height_),               \
        .mode = (mode_),                                                    \
        .stereo_layout = DSC_STEREO_LAYOUT_NONE,                            \
        .bus_mipi_rx    = { [0 ... 3] = 0xFF, [4] = 2, [5] = 0xFF, [6] = 0, [7 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0 ... 3] = -1, [4] = 351, [5] = -1, [6] = 353, [7 ... 31] = -1 }, \
        .fsync_camera = DSC_CAMERA_LEFT_IDX,                                \
    },                                                                      \
    .imu_config = {                                                         \
        .bus = {6}, .bus_num = 1, .addr = 0x69,                             \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .bw_sel = 0,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {4, 6}, .bus_num = 2, .addr = 0x50, .from_file = "" }, \
    .camera_fifo = { .depth = 4,    .mode = DSC_FIFO_DROP_OLD },            \
    .imu_fifo    = { .depth = 1024, .mode = DSC_FIFO_DROP_OLD },            \
}

#endif /* DSTEREO_CAM_DEFINE_H */
