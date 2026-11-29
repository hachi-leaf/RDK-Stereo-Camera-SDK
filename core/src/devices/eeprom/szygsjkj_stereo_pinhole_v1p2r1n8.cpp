/**
 * @file szygsjkj_stereo_pinhole_v1p2r1n8.cpp
 * @brief SZYGSJKJ stereo (no IMU), pinhole, v1.2, 90-degree mount, 8 distortion coefficients.
 * @brief SZYGSJKJ 双目（无 IMU），针孔，v1.2，90 度安装，8 个畸变系数。
 *
 * Self-contained: header, checksum, offsets and field widths are local, so no code is shared
 * with the other models. The EEPROM is read once as a flat byte image, and floating-point
 * fields are copied straight into host float/double, so the encoding must match the target's
 * IEEE-754 byte order.
 * 本文件自包含：头部、校验和、偏移与字段宽度都在本文件内，不与其他型号共享代码。EEPROM 一次
 * 读成扁平字节镜像，浮点字段直接拷入主机 float/double，因此编码须与目标平台的 IEEE-754
 * 字节序一致。
 *
 * V1.2 keeps the V1.1 block sizes and offsets but writes the two intrinsics blocks in the
 * opposite eye order (0x0010 is the right eye, 0x0048 the left) and stores the extrinsics as
 * the right camera's pose in the left frame; both differences are handled in read().
 * V1.2 沿用 V1.1 的块大小与偏移，但两个内参块的左右目顺序相反（0x0010 为右目，0x0048 为
 * 左目），外参存的是右目在左目系下的位姿；两处差异都在 read() 中处理。
 *
 * The rotation byte is a quarter-turn index, not a degree count: 0 -> 0, 1 -> 90, 2 -> 180,
 * 3 -> 270. The pipeline only accepts multiples of 90.
 * 旋转字节是四分之一圈索引而非角度值：0 -> 0，1 -> 90，2 -> 180，3 -> 270；管线只接受
 * 90 的整数倍。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "devices/eeprom/eeprom.hpp"

#include <cstring>

namespace dsc {
namespace eeprom {
namespace {

// Identification area is header[0..14] followed by one checksum byte at offset 15.
// 识别区是 header[0..14]，其后紧跟位于偏移 15 的一个校验和字节。
constexpr uint16_t kHeaderSize = 15;                 // header[0..14] 头部
constexpr uint16_t kChecksumOff = kHeaderSize;       // checksum follows immediately 紧随其后的校验和
constexpr uint8_t  kChecksumLen = 14;                // only the first 14 bytes are summed 只累加前 14 字节

constexpr uint8_t kHeader[kHeaderSize] = {
    0x53, 0x5a, 0x59, 0x47, 0x53, 0x4a, 0x4b, 0x4a,  // "SZYGSJKJ"
    0x01, 0x00,   // stereo, no IMU calibration 双目，无 IMU 标定
    0x01, 0x02,   // v1.2
    0x01,         // rotation index 1 (90 deg) 旋转索引 1（90 度）
    0x08,         // 8 distortion coefficients 8 个畸变系数
    0x00,
};

// Offset of the rotation byte inside the header.
// 旋转字节在头部内的偏移。
constexpr uint16_t kRotationOff = 0x000C;
// The rotation byte counts quarter turns; the pipeline only accepts multiples of 90.
// 旋转字节以四分之一圈计数；管线只接受 90 的整数倍。
constexpr int kQuarterTurnDeg = 90;

// Byte offsets into the flat image, not indices of aligned fields: the image is addressed
// byte-wise, so an offset need not be a multiple of its field width. Each intrinsics block
// starts with the calibration resolution (int width, int height), so the blocks are named
// after the block rather than after fx.
// 这些是扁平镜像中的字节偏移，不是对齐字段的下标：镜像按字节寻址，偏移不必是字段宽度的
// 整数倍。每个内参块以标定分辨率（int 宽、高）开头，因此按块而非 fx 命名。
constexpr uint16_t kLBlock   = 0x0010;   // start of the EEPROM L intrinsics block EEPROM 左目内参块起点
constexpr uint16_t kRBlock   = 0x0048;   // start of the EEPROM R intrinsics block EEPROM 右目内参块起点
constexpr uint16_t kStereoR  = 0x008C;   // stereo rotation 3x3 (float) 双目旋转 3x3（float）
constexpr uint16_t kStereoT  = 0x00B0;   // stereo translation 3 (float) 双目平移 3（float）
constexpr uint16_t kSize     = 0x00C0;   // bytes to read: header through the stereo translation 读取范围：头部到双目平移

// Distance from a block start to the first distortion coefficient.
// 从块起点到第一个畸变系数的距离。
constexpr uint16_t kDistOff    = 0x0018;
constexpr uint8_t  kDistCount  = 8;

// memcpy avoids unaligned typed access; the EEPROM representation must match host byte order.
// EEPROM stores 4-byte floats; widening to double is lossless.
// memcpy 避免未对齐的带类型访问；EEPROM 表示须与主机字节序一致。EEPROM 存 4 字节 float，
// 加宽到 double 无损。
double read_float(const uint8_t *buf, uint16_t off)
{
    float v;
    memcpy(&v, &buf[off], sizeof(v));
    return v;
}

// Intrinsics block: fx,fy,cx,cy followed by 8 pinhole (radtan) distortion coefficients, all float.
// 内参块：fx、fy、cx、cy，随后是 8 个针孔（radtan）畸变系数，全部为 float。
void read_intrinsics(const uint8_t *buf, CameraIntrinsics *cam, uint16_t off)
{
    cam->fx = read_float(buf, off + 0x08);
    cam->fy = read_float(buf, off + 0x0C);
    cam->cx = read_float(buf, off + 0x10);
    cam->cy = read_float(buf, off + 0x14);

    cam->K[0] = cam->fx;
    cam->K[2] = cam->cx;
    cam->K[4] = cam->fy;
    cam->K[5] = cam->cy;
    cam->K[8] = 1.0f;

    cam->dist_model = DistModel::Pinhole;
    for(uint8_t i = 0; i < kDistCount; i++)
        cam->dist_coeffs[i] = read_float(buf, off + kDistOff + i * 4);
}

bool probe(base::I2cDevice &bus)
{
    // header 15B + checksum 1B 头部 15 字节加校验和 1 字节
    uint8_t buf[kHeaderSize + 1];
    if(bus.readBurst16(0x0000, buf, sizeof(buf)) != Status::Ok)
        return false;

    // Checksum: sum of the first 14 bytes, (sum % 255) + 1
    // 校验和：前 14 字节之和，取 (sum % 255) + 1
    uint16_t sum = 0;
    for(uint8_t i = 0; i < kChecksumLen; i++)
        sum = static_cast<uint16_t>(sum + buf[i]);
    if(static_cast<uint8_t>((sum % 255) + 1) != buf[kChecksumOff])
        return false;

    return memcmp(buf, kHeader, kHeaderSize) == 0;
}

Status read(base::I2cDevice &bus, StereoImuModel *out)
{
    if(!out)
        return Status::ParamError;

    uint8_t buf[kSize];
    if(bus.readBurst16(0x0000, buf, sizeof(buf)) != Status::Ok)
        return Status::HwError;

    // Re-check the header: probe() may have matched a different model, and this driver is
    // also reachable when a caller reads without probing.
    // 再次核对头部：probe() 可能匹配到别的型号，调用方也可能不经探测直接读取。
    if(memcmp(buf, kHeader, kHeaderSize) != 0)
        return Status::HwError;

    *out = StereoImuModel{};

    // V1.2 keeps the V1.1 block sizes and offsets but differs in two ways, both established
    // by measuring the residual vertical disparity of a rectified pair (it fell from 5.9 px to
    // 0.01 px only when both differences were applied):
    //   - the blocks are written in the opposite eye order, so the block at 0x0010 is the
    //     right eye and the block at 0x0048 is the left eye;
    //   - the extrinsics hold the right camera's pose in the left frame, while the SDK wants
    //     the left camera's pose in the right frame, so they are inverted below.
    // V1.2 沿用 V1.1 的块大小与偏移，但有两处不同，均由校正图对的残余垂直视差实测确认
    // （两处差异都应用后，视差才从 5.9 px 降到 0.01 px）：
    //   - 两个内参块的左右目顺序相反，0x0010 处是右目，0x0048 处是左目；
    //   - 外参给出的是右目在左目系下的位姿，而 SDK 需要左目在右目系下的位姿，因此在下面取逆。
    read_intrinsics(buf, &out->cam_right, kLBlock);
    read_intrinsics(buf, &out->cam_left,  kRBlock);

    out->install_angle = static_cast<int>(buf[kRotationOff]) * kQuarterTurnDeg;

    // The right camera is the common reference frame, so cam_right is the identity transform
    // and cam_left is the inverse of the stored pose: R = R^T, T = -R^T * t.
    // 右目是公共参考系，因此 cam_right 为单位变换，cam_left 是所存位姿的逆：R = R^T，T = -R^T * t。
    double r_stored[9];
    double t_stored[3];
    for(uint8_t i = 0; i < 9; i++)
        r_stored[i] = read_float(buf, kStereoR + i * 4);
    for(uint8_t i = 0; i < 3; i++)
        t_stored[i] = read_float(buf, kStereoT + i * 4);

    for(uint8_t i = 0; i < 9; i++){
        out->cam_right_R[i] = (i % 4 == 0) ? 1.0 : 0.0;
        out->cam_left_R[i]  = r_stored[(i % 3) * 3 + (i / 3)];   /* transpose 转置 */
    }
    for(uint8_t i = 0; i < 3; i++){
        out->cam_right_T[i] = 0.0;
        out->cam_left_T[i]  = -(out->cam_left_R[i * 3 + 0] * t_stored[0] +
                                out->cam_left_R[i * 3 + 1] * t_stored[1] +
                                out->cam_left_R[i * 3 + 2] * t_stored[2]);
    }

    // No IMU on this module: its area reads back as 0xFF and carries no checksum to verify, so
    // nothing is invented for the IMU fields and the read still succeeds. The device is
    // registered with imu_config.bus_num = 0, so these fields are not consumed.
    // 本模组没有 IMU：其区域读回为 0xFF，也没有可校验的校验和，因此不为 IMU 字段臆造数据，
    // 读取仍然成功。设备注册时 imu_config.bus_num = 0，这些字段不会被使用。
    return Status::Ok;
}

} // namespace

extern const ModelDesc kSZYGSJKJStereoPinholeV1P2R1N8 = {
    "SZYGSJKJ Stereo Pinhole V1.2 Rotate-90-deg 8-Distortion-parameters",
    "- Calibration manufacturer:    SZYGSJKJ\n"
    "- Distortion model:            Pinhole-8-parameters [k1,k2,p1,p2,k3,k4,k5,k6],\n"
    "- Calibration version:         V1.2\n"
    "- Device Type:                 Stereo Camera\n"
    "- Rotating installation angle: 90 degrees\n",
    probe,
    read,
};

DSC_EEPROM_REGISTER_MODEL(kSZYGSJKJStereoPinholeV1P2R1N8);

} // namespace eeprom
} // namespace dsc
