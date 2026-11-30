// Copyright (c) 2026 D-Robotics. SPDX-License-Identifier: MIT
// From core/ on Linux (no camera required):
// c++ -std=c++17 -Iinclude -Isrc tests/eeprom_from_file.cpp src/devices/eeprom/*.cpp src/base/i2c/i2c.cpp -o /tmp/eeprom_from_file
// /tmp/eeprom_from_file
#include "devices/eeprom/eeprom.hpp"

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
namespace fs = std::filesystem;
using Bytes = std::vector<std::uint8_t>;
using dsc::eeprom::Eeprom;

void check(bool ok, const char *why)
{
    if (!ok) throw std::runtime_error(why);
}

void put_float(Bytes &map, std::size_t off, float value)
{
    std::uint32_t bits;
    static_assert(sizeof(value) == sizeof(bits), "MAP stores 32-bit floats");
    std::memcpy(&bits, &value, sizeof(bits));
    for (unsigned i = 0; i < 4; ++i)
        map[off + i] = static_cast<std::uint8_t>(bits >> (8 * i));
}

void test(const char *path)
{
    check(!Eeprom(path), "missing file matched a model");
    auto open_map = [path](const Bytes &map) {
        std::ofstream file(path, std::ios::binary);
        file.exceptions(std::ios::badbit | std::ios::failbit);
        file.write(reinterpret_cast<const char *>(map.data()), map.size());
        file.close();
        return Eeprom(path);
    };
    dsc::StereoImuModel model{};
    auto decode = [&](const Bytes &map, const char *name) {
        auto e = open_map(map);
        check(e && e.name() && std::strcmp(e.name(), name) == 0, name);
        check(e.read(&model) == dsc::Status::Ok, "could not read valid MAP");
    };
    auto reject_body = [&](const Bytes &map, const char *why) {
        auto e = open_map(map);
        check(!e || e.read(&model) != dsc::Status::Ok, why);
    };

    // SZYGSJKJ v1.2 identification bytes, including each header's checksum.
    Bytes pinhole{'S','Z','Y','G','S','J','K','J', 0x01,0,1,2,1,8,0,0x8F};
    Bytes imu    {'S','Z','Y','G','S','J','K','J', 0x11,1,1,2,0,4,0,0x9B};
    pinhole.resize(0x00C0);
    constexpr std::size_t imu_checksum = 0x02D8;  // one byte beyond the main read
    imu.resize(imu_checksum + 1);
    for (Bytes *map : {&pinhole, &imu}) {
        put_float(*map, 0x0018, 400.5f);   // first block fx
        put_float(*map, 0x0050, 512.25f);  // second block fx
        for (auto off : {0x008C, 0x009C, 0x00AC}) put_float(*map, off, 1);  // stereo R = I
        put_float(*map, 0x00B0, 32);       // stored stereo Tx
    }
    put_float(pinhole, 0x007C, -0.125f);   // eighth coefficient of the second block
    decode(pinhole, "SZYGSJKJ Stereo Pinhole V1.2 Rotate-90-deg 8-Distortion-parameters");
    check(model.cam_right.fx == 400.5 && model.cam_left.fx == 512.25, "pinhole eye order");
    check(model.install_angle == 90 && model.cam_left.dist_model == dsc::DistModel::Pinhole &&
          model.cam_left.dist_coeffs[7] == -0.125 && model.cam_left_T[0] == -32, "pinhole calibration");

    put_float(imu, 0x0224, 0.0625f);  // accelerometer noise
    put_float(imu, 0x0280, 1.5f);     // IMU-to-left Tx
    imu[imu_checksum - 1] = 0x5A;
    const auto sum = std::accumulate(imu.begin() + 0x0200, imu.end() - 1, 0u);
    imu[imu_checksum] = static_cast<std::uint8_t>(sum % 255 + 1);
    decode(imu, "SZYGSJKJ Stereo-IMU Fisheye V1.2 Rotate-0-deg 4-Distortion-parameters");
    check(model.cam_left.fx == 400.5 && model.cam_right.fx == 512.25, "fisheye eye order");
    check(model.cam_left.dist_model == dsc::DistModel::Fisheye && model.imu.accel_noise == 0.0625 &&
          model.cam_left_T[0] == 32 && model.imu_T[0] == 33.5, "stereo + IMU calibration");

    imu[imu_checksum] ^= 1;
    reject_body(imu, "accepted bad IMU checksum");
    imu.pop_back();
    reject_body(imu, "accepted missing IMU checksum at 0x02D8");
    pinhole[15] ^= 1;
    check(!open_map(pinhole), "matched header with bad checksum");
    pinhole[15] ^= 1;
    pinhole[14] = 1;  // unknown header; checksum still valid (covers bytes 0..13)
    check(!open_map(pinhole), "matched unknown header");
    pinhole[14] = 0;
    pinhole.resize(16);
    reject_body(pinhole, "accepted header without calibration");
    pinhole.pop_back();
    check(!open_map(pinhole), "matched short header");
}
} // namespace

int main() try
{
    const auto tmp = fs::temp_directory_path();
    fs::path dir;
    for (unsigned i = 0; ; ++i) {
        dir = tmp / ("dsc-eeprom-test-" + std::to_string(i));
        if (fs::create_directory(dir)) break;
    }
    struct Cleanup {
        fs::path dir;
        ~Cleanup() { std::error_code ec; fs::remove_all(dir, ec); }
    } cleanup{dir};
    test((dir / "calibration.unrelated").string().c_str());
    return 0;
} catch (const std::exception &error) {
    std::cerr << "eeprom_from_file: " << error.what() << '\n';
    return 1;
}
