/**
 * @file eeprom.cpp
 * @brief EEPROM model registry table and probe loop.
 * @brief EEPROM 型号注册表与探测循环。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "devices/eeprom/eeprom.hpp"

#include <cerrno>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

namespace dsc {
namespace eeprom {

namespace {

std::vector<const ModelDesc *> &registry()
{
    static std::vector<const ModelDesc *> r;
    return r;
}

} // namespace

bool register_model(const ModelDesc *desc)
{
    registry().push_back(desc);
    return true;
}

Reader::Reader(const char *path)
{
    file_fd_ = ::open(path, O_RDONLY | O_CLOEXEC | O_NONBLOCK);
    if(file_fd_ < 0)return;
    struct stat st{};
    if(::fstat(file_fd_, &st) < 0 || !S_ISREG(st.st_mode)){
        ::close(file_fd_);
        file_fd_ = -1;
    }
}

Reader::~Reader()
{
    if(file_fd_ >= 0)::close(file_fd_);
}

Status Reader::read(uint16_t offset, uint8_t *buf, uint32_t len) const
{
    if(bus_)return bus_->readBurst16(offset, buf, len);
    if(file_fd_ < 0 || !buf || !len)return Status::ParamError;
    ssize_t n;
    do {
        n = ::pread(file_fd_, buf, len, offset);
    } while(n < 0 && errno == EINTR);
    return n == static_cast<ssize_t>(len) ? Status::Ok : Status::HwError;
}

Eeprom::Eeprom(uint8_t bus, uint8_t addr) : source_(bus, addr) { match_model(); }
Eeprom::Eeprom(const char *path) : source_(path) { match_model(); }

void Eeprom::match_model()
{
    if(!source_)return;
    for(const ModelDesc *m : registry()){
        if(!m->probe(source_))continue;
        desc_ = m;
        return;
    }
}

Status Eeprom::read(StereoImuModel *out){return desc_->read(source_, out);}

const char *Eeprom::name() const{return desc_->name;}

const char *Eeprom::info() const{return desc_->info;}

} // namespace eeprom
} // namespace dsc
