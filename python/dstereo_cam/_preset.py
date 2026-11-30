"""Python equivalents of the C presets in core/include/dstereo_cam_define.h."""

from typing import NamedTuple

from ._abi import library_platform
from ._config import config
from ._types import CameraIndex, FifoMode, StereoLayout


class _Preset(NamedTuple):
    fsync_camera: CameraIndex
    imu_bus: tuple[int, ...]
    imu_addr: int
    imu_fifo_depth: int


# Every X5 preset uses the same U211A camera wiring: bus 6 is the left eye at 0x33 and
# bus 4 the right eye at 0x32, and both buses carry the calibration EEPROM.
# 所有 X5 预设共用同一套 U211A 相机接线：总线 6 是左目 0x33，总线 4 是右目 0x32，
# 两条总线都挂标定 EEPROM。
_PRESETS = {
    # Camera pair only: no IMU is fitted.
    # 仅双目：没有 IMU。
    "U211A": _Preset(CameraIndex.RIGHT, (), 0x68, 0),
    # The same pair with an onboard ICM-42607-P on bus 6 at 0x69; its FSYNC input is
    # wired to the left eye.
    # 同一双目模组加板载 ICM-42607-P（总线 6，地址 0x69），FSYNC 接左目。
    "RDKDUCK": _Preset(CameraIndex.LEFT, (6,), 0x69, 1024),
}


def preset(device, mode, width, height, fps, odr):
    """Return a fresh config for the loaded SDK's platform and camera model.

    Width and height are in pixels, fps is the camera frame rate, and odr is the
    IMU rate in Hz. The result can be edited before passing it to Device.
    """
    platform = library_platform()
    entry = _PRESETS.get(device)
    if entry is None or platform != "RDKX5":
        raise ValueError("unsupported platform/device: %s %s" % (platform, device))

    values = config()
    values["camera_config"].update(
        bus=[6, 4],
        left_addr=0x33,
        right_addr=0x32,
        sensor_width=1088,
        sensor_height=1280,
        fps=fps,
        line_length=1400,
        frame_length=1500,
        tuning_file=None,
        output_width=width,
        output_height=height,
        mode=mode,
        stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={4: 2, 6: 0},
        bus_reset_gpio={4: 351, 6: 353},
        fsync_camera=entry.fsync_camera,
    )
    values["imu_config"].update(
        bus=list(entry.imu_bus),
        addr=entry.imu_addr,
        odr_hz=odr,
        accel_fsr_g=16,
        gyro_fsr_dps=2000,
        bw_sel=0,
    )
    values["eeprom_config"].update(bus=[4, 6], addr=0x50, from_file="")
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    # A preset without an IMU leaves this FIFO at the C zero-initialised state.
    # 没有 IMU 的预设让该 FIFO 保持 C 端零初始化的状态。
    values["imu_fifo"].update(
        depth=entry.imu_fifo_depth,
        mode=FifoMode.DROP_OLD if entry.imu_fifo_depth else FifoMode.DROP_NEW,
    )
    return values
