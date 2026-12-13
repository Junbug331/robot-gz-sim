#!/usr/bin/env python3
"""Verify adapters/agent_drive/CMakeLists.txt configures with and without target camera_sources."""
from __future__ import annotations

import os
import pathlib
import shutil
import subprocess
import tempfile
import unittest

TESTS_DIR = pathlib.Path(__file__).resolve().parent
ADAPTER_DIR = TESTS_DIR.parent
MODULE_ROOT = ADAPTER_DIR.parent.parent


def _write_fake_packages(prefix_dir: pathlib.Path, pkgconfig_dir: pathlib.Path) -> None:
    pkgconfig_dir.mkdir(parents=True, exist_ok=True)
    (pkgconfig_dir / "libzmq.pc").write_text(
        "prefix=/usr\n"
        "libdir=${prefix}/lib\n"
        "includedir=${prefix}/include\n"
        "Name: libzmq\n"
        "Description: Fake libzmq for CMake configure guard test\n"
        "Version: 4.3.5\n"
        "Libs:\n"
        "Cflags:\n",
        encoding="utf-8",
    )

    yaml_dir = prefix_dir / "lib" / "cmake" / "yaml-cpp"
    yaml_dir.mkdir(parents=True, exist_ok=True)
    (yaml_dir / "yaml-cppConfig.cmake").write_text(
        "if(NOT TARGET yaml-cpp::yaml-cpp)\n"
        "    add_library(yaml-cpp::yaml-cpp INTERFACE IMPORTED)\n"
        "endif()\n",
        encoding="utf-8",
    )

    opencv_dir = prefix_dir / "lib" / "cmake" / "OpenCV"
    opencv_dir.mkdir(parents=True, exist_ok=True)
    (opencv_dir / "OpenCVConfig.cmake").write_text(
        "if(NOT TARGET opencv_core)\n"
        "    add_library(opencv_core INTERFACE IMPORTED)\n"
        "endif()\n"
        "set(OpenCV_FOUND TRUE)\n",
        encoding="utf-8",
    )

    eigen_dir = prefix_dir / "lib" / "cmake" / "Eigen3"
    eigen_dir.mkdir(parents=True, exist_ok=True)
    (eigen_dir / "Eigen3Config.cmake").write_text(
        "if(NOT TARGET Eigen3::Eigen)\n"
        "    add_library(Eigen3::Eigen INTERFACE IMPORTED)\n"
        "endif()\n"
        "set(Eigen3_FOUND TRUE)\n",
        encoding="utf-8",
    )


def _configure_adapter(*, with_camera_sources: bool) -> subprocess.CompletedProcess[str]:
    cmake_bin = shutil.which("cmake")
    if not cmake_bin:
        raise unittest.SkipTest("cmake not found in PATH")

    ws_dir = pathlib.Path.home() / "agent_drive_ws"
    if ws_dir.is_dir():
        base_tmp = ws_dir / ".tmp_adapter_camera_guard"
        base_tmp.mkdir(parents=True, exist_ok=True)
        tmp_parent: str | None = str(base_tmp)
    else:
        base_tmp = None
        tmp_parent = None
    with tempfile.TemporaryDirectory(prefix="case_", dir=tmp_parent) as tmp:
        root = pathlib.Path(tmp)
        src_dir = root / "fake_agent_drive"
        build_dir = root / "build"
        prefix_dir = root / "fake_prefix"
        pkgconfig_dir = root / "fake_pkgconfig"
        _write_fake_packages(prefix_dir, pkgconfig_dir)

        (src_dir / "sim").mkdir(parents=True)
        os.symlink(str(MODULE_ROOT), str(src_dir / "sim" / "robot-gz-sim"))

        stub_src = src_dir / "stub.cpp"
        stub_src.write_text("int adapter_guard_stub() { return 0; }\n", encoding="utf-8")

        camera_target_block = (
            "add_library(camera_sources STATIC stub.cpp)\n"
            if with_camera_sources
            else ""
        )
        (src_dir / "CMakeLists.txt").write_text(
            "cmake_minimum_required(VERSION 3.16)\n"
            "project(adapter_camera_guard_test LANGUAGES CXX)\n"
            "set(CMAKE_CXX_STANDARD 17)\n"
            "set(BUILD_SIM_ONLY OFF)\n"
            "set(BUILD_TESTS OFF)\n"
            "set(GAZEBO_SIM_BUILD_TESTS OFF)\n"
            "function(agent_drive_tool_program target)\n"
            "endfunction()\n"
            "foreach(_t thread_signal_stack lidar_abstract lidar_factory imu_driver\n"
            "           motor_factory yaml_read zlac_drive moons_actuator\n"
            "           leadshine_actuator vesc_drive vesc_actuator motor_backend\n"
            "           stl27l_lib camera_controls)\n"
            "    add_library(${_t} STATIC stub.cpp)\n"
            "endforeach()\n"
            "add_library(spdlog::spdlog INTERFACE IMPORTED)\n"
            + camera_target_block
            + "add_subdirectory(sim/robot-gz-sim/adapters/agent_drive)\n"
            + "if(TARGET gazebo_sim_camera)\n"
            + '    message(STATUS "PROBE_GAZEBO_SIM_CAMERA=PRESENT")\n'
            + "else()\n"
            + '    message(STATUS "PROBE_GAZEBO_SIM_CAMERA=ABSENT")\n'
            + "endif()\n",
            encoding="utf-8",
        )

        env = os.environ.copy()
        env["PKG_CONFIG_PATH"] = str(pkgconfig_dir)
        cmd = [
            cmake_bin,
            "-S",
            str(src_dir),
            "-B",
            str(build_dir),
            f"-DCMAKE_PREFIX_PATH={prefix_dir}",
        ]
        result = subprocess.run(cmd, env=env, text=True, capture_output=True, check=False)
    if base_tmp is not None:
        try:
            base_tmp.rmdir()
        except OSError:
            pass
    return result


class AdapterCmakeCameraGuardTest(unittest.TestCase):
    def test_configures_without_camera_sources_target(self) -> None:
        res = _configure_adapter(with_camera_sources=False)
        self.assertEqual(res.returncode, 0, msg=f"STDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}")
        self.assertIn(
            "Skipping gazebo_sim_camera: target 'camera_sources' is not defined",
            res.stdout,
        )
        self.assertIn("PROBE_GAZEBO_SIM_CAMERA=ABSENT", res.stdout)

    def test_configures_with_camera_sources_target(self) -> None:
        res = _configure_adapter(with_camera_sources=True)
        self.assertEqual(res.returncode, 0, msg=f"STDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}")
        self.assertNotIn("Skipping gazebo_sim_camera", res.stdout)
        self.assertIn("PROBE_GAZEBO_SIM_CAMERA=PRESENT", res.stdout)


if __name__ == "__main__":
    unittest.main()
