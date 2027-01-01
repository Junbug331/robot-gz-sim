# ROS 2 Lyrical + Gazebo Jetty simulator image (server + GUI viewer).
# Base image digest is pinned below in this Dockerfile; apt versions are pinned in docker/package_versions.env.
# Never installs nvidia-driver-* inside the image; uses GLVND + host nvidia-container-toolkit
# with Mesa llvmpipe software rendering fallback.
# Release builds may pass --build-arg BUILDER_BASE_IMAGE=... and RUNTIME_BASE_IMAGE=... to reuse
# prebuilt base layers from ghcr.io/junbug331/gazebo_sim (see scripts/release_image.sh).

ARG UBUNTU_BASE_IMAGE=ubuntu:26.04@sha256:a8417def3fc37c2d8cf513fe69ef871d415a45a27847779fae461c5047710edd
ARG BUILDER_BASE_IMAGE=builder_base
ARG RUNTIME_BASE_IMAGE=runtime_release_base

# ---------------------------------------------------------------------------
# Stage 1: shared runtime base (ROS 2 Lyrical + official vendored Gazebo Jetty + GLVND/Mesa)
# ---------------------------------------------------------------------------
FROM ${UBUNTU_BASE_IMAGE} AS runtime_base

ARG UBUNTU_APT_MIRROR=""
ARG ROS_APT_BASE_URL=http://packages.ros.org/ros2/ubuntu
ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

COPY docker/package_versions.env /etc/gazebo_sim_versions.env
COPY docker/ros2-archive-keyring.gpg /usr/share/keyrings/ros2-archive-keyring.gpg
COPY docker/ros-archive-keyring.gpg /usr/share/keyrings/ros-archive-keyring.gpg

RUN . /etc/gazebo_sim_versions.env \
    && read -r -a _arch_runtime_pkgs <<< "${ARCH_EXTRA_RUNTIME_PKGS}" \
    && [ "${#_arch_runtime_pkgs[@]}" -gt 0 ] \
    && _ubuntu_mirror="${UBUNTU_APT_MIRROR%/}" \
    && if [ -n "${_ubuntu_mirror}" ]; then \
        sed -i \
            -e "s|http://archive\.ubuntu\.com/ubuntu|${_ubuntu_mirror}|g" \
            -e "s|http://security\.ubuntu\.com/ubuntu|${_ubuntu_mirror}|g" \
            -e "s|http://ports\.ubuntu\.com/ubuntu-ports|${_ubuntu_mirror}|g" \
            /etc/apt/sources.list.d/ubuntu.sources; \
        echo "[gazebo_sim] Ubuntu APT source: mirror ${_ubuntu_mirror}"; \
    fi \
    && _ros_uri="${ROS_APT_BASE_URL%/}" \
    && [ -n "${_ros_uri}" ] \
    && apt-get update && apt-get install -y --no-install-recommends \
        "ca-certificates=${VER_CA_CERTIFICATES}" \
        "curl=${VER_CURL}" \
        "gnupg=${VER_GNUPG}" \
        "locales=${VER_LOCALES}" \
        "lsb-release=${VER_LSB_RELEASE}" \
    && locale-gen en_US.UTF-8 \
    && echo "${ROS2_GPG_KEY_SHA256}  /usr/share/keyrings/ros2-archive-keyring.gpg" | sha256sum -c - \
    && echo "${ROS_SNAPSHOT_GPG_KEY_SHA256}  /usr/share/keyrings/ros-archive-keyring.gpg" | sha256sum -c - \
    && chmod 0644 /usr/share/keyrings/ros2-archive-keyring.gpg /usr/share/keyrings/ros-archive-keyring.gpg \
    && if [[ "${_ros_uri}" == *snapshots.ros.org* ]]; then \
        _ros_keyring=/usr/share/keyrings/ros-archive-keyring.gpg; \
    else \
        _ros_keyring=/usr/share/keyrings/ros2-archive-keyring.gpg; \
    fi \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=${_ros_keyring}] ${_ros_uri} resolute main" \
         > /etc/apt/sources.list.d/ros2.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        "libzmq5=${VER_LIBZMQ5}" \
        "python3-zmq=${VER_PYTHON3_ZMQ}" \
        "python3-yaml=${VER_PYTHON3_YAML}" \
        "python3-numpy=${VER_PYTHON3_NUMPY}" \
        "libglvnd0=${VER_LIBGLVND0}" \
        "libegl1=${VER_LIBEGL1}" \
        "libglx0=${VER_LIBGLX0}" \
        "libopengl0=${VER_LIBOPENGL0}" \
        "libgl1-mesa-dri=${VER_LIBGL1_MESA_DRI}" \
        "libegl-mesa0=${VER_LIBEGL_MESA0}" \
        "mesa-utils=${VER_MESA_UTILS}" \
        "libxkbcommon-x11-0=${VER_LIBXKBCOMMON_X11_0}" \
        "libxcb-icccm4=${VER_LIBXCB_ICCCM4}" \
        "libxcb-image0=${VER_LIBXCB_IMAGE0}" \
        "libxcb-keysyms1=${VER_LIBXCB_KEYSYMS1}" \
        "libxcb-render-util0=${VER_LIBXCB_RENDER_UTIL0}" \
        "libxcb-xinerama0=${VER_LIBXCB_XINERAMA0}" \
        "xvfb=${VER_XVFB}" \
        "iproute2=${VER_IPROUTE2}" \
        "${_arch_runtime_pkgs[@]}" \
        "ros-lyrical-ros-core=${VER_ROS_CORE}" \
        "ros-lyrical-rclcpp=${VER_ROS_RCLCPP}" \
        "ros-lyrical-rosidl-default-runtime=${VER_ROS_ROSIDL_RUNTIME}" \
        "ros-lyrical-sensor-msgs=${VER_ROS_SENSOR_MSGS}" \
        "ros-lyrical-nav-msgs=${VER_ROS_NAV_MSGS}" \
        "ros-lyrical-geometry-msgs=${VER_ROS_GEOMETRY_MSGS}" \
        "ros-lyrical-std-srvs=${VER_ROS_STD_SRVS}" \
        "ros-lyrical-tf2-msgs=${VER_ROS_TF2_MSGS}" \
        "ros-lyrical-trajectory-msgs=${VER_ROS_TRAJECTORY_MSGS}" \
        "ros-lyrical-ros-gz=${VER_ROS_GZ}" \
        "ros-lyrical-ros-gz-bridge=${VER_ROS_GZ_BRIDGE}" \
        "ros-lyrical-ros-gz-sim=${VER_ROS_GZ_SIM}" \
        "ros-lyrical-simulation-interfaces=${VER_ROS_SIMULATION_INTERFACES}" \
        "ros-lyrical-rmw-zenoh-cpp=${VER_ROS_RMW_ZENOH_CPP}" \
        "ros-lyrical-zenoh-cpp-vendor=${VER_ROS_ZENOH_CPP_VENDOR}" \
        "ros-lyrical-xacro=${VER_ROS_XACRO}" \
        "ros-lyrical-robot-state-publisher=${VER_ROS_RSP}" \
        "ros-lyrical-gz-sim-vendor=${VER_GZ_SIM_VENDOR}" \
        "ros-lyrical-gz-gui-vendor=${VER_GZ_GUI_VENDOR}" \
        "ros-lyrical-gz-physics-vendor=${VER_GZ_PHYSICS_VENDOR}" \
        "ros-lyrical-gz-rendering-vendor=${VER_GZ_RENDERING_VENDOR}" \
        "ros-lyrical-gz-sensors-vendor=${VER_GZ_SENSORS_VENDOR}" \
        "ros-lyrical-gz-transport-vendor=${VER_GZ_TRANSPORT_VENDOR}" \
        "ros-lyrical-gz-msgs-vendor=${VER_GZ_MSGS_VENDOR}" \
        "ros-lyrical-gz-plugin-vendor=${VER_GZ_PLUGIN_VENDOR}" \
        "ros-lyrical-gz-math-vendor=${VER_GZ_MATH_VENDOR}" \
        "ros-lyrical-gz-common-vendor=${VER_GZ_COMMON_VENDOR}" \
        "ros-lyrical-gz-tools-vendor=${VER_GZ_TOOLS_VENDOR}" \
        "ros-lyrical-sdformat-vendor=${VER_SDFORMAT_VENDOR}" \
    && rm -rf /var/lib/apt/lists/* /usr/share/doc/* /usr/share/man/*

ENV LANG=en_US.UTF-8 LC_ALL=en_US.UTF-8

# ---------------------------------------------------------------------------
# Stage 2a: reusable builder base (compilers, dev headers, patched gz-transport)
# ---------------------------------------------------------------------------
FROM runtime_base AS builder_base

RUN . /etc/gazebo_sim_versions.env \
    && apt-get update && apt-get install -y --no-install-recommends \
        "build-essential=${VER_BUILD_ESSENTIAL}" \
        "cmake=${VER_CMAKE}" \
        "ninja-build=${VER_NINJA_BUILD}" \
        "pkg-config=${VER_PKG_CONFIG}" \
        "libzmq3-dev=${VER_LIBZMQ3_DEV}" \
        "cppzmq-dev=${VER_CPPZMQ_DEV}" \
        "libgtest-dev=${VER_LIBGTEST_DEV}" \
        "libspdlog-dev=${VER_LIBSPDLOG_DEV}" \
        "python3-colcon-common-extensions=${VER_COLCON}" \
        "ros-lyrical-ament-cmake=${VER_ROS_AMENT_CMAKE}" \
        "ros-lyrical-ament-cmake-gtest=${VER_ROS_AMENT_CMAKE_GTEST}" \
        "ros-lyrical-rosidl-default-generators=${VER_ROS_ROSIDL_GENERATORS}" \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/gazebo_sim_build
ARG BUILD_JOBS=6
COPY docker/patches/gz_transport_15_2_0_connect_routing_id.patch /tmp/transport.patch
RUN . /etc/gazebo_sim_versions.env \
    && . /opt/ros/lyrical/setup.bash \
    && curl --fail --silent --show-error --location "${GZ_TRANSPORT_SOURCE_URL}" -o /tmp/transport.tar.gz \
    && echo "${GZ_TRANSPORT_SOURCE_SHA256}  /tmp/transport.tar.gz" | sha256sum -c - \
    && mkdir transport \
    && tar -xf /tmp/transport.tar.gz --strip-components=1 -C transport \
    && patch --batch --fuzz=0 -p1 -d transport < /tmp/transport.patch \
    && ! grep -n 'sleep_for' transport/src/NodeShared.cc \
    && export DEB_CXXFLAGS_MAINT_APPEND=-DNDEBUG \
    && export CXXFLAGS="$(dpkg-buildflags --get CXXFLAGS) $(dpkg-buildflags --get CPPFLAGS)" \
    && export LDFLAGS="$(dpkg-buildflags --get LDFLAGS)" \
    && cmake -G Ninja -S transport -B transport_build -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_TESTING=OFF -DBUILD_DOCS=OFF -DSKIP_PYBIND11=ON -DCMAKE_SKIP_RPATH=ON \
        -DCMAKE_DISABLE_FIND_PACKAGE_zenohc=ON -DCMAKE_DISABLE_FIND_PACKAGE_zenohcxx=ON \
        -DCMAKE_DISABLE_FIND_PACKAGE_zenoh_cpp_vendor=ON \
    && cmake --build transport_build --target gz-transport -j "${BUILD_JOBS}" \
    && stock=/opt/ros/lyrical/opt/gz_transport_vendor/lib/libgz-transport.so.15.2.0 \
    && built="$(find transport_build -type f -name "${stock##*/}")" \
    && soname() { readelf -d "$1" | awk '/SONAME/ {print $NF}'; } \
    && [ "$(soname "$stock")" = '[libgz-transport.so.15]' ] \
    && [ "$(soname "$built")" = "$(soname "$stock")" ] \
    && api() { nm -D --defined-only "$1" | awk '$2 ~ /^[TDBR]$/ {print $3}' | LC_ALL=C sort; } \
    && api "$stock" > stock.api && api "$built" > built.api \
    && test -s stock.api && diff -u stock.api built.api \
    && needed() { readelf -d "$1" | awk '/\(NEEDED\)/ {print $NF}' | LC_ALL=C sort; } \
    && needed "$stock" > stock.needed && needed "$built" > built.needed \
    && test -s stock.needed && diff -u stock.needed built.needed \
    && rpath() { readelf -d "$1" | awk '/\((RUNPATH|RPATH)\)/ {print $NF}' | LC_ALL=C sort; } \
    && rpath "$stock" > stock.rpath && rpath "$built" > built.rpath \
    && diff -u stock.rpath built.rpath \
    && install --strip -m 0644 "$built" "$stock" \
    && rm -rf /tmp/transport.tar.gz /tmp/transport.patch transport transport_build stock.* built.*

# ---------------------------------------------------------------------------
# Stage 2b: compile Gazebo Jetty C++ plugins and ROS 2 Lyrical bridge + tests
# ---------------------------------------------------------------------------
FROM ${BUILDER_BASE_IMAGE} AS builder
WORKDIR /opt/gazebo_sim_build
ARG BUILD_JOBS=6

COPY policy/ /opt/gazebo_sim_build/policy/
COPY plugins/ /opt/gazebo_sim_build/plugins/
COPY cpp/orgo_lift/ /opt/gazebo_sim_build/cpp/orgo_lift/
COPY cpp/tests/test_orgo_deck.cpp /opt/gazebo_sim_build/cpp/tests/test_orgo_deck.cpp
COPY cpp/tests/orgo30_golden_frames.json /opt/gazebo_sim_build/cpp/tests/orgo30_golden_frames.json
COPY cpp/tests/test_walking_person_trajectory.cpp /opt/gazebo_sim_build/cpp/tests/test_walking_person_trajectory.cpp
COPY cpp/tests/test_depth_camera_raycaster.cpp /opt/gazebo_sim_build/cpp/tests/test_depth_camera_raycaster.cpp
COPY cpp/tests/test_swept_lidar_noise_model.cpp /opt/gazebo_sim_build/cpp/tests/test_swept_lidar_noise_model.cpp
COPY cpp/tests/test_diff_drive_odom_noise_model.cpp /opt/gazebo_sim_build/cpp/tests/test_diff_drive_odom_noise_model.cpp
COPY cpp/tests/test_async_wheel_clock_model.cpp /opt/gazebo_sim_build/cpp/tests/test_async_wheel_clock_model.cpp
COPY cpp/tests/test_battery_and_hold_policy.cpp /opt/gazebo_sim_build/cpp/tests/test_battery_and_hold_policy.cpp
COPY cpp/tests/test_wheel_speed_torque_controller.cpp /opt/gazebo_sim_build/cpp/tests/test_wheel_speed_torque_controller.cpp
COPY cpp/tests/test_sim_rate_scaler.cpp /opt/gazebo_sim_build/cpp/tests/test_sim_rate_scaler.cpp
COPY cpp/tests/test_imu_noise_model.cpp /opt/gazebo_sim_build/cpp/tests/test_imu_noise_model.cpp
COPY cpp/tests/test_camera_lens_distortion.cpp /opt/gazebo_sim_build/cpp/tests/test_camera_lens_distortion.cpp
COPY cpp/tests/test_fisheye_camera_remap.cpp /opt/gazebo_sim_build/cpp/tests/test_fisheye_camera_remap.cpp
COPY cpp/tests/test_camera_ae_awb.cpp /opt/gazebo_sim_build/cpp/tests/test_camera_ae_awb.cpp
COPY cpp/tests/test_arm_kinematics_and_encoder.cpp /opt/gazebo_sim_build/cpp/tests/test_arm_kinematics_and_encoder.cpp
COPY cpp/tests/test_arm_torque_controller.cpp /opt/gazebo_sim_build/cpp/tests/test_arm_torque_controller.cpp
COPY cpp/tests/test_tb3_arm_and_gripper.cpp /opt/gazebo_sim_build/cpp/tests/test_tb3_arm_and_gripper.cpp
COPY cpp/tests/test_ros2_diff_drive_adapter_policy.cpp /opt/gazebo_sim_build/cpp/tests/test_ros2_diff_drive_adapter_policy.cpp
COPY cpp/tests/test_ros2_camera_and_arm_policy.cpp /opt/gazebo_sim_build/cpp/tests/test_ros2_camera_and_arm_policy.cpp
COPY cpp/tests/test_stereo_depth_noise_model.cpp /opt/gazebo_sim_build/cpp/tests/test_stereo_depth_noise_model.cpp
COPY cpp/tests/test_primitive_raycaster_parity.cpp /opt/gazebo_sim_build/cpp/tests/test_primitive_raycaster_parity.cpp
COPY cpp/tests/test_contact_monitor.cpp /opt/gazebo_sim_build/cpp/tests/test_contact_monitor.cpp
COPY cpp/tests/test_hot_path_optimizations.cpp /opt/gazebo_sim_build/cpp/tests/test_hot_path_optimizations.cpp
COPY cpp/tests/test_lidar_surface_texture.cpp /opt/gazebo_sim_build/cpp/tests/test_lidar_surface_texture.cpp
COPY cpp/tests/test_perf_wave2.cpp /opt/gazebo_sim_build/cpp/tests/test_perf_wave2.cpp
COPY cpp/tests/test_wheel_cmd_trace.cpp /opt/gazebo_sim_build/cpp/tests/test_wheel_cmd_trace.cpp
COPY cpp/tests/test_lidar_acquisition_timing.cpp /opt/gazebo_sim_build/cpp/tests/test_lidar_acquisition_timing.cpp
COPY cpp/tests/test_body_disturbance_policy.cpp /opt/gazebo_sim_build/cpp/tests/test_body_disturbance_policy.cpp
COPY cpp/tests/test_camera_delivery_policy.cpp /opt/gazebo_sim_build/cpp/tests/test_camera_delivery_policy.cpp
COPY models/ /opt/gazebo_sim_build/models/
COPY worlds/ /opt/gazebo_sim_build/worlds/
COPY scripts/tests/test_stop_bound.py /opt/gazebo_sim_build/scripts/tests/test_stop_bound.py
COPY scripts/checks/check_gazebo_sim_meshes.py /opt/gazebo_sim_build/scripts/checks/check_gazebo_sim_meshes.py
COPY ros2_ws/src/ /opt/gazebo_sim_build/ros2_ws/src/
COPY cpp/tests/gazebo_stop_bound_oracle.cpp /opt/gazebo_sim_build/cpp/tests/gazebo_stop_bound_oracle.cpp
COPY cpp/tests/golden_frames.json /opt/gazebo_sim_build/golden_frames.json

RUN . /opt/ros/lyrical/setup.bash \
    && cmake -G Ninja -S /opt/gazebo_sim_build/policy -B /opt/gazebo_sim_build/policy_build \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/opt/gazebo_sim_install \
    && cmake --install /opt/gazebo_sim_build/policy_build \
    && CMAKE_PREFIX_PATH="/opt/gazebo_sim_install:${CMAKE_PREFIX_PATH:-}" \
       cmake -G Ninja -S /opt/gazebo_sim_build/plugins -B /opt/gazebo_sim_build/plugins_build \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/opt/gazebo_sim_install \
    && nice -n 10 cmake --build /opt/gazebo_sim_build/plugins_build -j "${BUILD_JOBS}" \
    && ctest --test-dir /opt/gazebo_sim_build/plugins_build -j "${BUILD_JOBS}" --output-on-failure --no-tests=error \
    && python3 -B /opt/gazebo_sim_build/scripts/checks/check_gazebo_sim_meshes.py \
        --module-root /opt/gazebo_sim_build \
    && python3 -B /opt/gazebo_sim_build/scripts/tests/test_stop_bound.py \
        --cpp-oracle /opt/gazebo_sim_build/plugins_build/gazebo_stop_bound_oracle \
        --xacro /opt/gazebo_sim_build/models/generic_diff_drive/generic_diff_drive.urdf.xacro \
        --world /opt/gazebo_sim_build/worlds/basic/calibration_room.sdf \
    && cmake --install /opt/gazebo_sim_build/plugins_build

RUN . /opt/ros/lyrical/setup.bash \
    && export CMAKE_PREFIX_PATH="/opt/gazebo_sim_install:${CMAKE_PREFIX_PATH:-}" \
    && cd /opt/gazebo_sim_build/ros2_ws \
    && CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS}" nice -n 10 colcon build \
        --merge-install \
        --install-base /opt/gazebo_sim_ws/install \
        --executor sequential \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
    && GZS1_GOLDEN_FRAMES_JSON=/opt/gazebo_sim_build/golden_frames.json colcon test \
        --merge-install \
        --install-base /opt/gazebo_sim_ws/install \
        --return-code-on-test-failure \
        --event-handlers console_direct+ \
    && python3 -O /opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/scripts/gzs1_wire.py \
        /opt/gazebo_sim_build/golden_frames.json

# ---------------------------------------------------------------------------
# Stage 2b: pinned official gazebosim/jetty_demo (Apache-2.0) warehouse assets
# ---------------------------------------------------------------------------
FROM runtime_base AS jetty_demo_assets
ARG INCLUDE_JETTY_DEMO=1
RUN mkdir -p /opt/jetty_demo_stage/licenses /opt/jetty_demo_stage/models/jetty_demo /opt/jetty_demo_stage/worlds/warehouse \
    && if [ "${INCLUDE_JETTY_DEMO}" = "1" ]; then \
        . /etc/gazebo_sim_versions.env \
        && [ -n "${JETTY_DEMO_COMMIT}" ] && [ -n "${JETTY_DEMO_URL}" ] && [ -n "${JETTY_DEMO_SHA256}" ] \
        && curl --fail --silent --show-error --location "${JETTY_DEMO_URL}" -o /tmp/jetty_demo.tar.gz \
        && echo "${JETTY_DEMO_SHA256}  /tmp/jetty_demo.tar.gz" | sha256sum -c - \
        && mkdir -p /tmp/jetty_demo_src \
        && tar -xzf /tmp/jetty_demo.tar.gz --strip-components=1 -C /tmp/jetty_demo_src \
        && install -m 0644 /tmp/jetty_demo_src/LICENSE /opt/jetty_demo_stage/licenses/jetty_demo_LICENSE \
        && cp -a /tmp/jetty_demo_src/jetty_demo/models/. /opt/jetty_demo_stage/models/jetty_demo/ \
        && install -m 0644 /tmp/jetty_demo_src/jetty_demo/worlds/jetty.sdf /opt/jetty_demo_stage/worlds/warehouse/jetty_demo.sdf \
        && rm -rf /tmp/jetty_demo.tar.gz /tmp/jetty_demo_src; \
    fi

# ---------------------------------------------------------------------------
# Stage 2d: reusable runtime release base (runtime_base + pinned jetty_demo assets)
# ---------------------------------------------------------------------------
FROM runtime_base AS runtime_release_base
COPY --from=jetty_demo_assets /opt/jetty_demo_stage/licenses/ /opt/gazebo_sim/licenses/
COPY --from=jetty_demo_assets /opt/jetty_demo_stage/models/jetty_demo/ /opt/gazebo_sim/models/jetty_demo/
COPY --from=jetty_demo_assets /opt/jetty_demo_stage/worlds/ /opt/gazebo_sim/worlds/

# ---------------------------------------------------------------------------
# Stage 3: lean non-root runtime image with localhost-confined ROS 2 & Gazebo
# ---------------------------------------------------------------------------
FROM ${RUNTIME_BASE_IMAGE} AS runtime

ARG GAZEBO_SIM_GIT_SHA=unknown
ARG GAZEBO_SIM_MODEL_FP=""
LABEL org.opencontainers.image.source="https://github.com/Junbug331/robot-gz-sim" \
      org.opencontainers.image.version="1.0.0" \
      gazebo_sim.protocol_version="1" \
      gazebo_sim.git_sha="${GAZEBO_SIM_GIT_SHA}" \
      gazebo_sim.model_fingerprints="${GAZEBO_SIM_MODEL_FP}"

COPY --from=builder /opt/ros/lyrical/opt/gz_transport_vendor/lib/libgz-transport.so.15.2.0 /opt/ros/lyrical/opt/gz_transport_vendor/lib/
COPY --from=builder /opt/gazebo_sim_install /opt/gazebo_sim_install
COPY --from=builder /opt/gazebo_sim_ws/install /opt/gazebo_sim_ws/install
COPY VERSION /opt/gazebo_sim/VERSION
COPY cpp/tests/golden_frames.json /opt/gazebo_sim/golden_frames.json
COPY models/ /opt/gazebo_sim/models/
COPY worlds/ /opt/gazebo_sim/worlds/
COPY ros2_examples/ /opt/gazebo_sim/ros2_examples/
COPY examples/ros2_probe/ /opt/gazebo_sim/examples/ros2_probe/
COPY python/ /opt/gazebo_sim/python/
COPY examples/python_prototype/ /opt/gazebo_sim/examples/python_prototype/
COPY docker/zenoh/ /opt/gazebo_sim/zenoh/
COPY fleets/ /opt/gazebo_sim/fleets/
COPY scripts/runtime/can_lift_auto_raise.py /opt/gazebo_sim/scripts/can_lift_auto_raise.py
COPY scripts/runtime/virtual_io_board.py /opt/gazebo_sim/scripts/virtual_io_board.py
COPY scripts/runtime/virtual_io_lib /opt/gazebo_sim/scripts/virtual_io_lib
COPY scripts/runtime/fleet_allocator.py /opt/gazebo_sim/scripts/fleet_allocator.py
COPY scripts/runtime/fleet_seed.py /opt/gazebo_sim/scripts/fleet_seed.py
COPY scripts/runtime/fleet_ctl.py /opt/gazebo_sim/scripts/fleet_ctl.py
COPY scripts/runtime/gzs1_edge_relay.py /opt/gazebo_sim/scripts/gzs1_edge_relay.py
COPY scripts/runtime/sim_clock_client.py /opt/gazebo_sim/scripts/sim_clock_client.py
COPY scripts/runtime/sensor_switch.py /opt/gazebo_sim/scripts/sensor_switch.py
COPY scripts/runtime/drive_fault_switch.py /opt/gazebo_sim/scripts/drive_fault_switch.py
COPY scripts/runtime/body_disturbance_ctl.py /opt/gazebo_sim/scripts/body_disturbance_ctl.py
COPY scripts/checks/check_real_vs_sim_fidelity.py /opt/gazebo_sim/scripts/check_real_vs_sim_fidelity.py
COPY scripts/checks/check_fleet_config.py /opt/gazebo_sim/scripts/check_fleet_config.py
COPY scripts/checks/check_camera_sensors.py /opt/gazebo_sim/scripts/check_camera_sensors.py
COPY scripts/checks/check_world_primitives.py /opt/gazebo_sim/scripts/check_world_primitives.py
COPY scripts/generators/generate_world_map.py /opt/gazebo_sim/scripts/generate_world_map.py
COPY scripts/generators/simplify_jetty_collisions.py /opt/gazebo_sim/scripts/simplify_jetty_collisions.py
COPY scripts/runtime/export_occupancy_grid.py /opt/gazebo_sim/scripts/export_occupancy_grid.py
COPY scripts/runtime/apply_caster_swivel_profile.py /opt/gazebo_sim/scripts/apply_caster_swivel_profile.py
COPY docker/entrypoint.sh /usr/local/bin/gazebo_sim_entrypoint.sh
COPY docker/container_launch.sh /usr/local/bin/gazebo_sim_container_launch.sh
COPY scripts/runtime/pid_guard.sh /usr/local/bin/pid_guard.sh
COPY scripts/runtime/tcp_uds_relay.py /usr/local/bin/tcp_uds_relay.py
RUN chmod +x /usr/local/bin/gazebo_sim_entrypoint.sh \
        /usr/local/bin/gazebo_sim_container_launch.sh \
        /usr/local/bin/pid_guard.sh \
        /usr/local/bin/tcp_uds_relay.py \
        /opt/gazebo_sim/scripts/can_lift_auto_raise.py \
        /opt/gazebo_sim/scripts/virtual_io_board.py \
        /opt/gazebo_sim/scripts/sensor_switch.py \
        /opt/gazebo_sim/scripts/drive_fault_switch.py \
        /opt/gazebo_sim/scripts/body_disturbance_ctl.py \
        /opt/gazebo_sim/scripts/generate_world_map.py \
        /opt/gazebo_sim/scripts/simplify_jetty_collisions.py \
        /opt/gazebo_sim/scripts/export_occupancy_grid.py \
        /opt/gazebo_sim/scripts/apply_caster_swivel_profile.py \
        /opt/gazebo_sim/examples/ros2_probe/ros2_sample_probe.py \
        /opt/gazebo_sim/examples/python_prototype/smart_cart_follow_proto.py \
        /opt/gazebo_sim/examples/python_prototype/surge_nav_proto.py \
        /opt/gazebo_sim/examples/python_prototype/manipulator_arm_proto.py \
    && if [ -d /opt/gazebo_sim/models/jetty_demo/Distribution_Warehouse ]; then \
        python3 -B /opt/gazebo_sim/scripts/simplify_jetty_collisions.py \
            --src /opt/gazebo_sim/models/jetty_demo \
            --dst /opt/gazebo_sim/models/jetty_demo_dart \
            --report-json /opt/gazebo_sim/models/jetty_demo_dart/collision_audit.json \
        && python3 -B /opt/gazebo_sim/scripts/generate_world_map.py \
            --world /opt/gazebo_sim/worlds/warehouse/jetty_warehouse_dynamic.sdf \
            --resource-path /opt/gazebo_sim/models:/opt/gazebo_sim/models/jetty_demo \
            --write-map /opt/gazebo_sim/worlds/warehouse/jetty_warehouse_dynamic.pcd \
        && python3 -B /opt/gazebo_sim/scripts/generate_world_map.py \
            --world /opt/gazebo_sim/worlds/warehouse/jetty_demo_warehouse.sdf \
            --resource-path /opt/gazebo_sim/models:/opt/gazebo_sim/models/jetty_demo \
            --write-map /opt/gazebo_sim/worlds/warehouse/jetty_demo_warehouse.pcd \
        && python3 -B /opt/gazebo_sim/scripts/generate_world_map.py \
            --world /opt/gazebo_sim/worlds/warehouse/jetty_demo.sdf \
            --resource-path /opt/gazebo_sim/models:/opt/gazebo_sim/models/jetty_demo \
            --ignore-unresolved-includes \
            --write-map /opt/gazebo_sim/worlds/warehouse/jetty_demo.pcd; \
    fi \
    && (cd /opt/gazebo_sim && find models -maxdepth 2 -type f \( -name 'model.yaml' -o -name '*.urdf.xacro' \) | LC_ALL=C sort | xargs sha256sum > /opt/gazebo_sim/model_fingerprints.sha256) \
    && if [ -n "${GAZEBO_SIM_MODEL_FP}" ]; then \
        _actual_fp="$(awk '{printf "%s%s=%s", (NR>1?";":""), $2, $1}' /opt/gazebo_sim/model_fingerprints.sha256)"; \
        if [ "${_actual_fp}" != "${GAZEBO_SIM_MODEL_FP}" ]; then \
            echo "FATAL: GAZEBO_SIM_MODEL_FP build-arg mismatch against /opt/gazebo_sim/model_fingerprints.sha256" >&2; \
            exit 1; \
        fi; \
    fi \
    && groupadd --gid 1234 gazebo \
    && useradd --uid 1234 --gid 1234 --create-home --shell /bin/bash gazebo \
    && chown -R 1234:1234 /opt/gazebo_sim_install /opt/gazebo_sim_ws /opt/gazebo_sim

ENV GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/gazebo_sim_install/lib \
    GZ_SIM_RESOURCE_PATH=/opt/gazebo_sim/models:/opt/gazebo_sim/models/simready:/opt/gazebo_sim/models/jetty_demo:/opt/gazebo_sim/worlds:/opt/gazebo_sim/worlds/basic:/opt/gazebo_sim/worlds/warehouse:/opt/gazebo_sim/worlds/factory:/opt/gazebo_sim/worlds/docking:/opt/gazebo_sim/worlds/human_interaction:/opt/gazebo_sim/worlds/rolltainer:/opt/gazebo_sim/worlds/cp_on_cells:/opt/gazebo_sim/worlds/narrow_passage:/opt/gazebo_sim/worlds/vision_lidar \
    NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute \
    PYTHONPATH=/opt/gazebo_sim/python \
    PYTHONUNBUFFERED=1 \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    ROS_DOMAIN_ID=77 \
    GZ_IP=127.0.0.1 \
    GZ_PARTITION=gazebo_sim_local \
    GZS1_GOLDEN_FRAMES_JSON=/opt/gazebo_sim/golden_frames.json

USER 1234:1234

ENTRYPOINT ["/usr/local/bin/gazebo_sim_entrypoint.sh"]
CMD ["ros2", "launch", "gazebo_sim_bridge", "generic_diff_drive_sim.launch.py"]
