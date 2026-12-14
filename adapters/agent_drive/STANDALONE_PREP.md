# Option B Side-by-Side Separation Readiness Checklist (`robot-gz-sim` <-> `agent_drive`)

This checklist audits every remaining nested-submodule path assumption in `adapters/agent_drive/` and `agent_drive/CMakeLists.txt` so moving `robot-gz-sim` side-by-side (`~/agent_drive_ws/robot-gz-sim` beside `~/agent_drive_ws/agent_drive`) is a clean, deterministic, low-risk lane.

---

## 1. Current State Summary

- **Already standalone-ready:**
  - `CMakeLists.txt` (top-level `robot-gz-sim`): 100% self-contained (`${CMAKE_CURRENT_SOURCE_DIR}` only, zero `agent_drive` references).
  - `adapters/agent_drive/scripts/adapter_workspace.sh`: ALREADY resolves `SIM_DIR` from `SCRIPT_DIR/../../..` and auto-detects `AGENT_DRIVE_ROOT` with deterministic precedence: `--agent-drive-root <path>` -> `AGENT_DRIVE_ROOT` env -> nested `SIM_DIR/../..` -> sibling `SIM_DIR/../agent_drive`.
  - `adapters/agent_drive/scripts/run_gazebo_robot.sh` and `stage_robot_profile.py`: already delegate workspace resolution to `adapter_workspace.sh` / explicit `--gazebo-dir` + `--sim-dir`.
- **Remaining nested-path assumptions (must be parameterized for Option B):**
  - `adapters/agent_drive/CMakeLists.txt` (3 paths)
  - `adapters/agent_drive/arm/driver.cmake` (1 path)
  - `adapters/agent_drive/tests/CMakeLists.txt` (18 paths)
  - `agent_drive/CMakeLists.txt` (4 paths)
  - `adapters/agent_drive/scripts/verify_agent_drive_on_gate.sh` (build-tree binary paths)
  - A handful of adapter Python tests that compute `REPO_ROOT = SIM_ROOT/../..`

---

## 2. Exact CMake Variables Required

Standardize on two explicit, cacheable CMake path variables with backward-compatible nested defaults:

| Variable | Owner | Default (Nested Submodule) | Option B (Side-by-Side) Value |
|---|---|---|---|
| `ROBOT_GZ_SIM_DIR` | `agent_drive/CMakeLists.txt` | `${CMAKE_SOURCE_DIR}/sim/robot-gz-sim` if present, else `${CMAKE_SOURCE_DIR}/../robot-gz-sim` | `-DROBOT_GZ_SIM_DIR=/abs/path/to/robot-gz-sim` (or auto sibling) |
| `AGENT_DRIVE_DIR` | `adapters/agent_drive/CMakeLists.txt` | `${CMAKE_SOURCE_DIR}` (when included via `add_subdirectory` from `agent_drive`) | `-DAGENT_DRIVE_DIR=/abs/path/to/agent_drive` |
| `ROBOT_GZ_SIM_ROOT` | internal in `adapters/agent_drive/CMakeLists.txt` | `get_filename_component(ROBOT_GZ_SIM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)` | Automatically resolves to standalone `robot-gz-sim` root (zero configuration needed) |

---

## 3. File-by-File Migration Checklist

### A. `adapters/agent_drive/CMakeLists.txt`

- [ ] Define at top of file:
  ```cmake
  get_filename_component(ROBOT_GZ_SIM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
  if(NOT DEFINED AGENT_DRIVE_DIR OR "${AGENT_DRIVE_DIR}" STREQUAL "")
      set(AGENT_DRIVE_DIR "${CMAKE_SOURCE_DIR}" CACHE PATH "Path to agent_drive source root")
  endif()
  ```
- [ ] **Line 22:** Replace `${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/cpp` with `${ROBOT_GZ_SIM_ROOT}/cpp`.
- [ ] **Line 51:** Replace `${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/policy/include` with `${ROBOT_GZ_SIM_ROOT}/policy/include`.
- [ ] **Line 68:** Replace `${CMAKE_SOURCE_DIR}/app` with `${AGENT_DRIVE_DIR}/app`.

### B. `adapters/agent_drive/arm/driver.cmake`

- [ ] **Line 11:** Replace `${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/cpp/include` with `${CMAKE_CURRENT_LIST_DIR}/../../../cpp/include` (relative to `arm/driver.cmake`, works in both nested and side-by-side layouts).

### C. `adapters/agent_drive/tests/CMakeLists.txt`

- [ ] Inherit `ROBOT_GZ_SIM_ROOT` and `AGENT_DRIVE_DIR` from parent `adapters/agent_drive/CMakeLists.txt` (with fallback `get_filename_component(ROBOT_GZ_SIM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)`).
- [ ] Replace all **16** `${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/...` references (lines 20, 21, 29, 78, 100, 102, 108, 112, 116, 120, 128, 132, 136, 137, 141, 142, 163) with `${ROBOT_GZ_SIM_ROOT}/...`.
- [ ] **Line 41:** Replace `GAZEBO_REPO_ROOT="${CMAKE_SOURCE_DIR}"` with `GAZEBO_REPO_ROOT="${AGENT_DRIVE_DIR}"` (and verify `gazebo_serial_pty_tests.cpp` / `gazebo_serial_wire_tests.cpp` only use `GAZEBO_REPO_ROOT` for `agent_drive` paths, or pass `GAZEBO_SIM_ROOT="${ROBOT_GZ_SIM_ROOT}"` separately if they read files under `robot-gz-sim`).
- [ ] **Line 59:** Replace `${CMAKE_SOURCE_DIR}/app/collision/DepthImage.cpp` with `${AGENT_DRIVE_DIR}/app/collision/DepthImage.cpp`.

### D. `agent_drive/CMakeLists.txt` (Coordinated `agent_drive` Lane)

- [ ] **Lines 224-236:** Introduce `set(ROBOT_GZ_SIM_DIR "" CACHE PATH ...)` with fallback order:
  1. explicit `-DROBOT_GZ_SIM_DIR=<path>`
  2. `${CMAKE_SOURCE_DIR}/sim/robot-gz-sim` (legacy nested submodule)
  3. `${CMAKE_SOURCE_DIR}/../robot-gz-sim` (Option B side-by-side sibling)
- [ ] Set `set(AGENT_DRIVE_DIR "${CMAKE_SOURCE_DIR}")` before including adapter subdirectories.
- [ ] **Line 236:** `set(ROBOT_MANIPULATOR_EXTRA_DRIVER_DIRS "${ROBOT_GZ_SIM_DIR}/adapters/agent_drive/arm")`.
- [ ] **Lines 512-513:** Pass explicit binary directories (required by CMake whenever `add_subdirectory` points outside `${CMAKE_SOURCE_DIR}`):
  ```cmake
  add_subdirectory("${ROBOT_GZ_SIM_DIR}" "${CMAKE_BINARY_DIR}/gazebo_sim")
  add_subdirectory("${ROBOT_GZ_SIM_DIR}/adapters/agent_drive" "${CMAKE_BINARY_DIR}/gazebo_sim_adapter")
  ```

### E. Scripts & Tests

- [ ] **`adapters/agent_drive/scripts/verify_agent_drive_on_gate.sh` (lines 201-232):** Resolve `gazebo_serial_bridge`, `gazebo_live_link_smoke`, and `gazebo_stop_bound_oracle` from `${BUILD_DIR}/gazebo_sim_adapter/` with fallback to `${BUILD_DIR}/sim/robot-gz-sim/adapters/agent_drive/` during transition.
- [ ] **`adapters/agent_drive/tests/test_run_gazebo_robot_gpu_default.py` (line 15-20):** Already degrades gracefully when `REAL_CHECKED_MKTEMP` is absent; verify `test_gazebo_model_conformance.py` and `test_adapter_cmake_camera_guard.py` do not fail when `SIM_ROOT/../..` is not an `agent_drive` tree.

---

## 4. Verification Commands for Option B Cutover

Once the checklist above is applied in the Option B lane, run all four proofs:

1. **Standalone `robot-gz-sim` CMake + CTest (zero `agent_drive` checkout present):**
   ```bash
   cmake -S /path/to/robot-gz-sim -B /tmp/build_gz_standalone -G Ninja -DGAZEBO_SIM_BUILD_SIMULATOR=OFF
   cmake --build /tmp/build_gz_standalone
   ctest --test-dir /tmp/build_gz_standalone --output-on-failure
   ```
2. **Side-by-side `agent_drive` build with `-DBUILD_ROS_GAZEBO_SIM=ON -DROBOT_GZ_SIM_DIR=...` (inside `agent_drive` Docker container):**
   ```bash
   cmake -S /root/agent_drive -B /tmp/build_ad_optb -G Ninja \
     -DBUILD_ROS_GAZEBO_SIM=ON -DGAZEBO_SIM_BUILD_SIMULATOR=OFF \
     -DROBOT_GZ_SIM_DIR=/root/robot-gz-sim -DAGENT_DRIVE_DIR=/root/agent_drive
   cmake --build /tmp/build_ad_optb --target agent_drive_web_live gazebo_serial_bridge
   ctest --test-dir /tmp/build_ad_optb -L gazebo --output-on-failure
   ```
3. **Default `agent_drive` build with `-DBUILD_ROS_GAZEBO_SIM=OFF` (no `robot-gz-sim` needed at all):**
   - Confirm zero references to `ROBOT_GZ_SIM_DIR` or `gazebo` tests when `OFF`.
4. **Adapter launcher smoke from side-by-side layout:**
   ```bash
   /path/to/robot-gz-sim/adapters/agent_drive/scripts/run_gazebo_robot.sh \
     --agent-drive-root /path/to/agent_drive \
     --robot kt_cart_oci --world worker_follow.sdf --enable-worker-track --headless --sim-only --dry-run
   ```
