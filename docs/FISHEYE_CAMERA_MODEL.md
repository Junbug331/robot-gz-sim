# Realistic Kannala-Brandt Fisheye Camera Simulation

`robot-gz-sim` provides a generic, calibration-exact circular fisheye camera model for Gazebo Jetty (`gz-sim 10` / OGRE2) that reproduces calibrated OpenCV 4-term Kannala-Brandt optics, off-center principal points, anisotropic focal lengths, circular aperture vignetting, natural peripheral illumination rolloff, optional recessed lens-barrel shading, and Gaussian sensor noise.

## Why Native `wideanglecamera` Alone Is Not Enough

Stock Gazebo OGRE2 `<sensor type="wideanglecamera">` renders a 6-face GPU cubemap and evaluates a 1-parameter radial mapping in `wide_lens_map_fp.glsl`:

$$r = c_1 f \cdot \operatorname{fun}\!\left(\frac{\theta}{c_2} + c_3\right)$$

While fast on GPU, stock `wideanglecamera` has four fidelity gaps relative to a calibrated real-world fisheye camera:

1. **Centered optical axis only:** assumes principal point $(c_x, c_y) = (W/2, H/2)$. Real cameras routinely exhibit 30–60 px optical-center offsets (producing asymmetric cropping at the top/bottom of a 16:9 sensor).
2. **Isotropic 1-parameter mapping:** cannot represent anisotropic focal lengths ($f_x \neq f_y$) or the 4-term OpenCV Kannala-Brandt radial polynomial:
   $$\theta_d = \theta\left(1 + k_1 \theta^2 + k_2 \theta^4 + k_3 \theta^6 + k_4 \theta^8\right)$$
   which causes 15–25 px radial error near the image circle edge even after fixing the focal length.
3. **No mechanical aperture / barrel profile:** stock `cutoff_angle` applies a single sharp 0.02-unit smoothstep in `fragPos` without configurable clear-circle radius, feather width, natural $\cos^n(\theta)$ illumination falloff, or recessed lens-barrel ambient rim reflection.
4. **Inaccurate `CameraInfo`:** stock `WideAngleCameraSensor` does not publish the calibrated `EQUIDISTANT` distortion vector $[k_1, k_2, k_3, k_4]$ and scaled $(f_x, f_y, c_x, c_y)$ matrix.

## Two-Stage Optical Pipeline

`robot-gz-sim` solves all four gaps without patching upstream `gz-rendering`:

### Stage 1 — Oversampled GPU Cubemap Equidistant Capture
A standard `<sensor type="wideanglecamera">` renders a square $S \times S$ equidistant raw image onto an internal topic (`<name>/raw_equidistant`) with `scale_to_hfov=false`, `c1=1`, `c2=1`, `c3=0`, `fun=id`, and $f_{\text{raw}} = 1 / \theta_{\text{cutoff}}$ (default $\theta_{\text{cutoff}} = 1.56\text{ rad} \approx 89.4^\circ$, `env_texture_size=1024`). Packing the full hemisphere into the inscribed circle of a square texture maximizes angular pixel density and avoids wasted fill rate on black borders.

In OGRE2's `wide_lens_map_vs.glsl`, pixel $(u_{\text{src}}, v_{\text{src}})$ maps to optical ray direction $(\hat{r}_x, \hat{r}_y, \hat{r}_z)$ (with $+X$ right, $+Y$ down, $+Z$ forward) via:

$$u_{\text{src}} = \left(\frac{S}{2} - 0.5\right) + \left(\frac{S}{2} f_{\text{raw}} \theta\right) \frac{\hat{r}_x}{\sin\theta}, \qquad v_{\text{src}} = \left(\frac{S}{2} - 0.5\right) + \left(\frac{S}{2} f_{\text{raw}} \theta\right) \frac{\hat{r}_y}{\sin\theta}$$

### Stage 2 — Exact Kannala-Brandt Remap (`libFisheyeCameraPlugin.so`)
`gazebo_sim::FisheyeCameraPlugin` (backed by the pure-C++17 header `policy/include/gazebo_sim_policy/FisheyeCameraRemap.h` and `CameraLensDistortion.h`) subscribes to the raw equidistant stream on its `gz-transport` thread (never blocking the 1 kHz physics step):

1. **Resolution-aware intrinsic scaling:** Given calibration resolution $(W_{\text{cal}}, H_{\text{cal}})$ and runtime output $(W, H)$ with $s_x = W / W_{\text{cal}}$, $s_y = H / H_{\text{cal}}$:
   $$f_x' = f_x s_x, \quad f_y' = f_y s_y, \quad c_x' = (c_x + 0.5) s_x - 0.5, \quad c_y' = (c_y + 0.5) s_y - 0.5$$
2. **Precomputed LUT & active row spans:** At configure time (or on source size change), each output pixel $(u, v)$ is inverted through `CameraLensModel::pixelToOpticalRay(u, v)` using damped bracketed Newton iteration over the exact 4-term Kannala-Brandt polynomial, mapped to bilinear source coordinates $(u_{\text{src}}, v_{\text{src}})$, and stored in a compact per-row span LUT. Pixels outside the circular aperture are skipped completely (`memset` to black).
3. **Aperture, natural vignette, barrel rim, and noise:**
   - Inside `image_circle_radius_px`, geometry is 100% unperturbed Kannala-Brandt with optional natural peripheral shading $1 - \alpha(1 - \cos^2\theta)$.
   - Across `vignette_feather_px`, transmission rolls off via a $C^1$ cubic smoothstep.
   - Optionally, between `image_circle_radius_px` and `barrel_rim_outer_px`, `barrel_rim_gain` models dim ambient light reflected off a recessed lens bezel before fading smoothly to pure black outside `barrel_rim_outer_px`.
   - Optional deterministic Gaussian pixel noise (`noise_stddev`, `noise_seed`) is sampled via a precomputed RNG table (`RngSeedPolicy`).
4. **Synchronized output topics:** Publishes the remapped `gz.msgs.Image` (`RGB_INT8`) on `output_topic` and an exact `gz.msgs.CameraInfo` (`Distortion::EQUIDISTANT`, scaled $K$, $P$, $R=I$, and $[k_1, k_2, k_3, k_4]$) on `output_camera_info_topic` with the exact original simulation timestamp and `frame_id`. Both ROS 2 (`ros_gz_bridge`) and GZS1 (`GazeboSimLinkBridge`) consume the public topics transparently.

## Reusing `<xacro:fisheye_camera>` in Any Robot Model

Include `models/common/fisheye_camera.urdf.xacro` and instantiate one macro call with your calibrated OpenCV fisheye parameters:

```xml
<xacro:include filename="../common/fisheye_camera.urdf.xacro"/>

<xacro:fisheye_camera
    name="camera_fisheye"
    parent="base_link"
    xyz="0.40 0.00 0.18"
    rpy="0.0 -0.78 0.0"
    image_topic="/camera_fisheye/image"
    camera_info_topic="/camera_fisheye/camera_info"
    width="$(arg camera_width)"
    height="$(arg camera_height)"
    fps="$(arg camera_fps)"
    calib_width="1920"
    calib_height="1080"
    fx="450.0" fy="450.0" cx="960.0" cy="540.0"
    k1="-0.028" k2="0.010" k3="-0.016" k4="0.007"
    env_texture_size="1024"
    image_circle_radius_px="558.0"
    vignette_feather_px="26.0"
    barrel_rim_outer_px="644.0"
    barrel_rim_feather_px="22.0"
    barrel_rim_gain="0.28"
    natural_vignette_strength="0.20"
    noise_stddev="0.005"/>
```

Set `image_circle_radius_px="0.0"` to disable circular masking, or set `barrel_rim_gain="0.0"` for a clean sharp circular aperture with no recessed bezel ring.

## Verification

- **Unit tests:** `cpp/tests/test_fisheye_camera_remap.cpp` verifies sub-0.25 px centroid RMSE against `CameraLensModel::project` across the active field, resolution scaling, circular aperture/barrel/vignette profile, deterministic noise seeding, dynamic source resize, and invalid configuration refusal.
- **Live GPU optical verification (RTX 4060, `1920x1080`, `env_texture_size=1024`):**
  - 3D checkerboard (54 inner corners spanning up to `52.9 deg` off-axis) rendered by Gazebo Jetty through `libFisheyeCameraPlugin.so` achieved **`0.238 px` RMSE** (`0.216 px` mean, `0.417 px` max, `< 0.013 px` bias) against OpenCV `cv2.fisheye.projectPoints` at exact ground-truth pose (`rvec=0, tvec=0`).
  - `cv2.fisheye.undistortImage` rectified the 3D checkerboard rows to **`0.208 px`** straight-line deviation RMSE.
  - Steady GPU real-time factor (`worker_follow.sdf`, both `camera_0` and `camera_4` active at `30 Hz`): **`1.000`** at `640x360` and **`1.000`** at `1920x1080`.

## Opt-in Pixel-Driven Auto-Exposure / AWB & Smart-Cart Follow Realism (`094225Z`)

For Smart-Cart camera-follow realism tests (off by default on every existing robot and world), `FisheyeCameraPlugin` supports an opt-in pixel-driven `CameraAutoExposureAwb` module (`policy/include/gazebo_sim_policy/CameraAutoExposureAwb.h`, unit-tested in `cpp/tests/test_camera_ae_awb.cpp`). All parameters live in `models/trolley_cart/camera4_ae_awb.yaml` and are driven strictly by active-circle pixel brightness and saturated highlight area (never by simulation clocks or lamp names):

- Launch args (all default to the clean baseline):
  - `camera_4_ae_awb_config:=/opt/gazebo_sim/models/trolley_cart/camera4_ae_awb.yaml` (default empty = off)
  - `camera_4_image_circle_radius_px:=920.0`, `camera_4_barrel_rim_outer_px:=0.0`, `camera_4_barrel_rim_gain:=0.0`, `camera_4_natural_vignette_strength:=0.04` (wide 180-deg active hemisphere matching the real Smart-Cart MJPG camera4)
  - `lidar_stray_min_range_m:=3.0` (opt-in minimum range for synthetic stray LiDAR spikes, matching real Smart-Cart STL-27L: `0` strays `< 3 m`)
- Companion 3-speed worlds (`scripts/generators/generate_follow_real_094225z.py`):
  - `worlds/human_interaction/worker_follow_real_094225z_slow_0p8.sdf` (`0.80 m/s` straight, `0.65 m/s` 180-deg turns)
  - `worlds/human_interaction/worker_follow_real_094225z_normal_1p2.sdf` (`1.20 m/s` straight, `1.15 m/s` quick turns)
  - `worlds/human_interaction/worker_follow_real_094225z_brisk_1p6.sdf` (`1.60 m/s` straight, `1.45 m/s` quick turns)
- Verified against real recording `sensor_recording_20261223T094225Z_follow_camera_back_and_forth` and live `agent_drive` release 412 (`follow_camera_servo` + `yolo26n_512.onnx`):
  - Lamp-free warm stretch stays flat (`R/B = 1.166`, drift `0.55%`, `luma = 170.0`); uncovering the overhead LED panel shifts `R/B` down to `0.884` (`luma 127`) and smoothly recovers to `1.155` when turning away.
  - Release 412 triggers BOTH color-doubt stops (`d_color = 0.75` and `0.79 > 0.50` over `0.22–0.25 s`, `lock CONFIRMING` -> `AUTO-DISARM`) on the dark-gray worker (`human_actor_worker_dark_gray`).
  - Live YOLO box width on the un-widened `1.76 m` actor matches real `094225Z` across all distances (`260x590 px` at `1.25 m` vs real `263x648 px` at `1.12 m`; `189x431 px` at `1.78 m` vs real `187x447 px` at `1.82 m`; box-height range bias `-0.10 to -0.18 m` vs real `-0.11 m` straight / `-0.22 m` turning).
