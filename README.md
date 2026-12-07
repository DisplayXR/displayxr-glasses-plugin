# DisplayXR XR Glasses plug-in

Runs **any DisplayXR app, unchanged**, on consumer XR display glasses (XREAL, Viture, Rokid, RayNeo, …).
That covers OpenXR test apps, Unity, Unreal, WebXR and the shell.

It is a DisplayXR vendor display-processor plug-in (ADR-019), forked from `displayxr-vendor-template`. It
makes no runtime changes.

## How it works

Glasses are a stereo display: in 3D mode the OS sees a **3840×1080 side-by-side** monitor, and each eye sees a
virtual image about 4 m away.

- **The virtual image is the "display".** `get_display_info` reports its size (from the model's FOV and
  distance), and the nominal viewer sits at the virtual distance.
- **The DP owns the eyes** (MANAGED, viewer policy `OWN`):
  - *Head-locked:* the eyes stay fixed at `(±ipd/2, 0, d)`.
  - *World-locked:* the eyes are rotated by the IMU head orientation about a neck pivot. The runtime's
    ordinary Kooima path then renders each eye's exact off-axis view of a virtual screen pinned in space.
    This works for every app class.
- **`process_atlas` warps and packs.** Each output pixel's panel uv goes through a per-eye 3×3 homography to
  virtual-screen uv, which is exactly the Kooima tile's uv. The mapping is exact at every depth, and using the
  pose predicted to scan-out makes it a rotational timewarp. Pixels that fall outside the virtual screen are
  black, which looks transparent on the glasses. When head-locked the homography is the identity, so this is
  a plain SBS repack.

The math, with its derivation, is in `src/drv_glasses/glasses_geometry.{h,c}`. It is pure C with no
dependencies, and `tests/test_geometry.c` tests it against an independent ray-cast reference.

## Status

| Piece | State |
|---|---|
| Geometry / homography + unit tests | builds (MSVC 19.44), tests pass |
| Plug-in entry, device, settings, monitor claim | builds; loads in runtime v2.70.8 dev build (allowlisted), wins the display with `CLAIM=any` |
| D3D11 DP: SBS + world-locked warp | **verified on screen**: `cube_hosted_d3d11_win` with `IMU_BACKEND=sim` shows the warped, sweeping virtual screen (mono path, 16:9 panel). SBS path not yet seen on real glasses |
| Vulkan DP: SBS + world-locked warp | render pass + GLSL warp (`shaders/glasses_warp.frag`, SPIR-V via the runtime's `spirv_shaders()`), same math as D3D11. **Verified on screen** (`cube_handle_vk_win`, sim IMU, `DXR_SPLIT_SAME_ADAPTER=0`): upright, warped, head-tracking. By default the runtime routes in-process Vulkan apps through its D3D11 hub too, so the D3D11 DP weaves them - also verified on screen |
| D3D12 DP: SBS + world-locked warp | same HLSL as D3D11 (`glasses_hlsl.h`), root constants, PSO built for the format from `set_output_format`. **Verified on screen** (`cube_handle_d3d12_win`, sim IMU, `DXR_SPLIT_SAME_ADAPTER=0`). Note: by default runtime v2.70.8 routes in-process D3D12 apps through its D3D11 hub (#1264), so they are woven by the *D3D11* DP - also verified on screen with the same app |
| OpenGL DP: SBS + world-locked warp | Windows (GLAD loaded per module) and macOS (system gl3.h); GL's bottom-left origin flipped on both output and atlas. **Verified on screen** on Windows (`cube_handle_gl_win`, sim IMU): GLAD per-module load works, the image is upright (both flips correct) and head-tracking. GL takes its native path by default (no D3D11 hub) |
| Metal DP (macOS): SBS + world-locked warp | MSL port of the shared warp (no origin flips), manual retain/release like sim_display, pipeline built for the target's pixelFormat. **Written on Windows: never compiled** - first build is on a Mac |
| Sim IMU (`IMU_BACKEND=sim`) | written; exercises world-lock with no glasses |
| XREAL Air IMU + SBS-switch command | ported from upstream Monado `xreal_air` (BSL-1.0) onto hidapi: handshake, per-unit calibration, 1 kHz samples, `W_DISP_MODE`. Builds; **not yet run against real glasses** |
| XREAL One IMU (`imu/imu_xreal_one.c`) | new protocol, not the Air's HID: the One streams 134-byte frames over its USB NCM network link (TCP `169.254.2.1:52998`). Read off the wire from a real unit (3318:0438); portable sockets (Winsock / POSIX, so Linux + Android too). **Verified against real glasses** with a standalone harness: 1 kHz, <1 ms latency, gravity on +Y; axis map checked by a wearer (turn / nod / tilt) through the XREAL Live View page on a Leia SR panel. Not yet run inside the runtime (needs the glasses on a DisplayPort-capable USB-C port so they show up as a monitor). One Pro PID unconfirmed: `MODEL=xreal-one` |
| Rokid Air / Max IMU + SBS-switch | ported from upstream Monado `rokid` (BSL-1.0), offsets cross-checked with `ar-drivers` (MIT). IMU over run-time-loaded libusb-1.0 (also does 2D/3D) or hidapi (IMU only). Builds; **not yet run against real glasses** |
| `AUTO_SBS` (switch to 3D per session) | implemented, **off by default** until the mid-session timing change is checked on hardware |
| `SBS_LAYOUT=half` (Half SBS: 1920x1080, each eye half width) | implemented, live; needed for XREAL One "Half SBS" 3D mode |
| Per-screen DP (`create_dp_d3d11_for_screen`) | implemented: the glasses get their own DP while `leia-sr` is the session's primary, so one PC drives the Leia panel and the glasses at once |
| Viture | head-locked only (generic SBS). No open protocol; the official SDK is closed and its licence bars reverse engineering - an optional binding to a user-installed SDK needs legal sign-off first |
| Glasses EDID ids | unknown: read them off real units (Phase 0c); monitor-signature heuristic for now |
| Installer provenance allowlist | done: `installer/gen_allowlist_nsh.cmake` hashes the packed DLL at build time; the installer writes that row, first purging rows an older version of itself wrote (so upgrades don't accumulate digests), and the uninstaller removes them. Mirrors the runtime installer. **Verified** (silent install - upgrade - uninstall): the installed runtime lists the plug-in as `allowlisted`, an older-version row is purged on upgrade while foreign rows survive, uninstall removes everything and the registry comes back byte-identical. The uninstaller stops the service before deleting the DLL (`Delete /REBOOTOK` fallback) and both restarts launch the service from the runtime folder, not the plug-in folder |
| Linux / macOS packaging, Android | Phases 3 and 5 |

Full plan: phases 0–5 (spike → generic SBS on Windows → XREAL IMU → Linux/macOS → more vendors → Android).

## Spectator view: the navigation provider

[`nav-provider/`](nav-provider/README.md) builds a second DLL, `DisplayXR-XRGlassesNav.dll`. It is an input provider
that publishes the wearer's head orientation as the runtime's rig (navigation) pose, so an SR panel's camera follows
the wearer in every hosted app. It reuses this plug-in's IMU backends and builds against the runtime's public headers
only. It is tested headless (fusion, simulated head, no glasses) and not yet run inside a runtime.

## Settings

Set them with `displayxr-cli dp set xr-glasses <KEY> <value>`, or the environment variable
`DXR_DP_XR_GLASSES_<KEY>`. The full table is in `glasses_settings.c`. The main ones:

| Key | Values | Notes |
|---|---|---|
| `LOCK_MODE` | `world` / `head` | live; `head` is forced when there is no IMU |
| `RECENTER` | any new value | live; recentres the heading |
| `IMU_BACKEND` | `auto` / `none` / `sim` | `sim` = scripted head sweep |
| `CLAIM` | `auto` / `force` | `force` claims a 3840×1080 / 1920×1080 non-primary monitor without seeing the glasses on USB; `any` (dev) claims the first monitor at VERIFIED — also needs `displayxr-cli dp use xr-glasses` to beat an incumbent vendor |
| `DEBUG_CRASH` | `0` / `1` | dev: log faulting module+offset on a hard fault (map with the `/MAP` file in the build dir) |
| `MONITOR_EDID` | `ABC:1234` | claim exactly this monitor |
| `VIRTUAL_DISTANCE_M`, `SCREEN_SCALE`, `IPD_MM`, `NECK_MODEL`, `PREDICTION_MS` | | optics / comfort |

## Build

```bat
:: geometry tests only — no runtime, no GPU SDKs
cmake -S . -B build-tests -G Ninja -DGLASSES_TESTS_ONLY=ON && cmake --build build-tests && ctest --test-dir build-tests

:: the plug-in (VS 2022 + Ninja + Vulkan SDK, like the template); local runtime checkout for fast iteration
cmake -S . -B build -G Ninja -DDXR_RUNTIME_SOURCE_DIR=..\displayxr-runtime
cmake --build build
```

The runtime pin is `v2.70.8`. It needs `get_viewer_policy`, the host's `get_setting`, and the D3D11
`get_eye_positions_at` slot.

## Try it

1. **No glasses:** on a second monitor set to 3840×1080 (or any non-primary 1920×1080), set `CLAIM=force` and
   `IMU_BACKEND=sim`. Run `cube_hosted_d3d11_win`. The virtual screen should sweep left and right
   (world-locked), and stay still after `LOCK_MODE=head`.
2. **Baseline without this plug-in (Phase 0a):** put the glasses in SBS with their button, then run
   `sim_display` with `OUTPUT=squeezed` and `START_3D=1`. That proves the stereo path end to end.
3. **XREAL Air / Air 2 / Air 2 Pro / Air 2 Ultra:** plug in, switch the glasses to 3D (or set `AUTO_SBS=1`),
   and run any DisplayXR app fullscreen on the glasses. The log should show `glasses xreal: opened 3318:…`, then
   `per-unit IMU calibration loaded`. If it doesn't, `IMU_BACKEND=none` falls back to head-locked.
4. **XREAL One:** plug into a USB-C port with DisplayPort (on a data-only port Windows sees only the USB parts: audio, HID and a "UsbNcm Host Device" network adapter at `169.254.2.10`). The log should show `glasses: found XREAL One on USB (3318:0438)`, then `glasses xreal-one: IMU stream connected`.
5. **Rokid Air / Max:** for the IMU *and* automatic 2D/3D switching, install libusb-1.0 (`libusb-1.0.dll` on PATH;
   on Windows also bind the glasses' interface 2 to WinUSB, e.g. with Zadig). Without libusb the IMU is read
   through hidapi if the OS exposes that interface as HID. If USB detection misses the glasses, set
   `MODEL=rokid-max` or `MODEL=rokid-air`.

Weave scope is `SCANOUT`: hosted apps go fullscreen on the glasses, and windowed apps go through the shell.
