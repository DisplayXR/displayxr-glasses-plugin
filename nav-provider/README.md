# DisplayXR Glasses navigation provider (`glasses-nav`)

A DisplayXR **input provider** that publishes the glasses wearer's head orientation as the runtime's **rig
(navigation) pose**. While XR glasses are plugged in, the SR panel's camera follows where the wearer looks in every
hosted app, with no change to the app: a spectator view.

It is a second, separate DLL (`DisplayXR-XRGlassesNav.dll`) next to the display plug-in, and it reuses the display
plug-in's IMU backends (`../src/drv_glasses/imu/`) unchanged. Like `displayxr-input-template`, it builds against the
runtime's public C headers only: no runtime build, no aux library, no import library. It depends only on
`kernel32` and `ws2_32`, with the CRT linked statically.

## What it publishes

One device, contract per the runtime's input-provider discovery spec §4b:

| | |
|---|---|
| `device_type` | `XRT_DEVICE_TYPE_NAVIGATION`, with no controllers |
| `XRT_INPUT_GENERIC_NAVIGATION_POSE` | N(t): head → F, where F is +Y up, −Z forward and gravity-aligned. Rotation only: position stays at F's origin, with `POSITION_VALID` set. Predicted forward from the angular velocity, by at most 50 ms. |
| `XRT_INPUT_GENERIC_NAVIGATION_RECENTER` | Durable level. Each (re)connect restarts the fusion and so moves its yaw origin, so the first pose after a connect is published together with a new recenter time. |
| Presence | `PRESENT` while the glasses' IMU stream is open, otherwise `ABSENT`, in which case the rig goes back to the next provider or to the runtime's fly camera. |
| Validity | Valid while the latest sample is under 100 ms old. A stalled stream clears the bits, so the rig holds and the role stays. |

Fusion: a Mahony filter (tilt corrected to gravity, yaw gyro-only, gyro bias measured while still at start and
re-learned while still). It is a C port of the `displayxr-xreal-live` bridge, whose axes a wearer verified.

## Settings

| Key | Values | Default | |
|---|---|---|---|
| `SOURCE` | `xreal-one`, `sim` | `xreal-one` | `sim` sweeps the yaw ±25° (plus a little pitch) with no glasses |
| `ROTATION` | `full`, `yaw` | `full` | `yaw` keeps the panel's horizon level |

Set them with `displayxr-cli input set glasses-nav SOURCE sim`, or with `DXR_INPUT_GLASSES_NAV_SOURCE=sim` in the
hosting process.

## Build and test

```
cmake -S nav-provider -B build-nav -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build-nav
ctest --test-dir build-nav --output-on-failure
```

The runtime headers are fetched at `v2.75.0`. Pass `-DDXR_RUNTIME_SOURCE_DIR=<runtime checkout>` to use local ones.

The tests need no runtime and no glasses:

- `nav_fusion`: synthetic 1 kHz IMU data. Checks the start-up bias, the level start, no drift while still, a
  1 rad/s turn integrating to 1 rad, the tilted start, and the tilt correction.
- `smoke_sim_full`, `smoke_sim_yaw`: load the DLL the way the runtime's loader does, against a fake host. Checks
  ABI negotiation (a wrong major is declined), the device shape and every slot filled, valid unit poses at a
  predicted time, the sweep moving within its yaw and pitch bounds with no roll and upright, the durable recenter
  level, and the level horizon in yaw mode.
- `smoke_xreal_one`: with no glasses, `ABSENT` and an invalid pose. With an XREAL One plugged in, it checks a live
  pose instead.

## Try it in the runtime (runtime 2.73.1 or later)

The input ABI (1) and the navigation role are the same in 2.73.1 and 2.75.0, so an installed 2.73.1 runtime
loads this provider as is. (Only the `net_input` NAV message, used by `displayxr-xreal-live`'s `bridge --nav`, needs
2.75.0.)

Register the dev build from an elevated prompt in a runtime checkout. The script writes the provider row and the
allowlist row for the exact DLL:

```
scripts\register_dev_plugin.bat input C:\path\to\build-nav\DisplayXR-XRGlassesNav.dll glasses-nav
displayxr-cli input list            :: glasses-nav, ProbeOrder 50
displayxr-cli selftest              :: loads, negotiates, probes; the rig role lands on glasses-nav when present
```

Without glasses, run `displayxr-cli input set glasses-nav SOURCE sim` and start any hosted app: the panel's camera
should sweep left and right. With an XREAL One, it should turn with the wearer's head.

## Verified with an XREAL One

- **Live pose.** `smoke_xreal_one` passes with the glasses attached, in both `full` and `yaw` mode.
- **Inside the runtime (installed 2.73.1, XREAL One attached).** Registered with `register_dev_plugin.bat`, the loader
  negotiates it (`plugin_api=1`) and the input arbiter lists it first with its navigation device. When the glasses'
  stream opens, it reports the hardware present and the rig role moves from the runtime's fly camera to
  `DisplayXR Glasses navigation` (arbiter generation 2). The rig composer then takes its pose. Checked with the hosted cube
  test app both in-process (`XRT_FORCE_MODE=native`) and through the service (`XRT_FORCE_MODE=ipc`, the service
  restarted so it loads the provider).
- **Watched on the panel (2.73.1, in-process).** With `SOURCE=sim` the cube swings left and right with the ±25° sweep.
  Worn by a viewer facing the panel, the camera follows the head: the cube moves across the screen as the wearer turns
  left, right, up and down, and leaves the top or bottom when they look far up or down.
- **`ROTATION=yaw` on the panel.** Worn, turning left and right moves the cube sideways; looking up and down or
  tilting the head toward a shoulder leaves it at the same height and level.
- **Glasses lying on a desk.** XR glasses are often put down upside down, on their top. The fusion then correctly
  reads upside down, and the starting yaw is arbitrary (gravity cannot fix it). `smoke_xreal_one` prints `up.y` and
  says so. Worn glasses start upright and level.
- **Two readers on TCP 52998.** The glasses accept two connections at once, and each gets the full IMU stream
  (about 190 KB/s each). The display plug-in (world-lock on the glasses) and this provider can each open their own
  reader; they do not need to share one.

## Not verified yet

- **A glowing ring in the cube test app.** Whenever this provider (glasses or `SOURCE=sim`) drives the rig, the
  hosted cube app shows a soft elliptical ring around the cube that the same app without the provider never shows.
  Neither the app nor its renderer draws one; where it comes from is a question for the runtime team. It did not
  appear in a `ROTATION=yaw` run, so it seems tied to the rig pitching or rolling.
- **The `Version` column.** `register_dev_plugin.bat` does not write the row's `Version` value, so the loader logs
  `version=''` for a dev registration. The DLL itself reports `0.1.0`; an installer row should write `Version`.
- **Same process as the display plug-in.** The display plug-in already turns the wearer's eyes with the head. If one
  app drew the glasses and the panel in one process, a rig that also follows the head would turn the wearer's view
  twice. The intended setup is the panel app's process (spectator) using this provider, and the glasses showing
  their own app.
- XREAL Air and Rokid: their backends need hidapi and are not built into this DLL yet (`nav_imu_stubs.c`).
