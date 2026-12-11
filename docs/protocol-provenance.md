# Protocol provenance

How the glasses protocols in `src/drv_glasses/imu/` were obtained. No vendor SDK, header, firmware, or data file is in
this repository, and no vendor code was copied.

## XREAL One / One Pro (`imu_xreal_one.c`)

Worked out on 2026-12-06 by watching the glasses' own traffic on a Windows PC, with an XREAL One (USB `3318:0438`)
plugged in by USB-C.

- **No vendor software.** The XREAL SDK (NRSDK) was not downloaded, and no XREAL app, account, Nebula, Beam, or
  firmware updater was used or installed on the PC where the protocol was worked out.
- **Later SDK download.** On 2026-12-07, after the decoding was finished and the plug-in was published, the XREAL
  Unity SDK 3.1.0 was downloaded (accepting XREAL's terms) only to check what it contains. Nothing from it is in this
  repository or was used in this work.
- **What Windows showed.** On plug-in the glasses enumerate as USB audio, HID, and a **USB NCM network adapter**
  ("UsbNcm Host Device"), read with `Get-PnpDevice` and `Get-NetAdapter`. The PC side gets `169.254.2.10` by DHCP
  from the glasses at `169.254.2.1`.
- **Finding the stream.** A TCP connection to `169.254.2.1:52998` (checked with `Test-NetConnection`) is accepted,
  and the glasses start streaming. The port number was already known from public community discussion of the One's
  network link. Only that fact (an address and a port) was used; no code, text, or data from any project was.
- **Decoding the frames.** Everything else was read off the stream with a short Python script that opens a plain
  socket and prints hex dumps:
  - The magic `28 36` repeats at a fixed **134-byte** spacing (a histogram of the gaps between magics).
  - A u64 at byte 14 rises by about 1 ms per frame, so it is a nanosecond timestamp.
  - Byte 30 takes two values: `0x0B` at about 1 kHz and `0x04` at about 400 Hz, by rate.
  - In `0x0B` frames, the f32 triple at byte 46 has a norm of about 9.8 at rest and follows the glasses' tilt
    (accelerometer, m/s²). The triple at byte 34 is about zero at rest and follows rotation speed (gyro, rad/s).
    The f32 at byte 70 is a plausible temperature in °C. The triple at byte 58 is constant (-3200), so it is unset.
  - The axes (X right, Y down, Z forward) came from turning, nodding, and tilting the glasses while printing which
    gyro axis is active (`displayxr-xreal-live/bridge/xreal_bridge.py --probe`), and were confirmed by a wearer
    on a Leia SR panel.
- **Tools:** Windows PowerShell (`Get-PnpDevice`, `Get-NetAdapter`, `Test-NetConnection`) and Python standard-library
  sockets. No packet capture driver, USB sniffer, or decompiler was used.

## XREAL Air family (`imu_xreal_air.c`) and Rokid (`imu_rokid.c`)

Ported from upstream **Monado** drivers, which are **BSL-1.0** (not GPL):

- `imu_xreal_air.c`: Monado `src/xrt/drivers/xreal_air/` by Tobias Frisch, BSL-1.0.
- `imu_rokid.c`: Monado `src/xrt/drivers/rokid/` by Alex Badics, BSL-1.0, with packet offsets cross-checked against
  the same author's MIT-licensed `ar-drivers` crate.

Each file keeps the upstream copyright line and its `SPDX-License-Identifier: BSL-1.0`. Nothing was taken from
GPL-licensed glasses drivers.
