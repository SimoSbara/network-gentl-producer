# rgbd-gentl-producer

GenTL 1.6 producer (`.cti`) in C++17 for a networked 3D camera (Kinect v2).
It connects to the cameras over TCP; without any configured address it exposes a
**simulated** one. A camera streams one component at a time, chosen with
`ComponentSelector` while the acquisition is stopped:

| Component | Pixel format | Size |
|---|---|---|
| `Range` (default) | `Coord3D_C16`, millimetres, 0 = invalid | 512x424 |
| `Infrared` | `Mono16` | 512x424 |
| `Intensity` | `RGB8` | 960x540 |

`AcquisitionFrameRate` goes from 1 to 30 Hz. Depth values outside
`DepthRangeMin`..`DepthRangeMax` (custom features, 0 to 8000 mm) are set to 0.

## Building

You need CMake 3.20+ and a 64-bit C++17 compiler.

```
cmake -P cmake/FetchGenTLHeader.cmake      # only once, downloads about 130 MB
cmake -S . -B build
cmake --build build --config Release
```

If you already have the GenICam package on disk:
`cmake -DPACKAGE=path/to/package.zip -P cmake/FetchGenTLHeader.cmake`.

## Connecting to a camera

Set `RGBD_GENTL_DEVICES` to a comma-separated list of addresses before starting
the application, for example `192.168.1.50` or `192.168.1.50:48210,[fe80::1]`.
The default port is 48210. Prefer numeric addresses: resolving a name can take
longer than the timeout of the application.

To try it without hardware, `rgbd_sim_server [address] [port]` publishes the
simulated camera; it listens on 127.0.0.1 unless told otherwise. The
[protocol](docs/protocol.md) has no access control: use it on a trusted network.

If the connection is lost, waiting for a frame fails with `GC_ERR_IO`. Close the
device and open it again to reconnect. With Harvester the first `destroy()` after
a disconnection raises the same error, the second one releases the device.

## Testing

```
ctest --test-dir build -C Release --output-on-failure
pip install -r tests/harvester/requirements.txt
pytest tests/harvester
```

The Harvester tests use the most recently built `.cti`, or the one set in
`RGBD_GENTL_CTI`. `-DRGBD_ASAN=ON` enables AddressSanitizer.

## Layout

- `src/backend`: `IDeviceBackend` (discovery, opening), `IDeviceSession`
  (registers, stream, frames), `SimulatedBackend` and `NetworkBackend`.
- `src/net`: sockets, protocol and `DeviceServer`, the camera side. It publishes
  any `IDeviceBackend`.
- `src/gentl`: GenTL modules and C API (`Exports.cpp`).
- `xml`: GenICam descriptions, embedded in the `.cti` at build time. Their
  addresses must match the ones registered in the sources.

## Licensing

The code in this repository is licensed under Apache 2.0.

The `GenTL_v1_6.h` header belongs to EMVA and is not included: the script
extracts it, unmodified, from the
[official GenICam package](https://www.emva.org/standards-technology/genicam/genicam-downloads/).
References: [GenTL 1.6](https://www.emva.org/wp-content/uploads/GenICam_GenTL_1_6.pdf),
[GenICam license](https://emva.org/wp-content/uploads/GenICam_License_20231009.pdf).
