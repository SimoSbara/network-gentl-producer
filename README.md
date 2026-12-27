# network-gentl-producer

GenTL 1.6 producer (`.cti`) in C++17 for network cameras of any kind. It connects to
them over TCP, with its own [protocol](docs/protocol.md); without any configured
address it exposes a **simulated** one.

```
sensor --> server of the camera --TCP--> network_gentl_producer.cti --> GenICam application
```

The producer knows nothing about the features of a camera. The server describes
them with its own GenICam XML, or sends none and has only the standard ones of
`xml/remote_device.xml`: identity, size and format of the image, start and stop.
[kinect-gentl](https://github.com/SimoSbara/kinect-gentl), for the Xbox Kinect v2,
is an example with its own XML.

A camera can send `RGB8` images as JPEG, to use less bandwidth: the producer
decodes them, and the application always receives `RGB8`.

## Building

You need CMake 3.20+, a 64-bit C++17 compiler and libjpeg-turbo. On Windows
[vcpkg](https://github.com/microsoft/vcpkg) builds it during the first
configuration, and it becomes part of the `.cti`:

```
cmake -P cmake/FetchGenTLHeader.cmake      # only once, downloads about 130 MB
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release
```

A `build` folder made without vcpkg must be configured again with `--fresh`. On
Debian install `libturbojpeg0-dev` and leave out the toolchain file.

If you already have the GenICam package on disk:
`cmake -DPACKAGE=path/to/package.zip -P cmake/FetchGenTLHeader.cmake`.

## Connecting to a camera

Set `RGBD_GENTL_DEVICES` to a comma-separated list of addresses before starting
the application, for example `192.168.1.50` or `192.168.1.50:48210,[fe80::1]`.
The default port is 48210. Prefer numeric addresses: resolving a name can take
longer than the timeout of the application.

To try it without hardware, `network_sim_server [--jpeg] [--xml FILE] [address] [port]`
publishes the simulated camera; it listens on 127.0.0.1 unless told otherwise.
With `--jpeg` it sends the images compressed, with `--xml` its own
description. The
[protocol](docs/protocol.md) has no access control: use it on a trusted network.

If the connection is lost, waiting for a frame fails with `GC_ERR_IO`. Close the
device and open it again to reconnect. With Harvester the first `destroy()` after
a disconnection raises the same error, the second one releases the device.

### Example: Balluff ImpactControlCenter

GenTL applications look for the `.cti` files in the folders listed in
`GENICAM_GENTL64_PATH`. From PowerShell, with the 64-bit version of
[Impact Acquire](https://assets.balluff.com/documents/DRF_957356_AA_000/index.html)
in its default folder:

```powershell
$env:GENICAM_GENTL64_PATH = "C:\path\to\network-gentl-producer\build\Release"
$env:RGBD_GENTL_DEVICES = "192.168.1.50"    # leave it out for the simulated camera
& "C:\Program Files\Balluff\ImpactAcquire\bin\x64\ImpactControlCenter.exe"
```

The variables are only valid in that window, and the application reads them when it
starts. Close it before building the producer again: it keeps the `.cti` locked.

Since version 3.0 cameras of other brands need a
[Balluff license](https://assets.balluff.com/documents/DRF_957356_AA_000/LicensingThirdParty.html)
after the first 200 images. A low frame rate makes them last longer.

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
  any `IDeviceBackend`: write one to support another camera.
- `src/gentl`: GenTL modules and C API (`Exports.cpp`).
- `xml`: GenICam descriptions, embedded in the `.cti` at build time. Their
  addresses must match the ones registered in the sources. `remote_device.xml` is
  only for the cameras that do not send their own.

## Licensing

The code in this repository is licensed under Apache 2.0.

The `GenTL_v1_6.h` header belongs to EMVA and is not included: the script
extracts it, unmodified, from the
[official GenICam package](https://www.emva.org/standards-technology/genicam/genicam-downloads/).
References: [GenTL 1.6](https://www.emva.org/wp-content/uploads/GenICam_GenTL_1_6.pdf),
[GenICam license](https://emva.org/wp-content/uploads/GenICam_License_20231009.pdf).

libjpeg-turbo is not included either; its
[licenses](https://github.com/libjpeg-turbo/libjpeg-turbo/blob/main/LICENSE.md)
are the IJG and the BSD 3-Clause ones. Whoever distributes a compiled `.cti` must
follow them: this software is based in part on the work of the Independent JPEG
Group.

This project is not affiliated with, sponsored or endorsed by EMVA, Balluff or
Microsoft. Their names and trademarks belong to their owners, and are used here only
to say what the project works with.
