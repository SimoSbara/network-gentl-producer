# Camera protocol, version 3

Protocol between the producer (client) and the camera (server), designed for
this project. The camera listens on one TCP port, 48210 by default.

There is no encryption and no authentication: use it only on a trusted network.

## Connections

A client uses two connections to the same port:

- **control**: opens the camera and accesses its registers. The client sends a
  request and waits for the reply before sending the next one.
- **stream**: exists while the client is acquiring. After the initial requests,
  only the camera sends messages: one per frame.

The camera belongs to one client at a time, until that client sends `Close` or
its control connection ends for any reason. The camera then stops the
acquisition and closes the stream connection. It may keep the settings for the
next client or go back to the initial ones.

After a timeout or a malformed message, close the connection. The camera closes
the ones that neither open it nor receive frames within 10 seconds.

## Messages

Integers are little endian. Every message has a 12-byte header and a payload:

| Offset | Type | Field |
|---|---|---|
| 0 | 4 bytes | signature, `RGBD` in ASCII |
| 4 | u16 | message type |
| 6 | u16 | status, 0 in requests |
| 8 | u32 | size of the payload in bytes |

A reply has the type of its request. The payload of every message except
`Frame` is at most 65536 bytes. When the status is not 0 the payload has no
meaning, except in the reply to `Hello`.

| Type | Name | Connection | Request payload | Reply payload |
|---|---|---|---|---|
| 1 | `Hello` | both | u32 protocol version | see below |
| 2 | `Open` | control | none | u64 token, not 0, then u32 size of the XML |
| 3 | `Read` | control | u64 address, u32 size | the bytes read |
| 4 | `Write` | control | u64 address, then the bytes | none |
| 5 | `Close` | control | none | none |
| 6 | `Attach` | stream | u64 token given by `Open` | none |
| 7 | `Frame` | stream | sent by the camera | |

`Hello` is always the first message of a connection. It does not need `Open`,
so it is also how a client discovers the camera. `Read` and `Write` transfer at
most 32768 bytes; the standard registers are in `src/backend/DeviceRegisters.h`.

A camera describes its registers with a GenICam XML, not compressed and at most
4 MiB. The client reads it from address 0x10000000, where no register can be. If
the size in the reply to `Open` is 0, the client uses `xml/remote_device.xml`
instead: the camera must then have exactly those registers. `PayloadSize`, u32 at
0x1010, is needed in any case: the client allocates the frames with it.

A second `Attach` with the same token replaces the previous stream connection.

### Reply to `Hello`

| Type | Field |
|---|---|
| u32 | protocol version of the camera |
| u32 | 1 if a client has opened the camera, otherwise 0 |
| string | device id, unique and not empty |
| string | vendor |
| string | model |
| string | serial number |
| string | version |

A string is a u16 length in bytes followed by UTF-8 text without terminator.

### `Frame`

| Offset | Type | Field |
|---|---|---|
| 0 | u64 | frame id, increasing; a gap means lost frames |
| 8 | u64 | timestamp in nanoseconds, from any origin |
| 16 | u32 | pixel format, PFNC 32-bit value |
| 20 | u32 | width, 1 to 65535 |
| 24 | u32 | height, 1 to 65535 |
| 28 | u32 | encoding of the pixels, see below |
| 32 | bytes | pixels, without padding; at most 64 MiB, also when decoded |

| Encoding | Meaning |
|---|---|
| 0 | none: the size must match the pixel format, width and height |
| 1 | JPEG of that width and height; the pixel format must be `RGB8` |
| 2 | the same, but the client must flip the decoded image left to right |

The client drops a JPEG that it cannot decode as an incomplete frame.

A camera that cannot send a frame in time skips it instead of queueing it.

### Status

| Value | Meaning |
|---|---|
| 0 | success |
| 1 | invalid register address or size |
| 2 | invalid value |
| 3 | access denied: read-only register, camera not open, or wrong token |
| 4 | the camera is open in another client |
| 5 | bad request, e.g. `Hello` is missing |
| 6 | unsupported protocol version |
| 7 | internal error |
