# dronecan-tool

Inspect a Linux SocketCAN bus, exchange typed node parameters and update one
DroneCAN device from a terminal, SSH session or agent. Runs on demand.
No GUI, ROS, daemon or automatic CAN configuration. Uses PyDroneCAN 1.0.27.
This independent MIT project builds on the earlier esc-tool maintenance CLI.
Use only on a bus and devices you are authorized to maintain.

## Install and test

Python 3.10 or newer. In a virtual environment:

```sh
python3 -m pip install .
python3 -B -m unittest discover -v
dronecan-tool --help
```

The tests use in-memory peers, synthetic packets and disposable image fixtures.
They require no CAN device. To build a Debian package from a clean source tree,
install the build dependencies in debian/control and run
`dpkg-buildpackage -us -uc -b`. The architecture-independent deb needs
python3-dronecan >= 1.0.27, python3-intelhex and python3-yaml from your configured
repositories. Check availability first. No system Python packages are bundled.

For a packaged installation, download the deb and SHA256SUMS from the same
[release](https://github.com/horizon105457/dronecan-tool/releases) into a clean
directory. The same package works on amd64 and arm64. If your distribution
lacks python3-dronecan, use the virtual environment installation above.

```sh
sha256sum -c SHA256SUMS
sudo apt install ./dronecan-tool_*_all.deb
dronecan-tool --version
```

## Observe without transmitting

```sh
dronecan-tool scan --duration 5
dronecan-tool stats --bitrate 1000000 --json
dronecan-tool monitor --node 42 --duration 10 --jsonl
dronecan-tool echo uavcan.protocol.NodeStatus --jsonl
dronecan-tool hz uavcan.equipment.air_data.StaticPressure
dronecan-tool monitor --raw --duration 2 --jsonl
```

Use --iface to select an existing interface (default can0). The tool neither
brings it up nor changes bitrate or controller mode. Observation uses a raw
receive socket with no application transmissions. It does not turn hardware
into listen-only mode. Scan lists observed source IDs, with status when seen.
Silent nodes may be present. A scan does not request node names or UIDs.

The default observation window is five seconds. Filters select source ID or
DSDL type (full name or numeric ID). Pass --dsdl PATH once per additional
namespace root. Unknown transfers retain hex data, including the unchecked
leading CRC for multi-frame transfers. --raw streams individual CAN frames.
Statistics use receive timestamps (Unix seconds), not hard real-time probes.
Jitter is the population standard deviation of positive intervals in ms.
TID gaps count discontinuities, not an exact packet-loss estimate.
rx_dropped counts kernel-reported receive socket drops. The optional classic
bus load estimate includes intermission, omits bit stuffing and uses the
whole observed interface before filtering. FD or error frames make it null.

## Active requests

Choose a free local node ID distinct from the target. Examples use synthetic
IDs 120 and 42. Active commands create a DroneCAN node and can send status
messages. Do not use the same local ID concurrently.

Active commands skip traffic with unregistered DSDL message or service types.
You can query a standard service while a vendor device publishes custom data.
Known types still undergo normal decoding and CRC checks. Use passive
`monitor` to inspect unknown traffic or provide its definitions with `--dsdl`.

```sh
dronecan-tool --local-id 120 info 42 --json
dronecan-tool --local-id 120 param list 42
dronecan-tool --local-id 120 param get 42 GAIN
dronecan-tool --local-id 120 param export 42 -o current.yaml
dronecan-tool --local-id 120 param diff 42 desired.yaml
dronecan-tool --local-id 120 param import 42 desired.yaml --json
```

A parameter document (.json, .yaml, .yml) contains a parameters list.
Each entry has name, type and value. Keep only desired entries for a partial
import. Type names are integer_value, real_value, boolean_value and
string_value. Binary strings use an object such as `{"hex":"ff00"}`.
The set command takes a JSON value. Export creates a new file. Import previews
changes by default. Adding --uid with the target UID from info and --apply
permits changes. These flags are mandatory for set, save and restart.
A batch is checked before application, then applied one parameter at a time.
A failure can leave a partially changed target. Inspect the device before
retrying. Writes are read back. Some devices persist every write automatically.
Import does not issue a separate save. Restart reports acknowledgement only.

Optional AM32 compatibility is isolated in devices/am32.py. On a physically
isolated compatible ESC, --am32-keepalive ESC_INDEX enables periodic zero RPM
broadcasts for the parameter operation and requires --uid and --apply. Even
a zero broadcast may affect other devices. Do not enable this on a shared bus
or during normal control. No generic command enables this behavior by default.

## Firmware

```sh
dronecan-tool firmware info candidate.bin --json
dronecan-tool firmware update --help
dronecan-tool firmware verify --help
```

Info decodes a local .bin, .hex, .amj, .apj or .px4 without bus access.
The decoded payload limit is 16 MiB. HEX addresses describe the input span.
Confirm the image, bootloader, target hardware and safe maintenance state
independently. Stop active control before changing device settings or firmware.
Update requires a matching nonzero --uid and --apply. It serves one payload to
one target via BeginFirmwareUpdate and File.Read. It does not flash a host
device or provide arbitrary filesystem access. Repeated reads are supported.
The default timeout is 90 seconds. Keep the process running through completion.

--sha256 checks the decoded payload. --expect-crc checks the 16-hex-digit
image CRC reported by the operational node. These are different identifiers.
Without an expected CRC, successful transfer and an operational reply leave
image_identity_verified false. reboot_observed only indicates a drop in uptime.
Verify checks the reported CRC without starting an update. A transfer timeout
can leave the result unknown. Inspect the target before any retry.

## Agent contract

--json produces one result on stdout. For monitor and echo use --jsonl for
individual events and a final summary. Diagnostics go to stderr. Exit codes
are 0 success, 1 other failure, 2 invalid arguments, 3 timeout, 4 I/O failure,
5 validation failure and 130 interruption. A successful passive observation
can contain no nodes or report bus errors. Check the result fields.
No station settings, credentials, node inventories or firmware are supplied.

## Release preparation

Check version consistency in pyproject.toml, dronecan_tool/__init__.py and
debian/changelog. Keep the distribution UNRELEASED during development.
After review, finalize the changelog before tagging a release. The workflow
builds one all.deb, runs offline tests against the extracted modules on native
amd64 and arm64 runners, then publishes the package and SHA256SUMS on a matching
version tag. These jobs do not exercise a real CAN controller or bootloader.
