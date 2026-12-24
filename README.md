# OpenPLC Runtime v4

OpenPLC Runtime v4 is a headless industrial Programmable Logic Controller (PLC) runtime that can run IEC 61131-3 programs on standard computing hardware. It is designed to be controlled by the [OpenPLC Editor v4](https://github.com/Autonomy-Logic/openplc-editor) desktop application via a REST API or via the [Autonomy Edge Cloud](https://autonomy-edge.com)

## OpenPLC Runtime Components

OpenPLC Runtime v4 consists of two main components:

1. **REST API Server (Python/Flask)** - HTTPS interface on port 8443 for the OpenPLC Editor to upload programs, monitor compilation, and control execution
2. **PLC Runtime Core (C/C++)** - Real-time execution engine with deterministic scan cycles

The runtime executes programs created in the OpenPLC Editor, supporting IEC 61131-3 programming languages (Ladder Logic, Structured Text, Function Block Diagram, etc.).

## CAN TX frame enable

In `conf/can.json`, each `interfaces[].tx_frames[]` entry accepts an optional
`"enable_plc_address": "%QX10.0"` field referencing a PLC BOOL output.
Omit it to preserve existing behavior. With it configured, `FALSE` suppresses
transmission; `TRUE` permits the existing cyclic/on-change trigger. The bit is
not included in the CAN payload.

Disabling does not update the last send time or last transmitted payload.
Re-enabling does not force a transmission: cyclic frames send when due and
on-change frames send only if the payload differs or has never been sent.
Malformed or out-of-range addresses fail initialization with an error.
The output must be available when starting the plugin; declare a located BOOL
at the configured `%QX` address in the PLC program.

## Generic Serial

The native `serial` plugin exchanges raw binary or ASCII bytes, without Modbus
addresses, function codes, CRC or automatic text encoding. In the editor create
a remote device with protocol **Serial**, configure its fields,
save the project, then compile/upload to Runtime v4. The upload includes
`conf/serial.json`; the runtime registers/enables the plugin, including on
installations whose existing `plugins.conf` predates this plugin.

If the configuration path is empty or the JSON file is missing, the plugin logs
an INFO message and skips serial initialization without blocking PLC startup.
No serial workers are started in this state. Other file access errors and invalid
configurations still fail initialization.

Build this plugin separately using its Makefile. No Python serial package
is required. For offline RK3562 cross-compilation, run
from the runtime repository root:

```bash
make -C core/src/drivers/plugins/native/serial
```

It uses the same default SDK/toolchain and sysroot paths as the SBC3562 Makefile.
As in that Makefile, `SYSROOT` adds include/library search paths rather than
replacing the compiler's built-in sysroot, which supplies libc and pthread.
All sources, including cJSON, are already in the repository; no download or
package installation is performed. Override paths for another SDK installation:

```bash
make -C core/src/drivers/plugins/native/serial \
  CROSS_COMPILE=/path/to/toolchain/bin/aarch64-none-linux-gnu- \
  SYSROOT=/path/to/target/sysroot
```

The output is `core/src/drivers/plugins/native/serial/libserial_plugin.so`
(AArch64 with the default toolchain). Deploy it to `build/plugins/libserial_plugin.so`
on the target; build on the host does not automatically replace the runtime plugin.
For native compilation on the target or host, clear the cross-toolchain settings:

```bash
make -C core/src/drivers/plugins/native/serial clean
make -C core/src/drivers/plugins/native/serial CROSS_COMPILE= SYSROOT= CC=cc
```

Run `clean` before switching toolchains or changing compiler settings.
The runtime needs permission to open the configured device.
For Docker pass the serial device through, e.g. `--device=/dev/ttyUSB0`.
Do not share a port with Modbus RTU, the debugger, a terminal or another process.

Up to eight ports are supported with 7/8 data bits, N/E/O parity, 1/2 stop bits
and baud rates 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400.
RS232 and RS485 use the same standard termios configuration and direct reads/writes,
as with `stty`, `echo` and `cat`. The plugin does not query or set RS485 driver
direction control (`TIOCGRS485`/`TIOCSRS485`) or manually toggle RTS/GPIO.
RS485 requires direction switching already handled by the hardware or the
target's existing driver configuration; the plugin does not configure it.
There is no software mode selection, direction-control checkbox or advanced setting.
Legacy `mode` fields in existing serial JSON configurations are ignored.
For EPC-TL3562-BU G1, use `/dev/ttyS3` with 115200 8N1 and set SW7 to the
required physical interface (RS232 or RS485).
Other hardware requiring application-enabled direction control
must be configured separately before using this plugin.
Serial configuration errors fail the connection and are logged/retried.

Each port has RX/TX byte buffers (1..1024 bytes). Default first-port mapping:

| PLC location | Purpose |
| --- | --- |
| `%IB0` .. `%IB63` | Latest received bytes |
| `%IW0` | Valid received byte count |
| `%IW1` | RX chunk sequence |
| `%QB0` .. `%QB63` | Bytes to transmit |
| `%QW0` | Transmit length (1..TX capacity) |
| `%QX0.0` | Send request, rising edge |
| `%IW2` | Successful transmit sequence |
| `%IB64` | Status: 0 OK, 1 disconnected/retrying, 2 invalid TX request, 3 journal full |

Declare the complete buffers and metadata as located PLC variables. Addresses
refer to the runtime's separate byte/word/BOOL image tables, not offsets into
one packed memory region. Reserve them explicitly; avoid overlap with other
plugins. The editor and runtime reject overlap within the serial configuration.

Receive chunks end at the configured idle gap (default 20 ms, measured when the
worker reads bytes) or when RX capacity is reached. There is no protocol delimiter
or fixed message parser. The valid prefix is `rx_length_address`; remaining bytes
are not cleared. An RX sequence change indicates a new chunk; counters wrap at
65535. This is a latest-value mailbox, not a lossless message queue: multiple
chunks between scans can overwrite each other. RX bytes and metadata are written
through the runtime journal; they are separate writes, not one atomic frame
transaction. Applications needing strict frame consistency should copy/check
the sequence across scans, or add protocol-level acknowledgment/retry.

For TX, prepare bytes and length, raise the trigger and keep data unchanged until
the TX sequence changes. Lower the trigger for at least 10 ms (and one PLC scan)
before another request. Invalid requests do not transmit or increment the sequence.
Completion means all bytes were accepted by the OS, not acknowledgment from a
remote device or completion of physical transmission. A write timeout/disconnect
may leave a partial transmission; it is not automatically replayed. After an error,
lower/re-arm the trigger explicitly if the application chooses to retry.

Serial reads/writes run in one background worker per port, never the PLC scan
thread. Failed opens or I/O errors are logged and retried every second. Plugin
statistics expose connection state, RX/TX chunk counts and errors per port.
The compact `Port N` statistics follow the order of ports in the configuration.

Host verification (uses only isolated pseudo-terminals, no physical port):

```bash
./tests/host/run.sh
```

Physical RS232/RS485 wiring and adapter-specific behavior still
require testing on the target hardware.

## Quick Start

### Docker (Recommended)

The fastest way to get started:

```bash
docker pull ghcr.io/autonomy-logic/openplc-runtime:latest

docker run -d \
  --name openplc-runtime \
  -p 8443:8443 \
  -p 8088:8088 \
  --cap-add=SYS_NICE \
  --cap-add=SYS_RESOURCE \
  -v openplc-runtime-data:/var/run/runtime \
  ghcr.io/autonomy-logic/openplc-runtime:latest
```

```bash
cd /home/ld/OpenPLC/openplc-runtime
docker run --privileged --rm tonistiigi/binfmt --install all
docker buildx create --use --name openplc-builder
docker buildx inspect --bootstrap
# 切换到 default builder (不记得是否放到这个地方执行)
docker buildx use default
# 编译并构建镜像
docker buildx build --platform linux/arm64 -t openplc-runtime:aarch64 --load .
docker save openplc-runtime:aarch64 | gzip > openplc-runtime-aarch64.tar.gz
scp openplc-runtime-aarch64.tar.gz root@192.168.1.173:/userdata/
# 目标机运行
docker load -i /userdata/openplc-runtime-aarch64.tar.gz
# 目标机运行
docker run -d \
  --name openplc-runtime \
  -p 8443:8443 \
  -p 8088:8088 \
  --cap-add=SYS_NICE \
  --cap-add=SYS_RESOURCE \
  -v openplc-runtime-data:/var/run/runtime \
  --restart unless-stopped \
  openplc-runtime:aarch64

rm /userdata/openplc-runtime-aarch64.tar.gz # 删除压缩文件

docker ps # 查看容器运行状态
docker logs -f openplc-runtime # 查看运行日志
docker stop openplc-runtime   # 停止
docker start openplc-runtime  # 启动

# 停止容器（如果已存在）
docker stop openplc-runtime
# 删除容器
docker rm openplc-runtime

# 查看所有镜像
docker images
# 查看所有卷
docker volume ls
# 彻底删除
docker rmi openplc-runtime:aarch64
docker volume rm openplc-runtime-data

# 或者  清理所有未使用的资源 需要确认 Y
docker system prune -a --volumes
```


The runtime listens on HTTPS port 8443 for OpenPLC Editor connections. After uploading an HMI,
open `http://<runtime-ip>:8088/` in a browser and sign in with a runtime account. For example:
`http://192.168.1.100:8088/`.

**HTTP is unencrypted:** passwords, access tokens and HMI values and commands can be observed or
modified on the network. Use the HTTP port only on an isolated, trusted LAN; do not expose it to the
internet. Captured credentials can also grant access to the HTTPS management API. The existing
HTTPS port 8443 remains available for the Editor and for `https://<runtime-ip>:8443/hmi/`.
When using Docker, rebuild the image and recreate the container with `-p 8088:8088` to enable
the new port; changing the source or restarting an old container is not sufficient.

Set `OPENPLC_HMI_HTTP_PORT` to an integer from 1 to 65535, except HTTPS port 8443, to use a different
HTTP port. An invalid value or a port already in use is logged and disables the HTTP listener;
HTTPS remains available.
For a native systemd installation, run `systemctl edit openplc-runtime.service` and add:

```ini
[Service]
Environment="OPENPLC_HMI_HTTP_PORT=8088"
```

Save and restart the service for the setting to take effect; restarting interrupts the PLC, so
choose a safe time. For Docker, set the variable with `-e OPENPLC_HMI_HTTP_PORT=9090` and publish
the corresponding container port, for example `-p 9090:9090`.

**Prebuilt Binaries:** amd64, arm64, armv7

### Linux Installation

#### Install (recommended)

```bash
curl -fsSL https://runtime.getedge.me | sudo bash
```

`runtime.getedge.me` serves `scripts/install-docker.sh` verbatim. Until that
host is published, the same one-liner works against GitHub directly:

```bash
curl -fsSL https://raw.githubusercontent.com/Autonomy-Logic/openplc-runtime/main/scripts/install-docker.sh | sudo bash
```

No checkout, no build toolchain, no dependencies to install first. The script
installs Docker if it is missing, then starts the runtime and a small
bootloader beside it. The bootloader is what lets the OpenPLC Editor change
the runtime version later, without SSH.

If the device already runs an OpenPLC from systemd, the installer stops and
disables it first -- the two would otherwise fight over port 8443. Its data in
`/var/lib/openplc-runtime` is reused, so users, credentials and the stored
project carry over.

To remove it again:

```bash
curl -fsSL https://runtime.getedge.me | sudo bash -s -- --uninstall --yes
```

That removes the containers and images, puts back any systemd runtime it
displaced, and leaves `/var/lib/openplc-runtime` alone. Add `--purge` to
delete that too. Docker itself is left installed.

#### Install from source

For a native build -- MSYS2, or a target that cannot run containers:

```bash
# Clone repository
git clone https://github.com/Autonomy-Logic/openplc-runtime.git
cd openplc-runtime
git checkout development

# Install dependencies and compile
sudo ./install.sh --native

# Start the runtime
sudo ./start_openplc.sh
```

`--native` is required here: `sudo ./install.sh` on its own takes the
container path above. The source build needs the repository on disk, which is
why it is not reachable from the one-liner.

The runtime will start and listen on port 8443. Connect to it from the OpenPLC Editor desktop application by configuring the runtime IP address and logging in from the Editor.

**Supported Distributions:** Any distribution using apt, dnf, yum, pacman, zypper, or apk (Ubuntu, Debian, Fedora, CentOS, RHEL, Arch, openSUSE, Alpine, etc.)

**Requirements:**
- GCC compiler
- CMake 3.28+ (installed automatically by install.sh if the system version is older)
- Python 3.10+
- Root privileges (for real-time scheduling and port binding)

## How It Works

1. **Create Program** - Design your PLC program in OpenPLC Editor v4 using Ladder Logic, FBD, ST, or other IEC 61131-3 languages
2. **Compile in Editor** - The Editor compiles locally (STruC++ pipeline generating C++ sources) and packages them into program.zip
3. **Upload** - The Editor uploads the ZIP file to the runtime via HTTPS POST to `/api/upload-file` with JWT authentication
4. **Compile on Runtime** - Runtime validates, extracts, and compiles the program using Make (`scripts/Makefile.strucpp`; Editor polls `/api/compilation-status` for progress)
5. **Control** - The Editor controls PLC execution via `/api/start-plc` and `/api/stop-plc` endpoints
6. **Debug** - The Editor connects to the WebSocket debug interface at `/api/debug` for real-time variable monitoring

The runtime compiles uploaded programs into shared libraries and loads them dynamically. The PLC core executes with real-time priority (SCHED_FIFO) for deterministic timing.

**For detailed editor-runtime integration, see [docs/EDITOR_INTEGRATION.md](docs/EDITOR_INTEGRATION.md).**

## Key Features

- **Headless Service** - Controlled by OpenPLC Editor via REST API
- **Real-Time Execution** - Deterministic scan cycles with SCHED_FIFO priority scheduling
- **WebSocket Debug Interface** - Real-time variable inspection and forcing via Editor
- **Plugin System** - Extensible I/O drivers for various hardware platforms
- **Multi-Architecture** - Prebuilt binaries for x86_64, ARM64, and ARM32 platforms. Can run on virtually anything that can run Linux 
- **Docker Support** - Official multi-arch container images
- **Security** - TLS encryption, JWT authentication, comprehensive file upload validation

## Architecture

OpenPLC Runtime v4 uses a dual-process architecture:

- **REST API Server Process** - Flask application managing the REST API and WebSocket debug interface for OpenPLC Editor communication
- **PLC Runtime Process** - C/C++ real-time engine executing PLC programs with SCHED_FIFO priority

The processes communicate via Unix domain sockets (`/run/runtime/plc_runtime.socket`) for command/control and log streaming.

**For detailed architecture information, see [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).**

## Documentation

### Getting Started
- [Editor Integration](docs/EDITOR_INTEGRATION.md) - How OpenPLC Editor communicates with the runtime
- [Docker Deployment](docs/DOCKER.md) - Container usage and configuration
- [Compilation Flow](docs/COMPILATION_FLOW.md) - How programs are built and loaded
- [Retrieve Project from PLC](docs/RETRIEVE_PROJECT.md) - Storing the source project on a device and pulling it back
- [Troubleshooting](docs/TROUBLESHOOTING.md) - Common issues and solutions

### Advanced Topics
- [Architecture](docs/ARCHITECTURE.md) - System design and components
- [API Reference](docs/API.md) - Internal REST API for OpenPLC Editor
- [Debug Protocol](docs/DEBUG_PROTOCOL.md) - WebSocket debug interface
- [Security](docs/SECURITY.md) - Authentication, TLS, and file validation
- [Plugin System](docs/PLUGIN_VENV_GUIDE.md) - Hardware I/O plugins
- [Development Guide](docs/DEVELOPMENT.md) - Contributing and development setup

### Additional Resources
- [Plugin Driver Documentation](core/src/drivers/README.md) - Plugin driver layer details
- [WebSocket Debug Details](webserver/DEBUG_WEBSOCKET.md) - Debug WebSocket implementation
- [Logger Module](webserver/logger/logger_module_documentation.md) - Logging subsystem

## REST API

The runtime provides an internal REST API used by the OpenPLC Editor. The API is not intended for direct end-user interaction but can be used for advanced integration or diagnostics.

**Authentication Required:** All endpoints except `/api/create-user` (first user), `/api/login`, and `/api/get-users-info` require JWT authentication via `Authorization: Bearer <token>` header.

**Key Endpoints:**
- `POST /api/create-user` - Create user account
- `POST /api/login` - Login and receive JWT token
- `POST /api/upload-file` - Upload program ZIP (multipart/form-data)
- `GET /api/compilation-status` - Get compilation status and logs
- `GET /api/status` - Get PLC runtime status
- `GET /api/start-plc` - Start PLC execution
- `GET /api/stop-plc` - Stop PLC execution
- `GET /api/runtime-logs` - Get runtime logs

**For complete API documentation with authentication flow and examples, see [docs/API.md](docs/API.md).**

## WebSocket Debug Interface

The OpenPLC Editor uses a WebSocket interface for real-time debugging. Advanced integrators can also use this interface:

```javascript
import { io } from 'socket.io-client';

// Connect with JWT authentication
const socket = io('https://localhost:8443', {
  path: '/socket.io',
  transports: ['websocket'],
  auth: { token: jwt_token },
  rejectUnauthorized: false  // For self-signed certificates
});

// Listen for connection
socket.on('connect', () => {
  console.log('Connected to runtime');
});

// Send debug command (hex-encoded)
socket.emit('debug_command', {
  command: '44 00 03 00 00 00 01 00 02'  // Get variables 0, 1, 2
});

// Receive response
socket.on('debug_response', (response) => {
  console.log(response.data);
});
```

**For complete debug protocol documentation, see [docs/DEBUG_PROTOCOL.md](docs/DEBUG_PROTOCOL.md) and [webserver/DEBUG_WEBSOCKET.md](webserver/DEBUG_WEBSOCKET.md).**

## Docker Usage

### Basic Usage

```bash
# Pull image
docker pull ghcr.io/autonomy-logic/openplc-runtime:latest

# Run with persistent storage
docker run -d \
  --name openplc-runtime \
  -p 8443:8443 \
  -p 8088:8088 \
  -v openplc-runtime-data:/var/run/runtime \
  ghcr.io/autonomy-logic/openplc-runtime:latest

# View logs
docker logs -f openplc-runtime

# Stop container
docker stop openplc-runtime
```

### Docker Compose

Create `docker-compose.yml`:

```yaml
version: '3.8'

services:
  openplc-runtime:
    image: ghcr.io/autonomy-logic/openplc-runtime:latest
    container_name: openplc-runtime
    ports:
      - "8443:8443"
      - "8088:8088"
    volumes:
      - openplc-runtime-data:/var/run/runtime
    restart: unless-stopped

volumes:
  openplc-runtime-data:
```

Start with: `docker-compose up -d`

**For complete Docker documentation, see [docs/DOCKER.md](docs/DOCKER.md).**

## Building from Source

### Prerequisites

Install dependencies:

```bash
# Ubuntu/Debian
sudo apt-get install build-essential gcc make cmake \
  python3-dev python3-pip python3-venv

# Fedora/RHEL/CentOS
sudo dnf install gcc gcc-c++ make cmake \
  python3 python3-devel python3-pip python3-venv
```

### Build Steps

```bash
# Clone repository
git clone https://github.com/Autonomy-Logic/openplc-runtime.git
cd openplc-runtime
git checkout development

# Run installation script
sudo ./install.sh
```

The installation script will:
1. Detect your system package manager (apt, dnf, yum, pacman, zypper, or apk)
2. Install system dependencies
3. Create Python virtual environment at `venvs/runtime/`
4. Install Python dependencies
5. Compile the PLC runtime core with CMake
6. Build native plugins (e.g., EtherCAT client, S7comm) and EtherDOG, the EtherCAT master service
7. Install and start a systemd service (`openplc-runtime`) when systemd is available

### Manual Build

For manual compilation:

```bash
# Create Python virtual environment
python3 -m venv venvs/runtime
source venvs/runtime/bin/activate
pip install -r requirements.txt
pip install -e .

# For the test suite, the pinned test tooling lives on its own
pip install -r requirements-dev.txt

# Compile runtime core
mkdir -p build
cd build
cmake ..
make -j$(nproc)
cd ..
```

### Starting the Runtime

```bash
sudo ./start_openplc.sh
```

The startup script will:
1. Check installation status
2. Setup plugin virtual environments (if plugins have requirements.txt)
3. Activate runtime virtual environment
4. Start the web server (which automatically manages the PLC runtime process)

**Note:** Root privileges are required for:
- Real-time scheduling (SCHED_FIFO priority)
- Binding to port 8443
- Creating Unix domain sockets in `/run/runtime/`

## Plugin System

OpenPLC Runtime supports plugins for hardware I/O:

**Plugin Types:**
- Python plugins (with isolated virtual environments)
- C/C++ plugins

**Configuration:** Edit `plugins.conf` to enable/disable plugins

**Example:**
```
# name,path,enabled,type,config_path,venv_path
modbus_slave,./core/src/drivers/plugins/python/modbus_slave/simple_modbus.py,1,0,./core/src/drivers/plugins/python/modbus_slave/modbus_slave_config.json,./venvs/modbus_slave
```

**Managing Plugin Virtual Environments:**
```bash
# Create venv for plugin
sudo bash scripts/manage_plugin_venvs.sh create plugin_name

# Install dependencies
sudo bash scripts/manage_plugin_venvs.sh install plugin_name

# List all plugin venvs
sudo bash scripts/manage_plugin_venvs.sh list
```

**For complete plugin documentation, see [docs/PLUGIN_VENV_GUIDE.md](docs/PLUGIN_VENV_GUIDE.md) and [core/src/drivers/README.md](core/src/drivers/README.md).**

The CANopen plugin configures each mapped PDO in Pre-Operational state: it disables
the PDO, clears the mapping count, writes the mapping entries and final count,
sets communication parameters, and enables the PDO. Both the disable and enable
writes use COB-IDs from the predefined connection set, so devices with a different
active COB-ID may reject the disable write. Devices must support writable dynamic
PDO mapping and the configured communication parameters; an SDO abort stops startup
and is logged. A failure during configuration can leave the PDO disabled. Run the host sequence tests with
`make -C core/src/drivers/plugins/native/canopen test-pdo-mapping`.
For PDOs sent by a slave to the master, set `event_time` in the slave's `rpdo`
configuration to control the TPDO event timer in milliseconds; `0` disables it.

## Security

### TLS/HTTPS

The runtime automatically generates self-signed TLS certificates on first run:
- Certificate: `webserver/certOPENPLC.pem`
- Private key: `webserver/keyOPENPLC.pem`

The generated certificate includes IP SANs for `127.0.0.1` and `192.168.101.100`. Existing
certificates are not replaced automatically. To use the updated SAN on a device with an existing
certificate, back up both files, move them out of `webserver/`, and restart the runtime so it
generates a new pair. Then install the new public certificate on each client that must trust it;
never copy the private key to clients.

The OpenPLC Editor handles self-signed certificates automatically. For advanced integrators using the API directly, you'll need to configure your HTTP client to accept self-signed certificates (e.g., `curl -k` or `rejectUnauthorized: false`).

### File Upload Security

Uploaded ZIP files undergo comprehensive security validation:
- Path traversal prevention
- Size limits (128 MB per file, 512 MB total)
- ZIP bomb detection (compression ratio check; stored or deflate entries only)
- Extension whitelist (blocks .exe, .dll, .sh, .bat, .js, .vbs, .scr)
- macOS metadata removal

### Authentication

The runtime uses JWT-based authentication:
- First user creation via `POST /api/create-user` (no auth required)
- Login via `POST /api/login` returns JWT access token
- All subsequent requests require `Authorization: Bearer <token>` header
- Secrets stored in `.env` under the persistent data directory (`/var/lib/openplc-runtime` on native Linux, `/var/run/runtime` in Docker)
- Password hashing with PBKDF2-SHA256 (600,000 iterations), salt, and pepper

**For complete security documentation, see [docs/SECURITY.md](docs/SECURITY.md).**

## Troubleshooting

### Common Issues

**Cannot connect from OpenPLC Editor:**
```bash
# Check if runtime is running
ps aux | grep python3 | grep webserver

# Check if port 8443 is listening
sudo netstat -tlnp | grep 8443

# Check firewall
sudo ufw status
```

**Compilation failed:**
```bash
# Check runtime logs
sudo journalctl -u openplc-runtime -n 50

# Check if runtime directory exists
ls -la /run/runtime/
```

**Permission errors:**
```bash
# Ensure running with sudo
sudo ./start_openplc.sh

# Check socket directory permissions
ls -la /run/runtime/
```

**For complete troubleshooting guide, see [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md).**

## Development

### Setup Development Environment

```bash
git clone https://github.com/Autonomy-Logic/openplc-runtime.git
cd openplc-runtime
git checkout development
sudo ./install.sh
```

### Running Tests

```bash
bash scripts/run-pytest.sh
```

### Pre-commit Hooks

```bash
pip install pre-commit
pre-commit install
```

### Code Style

- **C/C++:** Follow existing style, 4-space indentation, no tabs
- **Python:** Follow PEP 8, type hints, docstrings
- **No emojis** anywhere in code, comments, or documentation (project standard)

### Contributing

1. Fork the repository
2. Create a feature branch from `development`
3. Make your changes
4. Submit a pull request

**For complete development guide, see [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md).**

## Project Structure

```
openplc-runtime/
├── webserver/              # Flask web application (Python)
│   ├── app.py             # Main application entry
│   ├── restapi.py         # REST API blueprint
│   ├── debug_websocket.py # WebSocket debug interface
│   └── ...
├── core/
│   ├── src/plc_app/       # PLC runtime source (C/C++)
│   │   ├── plc_main.c     # Main entry point
│   │   ├── plc_state_manager.cpp/h # State management
│   │   ├── unix_socket.c/h # IPC server
│   │   └── utils/         # Utilities (log, watchdog, timing)
│   └── src/drivers/       # Plugin driver system
├── scripts/               # Build and management scripts
│   ├── compile.sh         # Compile PLC program
│   ├── compile-clean.sh   # Clean and rename library
│   └── manage_plugin_venvs.sh # Plugin venv management
├── build/                 # Compilation output
│   ├── plc_main           # Compiled runtime executable
│   └── libplc_*.so        # Compiled PLC program libraries
├── docs/                  # Documentation
├── CMakeLists.txt         # CMake build configuration
├── Dockerfile             # Container definition
├── install.sh             # Installation script
└── start_openplc.sh       # Startup script
```

## System Requirements

### Minimum Requirements
- **CPU:** 1 GHz single-core
- **RAM:** 512 MB
- **Disk:** 500 MB free space
- **OS:** Linux (Ubuntu 20.04+, Debian 11+, Fedora, CentOS, RHEL)

### Recommended Requirements
- **CPU:** 2 GHz dual-core or better
- **RAM:** 1 GB or more
- **Disk:** 1 GB free space
- **OS:** Ubuntu 22.04 LTS or Debian 12

### Real-Time Performance
For deterministic real-time performance:
- Dedicated CPU core recommended
- Real-time kernel (PREEMPT_RT) optional but beneficial
- Minimal background processes
- Root privileges for SCHED_FIFO scheduling

## License

OpenPLC Runtime is dual-licensed:

- **GPLv3**: free for everyone, under the terms in [LICENSE](LICENSE).
- **Commercial licence**: for users who want to use OpenPLC Runtime without the obligations of the GPLv3.

If you are using OpenPLC Runtime in a commercial setting, you may need a commercial licence. Licences can be bought from the OpenPLC Editor (desktop or web) when you upload a program to the device.

See [LICENSING.md](LICENSING.md) for the details and how to obtain a commercial licence. Contributions require agreeing to the [Contributor License Agreement](CLA.md) by ticking its checkbox on the pull request; see [CONTRIBUTING.md](CONTRIBUTING.md).

## Support

- **Issues:** https://github.com/Autonomy-Logic/openplc-runtime/issues
- **Documentation:** See `docs/` directory
- **OpenPLC Editor:** https://github.com/Autonomy-Logic/openplc-editor

## Related Projects

- [OpenPLC Editor v4](https://github.com/Autonomy-Logic/openplc-editor) - PLC programming environment
- [OpenPLC v3](https://github.com/thiagoralves/OpenPLC_v3) - Previous version

## Acknowledgments

OpenPLC Runtime v4 is developed and maintained by Autonomy Logic.
