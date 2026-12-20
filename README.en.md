# modbusmech

English | [简体中文](README.md)

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-blue.svg)](https://en.cppreference.com/w/cpp/17)

> A Modbus RTU / TCP master and slave, using [netmech](../netmech) for the network layer.

---

## Scope

| Does | Doesn't do |
|---|---|
| PDU encode/decode (8 function codes) | Periodic polling, batch merging (application concern) |
| RTU (serial) and TCP transports | Device templates, point mapping (application concern) |
| Master (synchronous requests) and slave (register callbacks) | Authentication, encryption (Modbus itself has none) |
| CRC16 / MBAP / frame validation | Gateway routing |

---

## Quick Start in 30 Seconds

### Master

```cpp
#include <modbusmech/master.hpp>

modbusmech::Master::Config cfg;
cfg.unit    = 1;                          // slave address
cfg.timeout = std::chrono::milliseconds{500};
cfg.retries = 1;

std::error_code ec;
auto master = modbusmech::Master::create_rtu("COM5", cfg, 9600, ec);

std::vector<std::uint16_t> regs;
auto r = master->read_holding_registers(0x0000, 10, regs);
if (r.ok()) {
    // regs holds the 10 registers that were read
} else if (r.exception != modbusmech::Exception::none) {
    // rejected by the slave: address out of range / unsupported function code ...
} else {
    // transport failure: timeout / serial error
}
```

### Slave

```cpp
#include <modbusmech/slave.hpp>

class MyBank : public modbusmech::RegisterBank {
    std::vector<std::uint16_t> m_regs = std::vector<std::uint16_t>(1000, 0);

    // ⚠ The first parameter of every callback is unit (the slave address for RTU / the Unit ID for TCP).
    //   A normal single-device slave can simply ignore it; use it when doing multi-device or protocol
    //   pass-through and you need to know "who is asking".
    bool read_holding_registers(std::uint8_t unit, std::uint16_t addr, std::uint16_t cnt,
                                std::vector<std::uint16_t>& out) override {
        (void)unit;
        if (addr + cnt > m_regs.size()) return false;   // → automatically responds with exception code 02
        out.assign(m_regs.begin() + addr, m_regs.begin() + addr + cnt);
        return true;
    }
    // The other 7 methods work the same way
};

modbusmech::Slave::Config cfg;
cfg.address = 1;
std::error_code ec;
auto slave = modbusmech::Slave::create_rtu("COM3", 9600, cfg,
                                           std::make_shared<MyBank>(), ec);
```

#### TCP Slave: Connection Event Callbacks

The Modbus protocol itself has **no** authentication. The library only tells the application
"who connected / who disconnected"; **whether to accept or reject, how to evaluate a whitelist,
and how to store the online list are entirely up to the application**:
`Config::on_client_connected` is invoked on accept; returning `false` rejects the connection;
`Config::on_client_disconnected` is invoked inside netmech's `Linkable::on_linkdown()`
(the library guarantees exactly one timely delivery per connection it has taken over,
without relying on Conn destruction; rejected connections do not invoke it). Both callbacks
carry the same `netmech::Conn::id()`, which the application can use to maintain its online
client list.

```cpp
modbusmech::Slave::Config cfg;
cfg.address = 1;

// Whitelist + online list (callbacks run on the io thread; the application does its own locking)
cfg.on_client_connected = [&](std::uint64_t id,
                              const std::string& ip, std::uint16_t port) {
    if (ip != "192.168.1.10" && ip != "192.168.1.11") return false;
    std::lock_guard<std::mutex> lk(mu);
    clients[id] = {ip, port};
    return true;
};
cfg.on_client_disconnected = [&](std::uint64_t id,
                                 const std::string&, std::uint16_t) {
    std::lock_guard<std::mutex> lk(mu);
    clients.erase(id);
};

auto slave = modbusmech::Slave::create_tcp(502, cfg, bank, ec);
// To see how many were rejected, check the stats: slave->stats().rejected_clients
```

A few notes:

- **IP/port only**: at accept time no Modbus frame has been received yet, so the unit id is
  not available; to distinguish by unit, use `Config::addresses` / `bank_for`.
- **Callbacks run on the io thread** and must not block (querying a database or reading a file
  will stall other connections at the same time).
- An exception thrown by `on_client_connected` is swallowed and treated as **rejection**;
  `on_client_disconnected` is invoked on the io thread, and exceptions thrown there are
  likewise swallowed.
- If not set ⇒ all connections are accepted; a rejected connection does **not** trigger
  disconnected.
- RTU is a point-to-point serial link, so these two callbacks **only take effect for
  `create_tcp`**.
- `create_tcp(0, …)` lets the system assign the port; read back the actual port with
  `listening_port()` to avoid the "probe for a free port, then bind" TOCTOU race
  (recommended for tests / CI).

---

## Three Things You Must Know

### ① `Result` distinguishes "transport failure" from "slave rejection"

```cpp
struct Result {
    std::error_code ec;              // transport failure: timeout, serial error, connection dropped
    Exception       exception;       // slave rejection: address out of range, unsupported function code
    bool ok() const;
    bool retryable() const;          // transport failure / slave busy → retryable
};
```

**This distinction matters**: transport failures can be retried blindly; retrying protocol
exceptions is pointless (except `server_device_busy`). libmodbus mixes the two into `errno`,
which makes them awkward to distinguish.

### ② Registers are provided by the application; the library holds no data

Instead of a static array like `modbus_mapping_t`, the application implements `RegisterBank`:

- Application data **doesn't need to be kept in two synchronized copies**
- Writes are visible to the application (it can trigger side effects, such as actually
  operating a relay)

### ③ The master API is **blocking**

Serial links are inherently "one request, one response", so blocking semantics are the most
natural. For TCP concurrency, open multiple `Master` instances.

---

## Common Field Configurations

### Short-lived connection devices (PLC disconnects after replying to one response)

```cpp
modbusmech::Master::Config cfg;
cfg.auto_reconnect = true;      // default **false**: report an error when the connection drops
cfg.connect_timeout = std::chrono::milliseconds{3000};
```

The default (`false`) semantics are "report an error when the connection drops", so the caller
immediately knows the link has failed. With `auto_reconnect` enabled: **if no connection
exists before sending a request, connect first**; a connection failure/timeout **returns
failure directly** (no retry loop inside the transport layer). Note: enabling it doesn't help
for short-lived connection devices either — if the peer doesn't send a packet the connection
still drops; it merely moves "reconnect on every request" into the library.

### TCP pipelining (multiple transactions in flight on one connection)

```cpp
modbusmech::Master::Config cfg;
cfg.max_in_flight = 4;   // default 1 (serialized, same as RTU)
```

The protocol allows multiple requests in flight on the same connection at once (matched by
MBAP transaction number). When `max_in_flight > 1`, **the same `Master` can be used
concurrently from multiple threads**, and throughput is no longer limited by "one request,
one response"; concurrent requests exceeding the limit return `ModbusErrc::busy`.

⚠ Not all slaves support pipelining (many PLCs/gateways process only one request at a time);
verify on real hardware first.

### Async master (callbacks + built-in timeout)

Use this when you don't want the acquisition thread to block and don't want to write your own
timeout handling:

```cpp
#include <modbusmech/async_master.hpp>

modbusmech::AsyncMaster::Config ac;
ac.timeout     = std::chrono::milliseconds{500};   // after timeout the callback fires with timeout
ac.max_workers = 4;                                // number of concurrent in-flight requests

std::error_code ec;
auto am = modbusmech::AsyncMaster::create_tcp("192.168.1.10", 502, ac, ec);

am->read_holding_registers(1, 0x0000, 10,
    [](modbusmech::Result r, std::vector<std::uint16_t> regs) {
        if (r.ok()) { /* use regs */ }
        else        { /* r.ec holds timeout / not_connected / ... */ }
    });
```

- **Callbacks fire exactly once**; timeouts are the library's responsibility, so callers don't
  need their own safety net;
- All callbacks execute serially on **the same dispatch thread** (don't block in a callback);
- Internally, N worker threads drive the blocking `Master` to pipeline on the same connection.

### Serial parity (8E1 / 8O1)

The Modbus specification defaults to **8E1**, but many devices use 8N1/8O1. The default stays
8N1 (consistent with before); configure explicitly when needed:

```cpp
modbusmech::Master::Config cfg;
cfg.data_bits = 8;
cfg.parity    = modbusmech::SerialParity::even;     // 8E1
cfg.stop_bits = modbusmech::SerialStopBits::one;
```

> **Windows RTU frame boundary tip**: silence mode relies on high-resolution timers; Windows'
> default resolution is about 15.6ms, so at low baud rates (3.5 characters at 9600 ≈ 4ms)
> frames may stick together or be split incorrectly. On Windows, slaves are recommended to use
> `Config::boundary = FrameBoundary::length`, or explicitly tune `silence_ms`; the master
> derives frame length from the function code, so it is unaffected.

### Connection management for TCP slaves

```cpp
modbusmech::Slave::Config sc;
sc.idle_timeout = std::chrono::seconds(120);   // idle connections close automatically (0 = never)
sc.max_clients  = 8;                           // connection limit (0 = unlimited)
```

Rejected connections are counted in `slave->stats().rejected_clients`; response write failures
(queue full/disconnected) are counted in `send_failures` and the connection is actively closed.

---

## Why Not libmodbus

| Item | libmodbus | modbusmech |
|---|---|---|
| **License** | LGPL-2.1+ | **MIT** |
| Language | C | C++17 |
| Network layer | Hand-rolled (`select` + `read/write`) | **netmech** (TCP/serial share one io_context) |
| Registers | `modbus_mapping_t` (static array) | **`RegisterBank` callbacks** |
| Frame boundary | Approximated via `select` timeout | **Explicitly configurable** (silence / length) |
| TCP multi-client | Not supported | **Supported** |
| Code provenance | — | **Independent implementation from the spec**, no code copied |

This library is implemented according to **Modbus Application Protocol V1.1b3** (the public
specification); its behavior is verified through differential testing against libmodbus, but it
**contains no libmodbus code**.

---

## Protocol Limits (Per the Specification)

| Operation | Per-request limit |
|---|---|
| Read coils / discrete inputs | 2000 |
| Read holding / input registers | 125 |
| Write multiple coils | 1968 |
| Write multiple registers | 123 |

Exceeding a limit is rejected by `encode_pdu` (returns `invalid_argument`).

---

## Building

```bash
cmake -S . -B build -DMODBUSMECH_NETMECH_DIR=/path/to/netmech
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

Dependencies: C++17, CMake ≥ 3.16, [netmech](../netmech).

### Example Programs

By default the build produces two executables (disable with `-DMODBUSMECH_BUILD_EXAMPLES=OFF`):

```bash
./build/bin/modbusmech_slave  tcp 1502                    # Slave: simulate a single device
./build/bin/modbusmech_master tcp 127.0.0.1 1502 rh 0 10  # Master: read 10 holding registers
```

- `modbusmech_master`: `rh/ri/rc/rd/wr/wrs/wc/wcs/poll` subcommands; options such as `--async`
  (callbacks + built-in timeout), `--inflight N` (TCP pipelining), `--unit`, `--parity E` (8E1),
  `--auto-reconnect`, etc.
- `modbusmech_slave`: `tcp/rtu` transports; `--units` (one instance simulating multiple devices),
  `--idle`/`--max-clients` (connection management), `--boundary silence|length` (RTU frame
  boundary), `--regs` (area size).

The two examples can interoperate with each other as peers to exercise all features;
**for interop testing steps with libmodbus / mthings, see
[docs/interop.md](docs/interop.md)** (including the initial register value table, acceptance
criteria, and common pitfalls).

---

## Directory Structure

```
include/modbusmech/   Public headers
  common.hpp          Function codes / exception codes / Result / error codes / serial parameters
  span.hpp            Lightweight span
  pdu.hpp             PDU encode/decode (pure functions, no IO)
  master.hpp          Master (blocking)
  async_master.hpp    Master (async callbacks + built-in timeout)
  slave.hpp           Slave + RegisterBank

src/
  pdu.cpp             Encode/decode + CRC16 (pure functions)
  rtu.cpp             RTU transport (serial + frame boundary + CRC)
  tcp.cpp             TCP transport (MBAP + transaction IDs + pipelining + on-demand reconnect)
  slave.cpp           Slave (RTU single session / TCP multi-client)
  master.cpp          Master logic (framing / timeout / retry)
  async_master.cpp    Async master (worker threads + dispatch thread)

example/              Example programs (master / slave)
test/                 Unit tests
docs/design/          High-level design / TCP non-blocking evaluation
docs/interop.md       Interop manual (libmodbus / mthings)
```

---

## Using in Other Projects (find_package)

Install netmech first (a subproject of this repo; `EXCLUDE_FROM_ALL` means it is not installed
along with this repo), then install this repo:

```bash
# 1) netmech
cmake -S ../netmech -B ../netmech/build && cmake --build ../netmech/build -j
cmake --install ../netmech/build

# 2) modbusmech (default prefix: Linux /usr/local, Windows C:/Program Files/modbusmech)
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
cmake --install build
```

Then in your own project:

```cmake
find_package(modbusmech REQUIRED)
target_link_libraries(app PRIVATE modbusmech::modbusmech)
```

**No more hand-writing the `libmodbusmech.a + libnetmech.a + pthread` chain** —
`find_dependency(netmech)` in `modbusmechConfig.cmake` locates it, and link libraries and
include paths come along with the imported target.

When the install prefix is not in the default location, pass `-DCMAKE_PREFIX_PATH=<prefix>`
(separate multiple prefixes with semicolons).

---

## Acknowledgments

This project's implementation and documentation were completed with the assistance of
**DeepSeek-V4.1** — architectural decisions and acceptance are the author's responsibility.
See [AUTHORS.md](AUTHORS.md) for details.

---

## License

MIT, see [LICENSE](LICENSE).

## Building as a Shared Library (`-DBUILD_SHARED_LIBS=ON`)

modbusmech builds a static library by default; a shared library can also be built. Key points:

1. **netmech's form follows this library**: with `BUILD_SHARED_LIBS=ON`, CMake forces
   `NETMECH_LIBRARY_TYPE=SHARED` (to avoid multiple copies of the io runtime in one process).
   Therefore, **in shared mode netmech is a separate shared library, and distributions must
   include netmech's binaries (.so/.dll) and its MIT LICENSE**; only in static mode is netmech
   linked statically into this library, with no netmech binaries needed externally (though its
   MIT license text must still be retained).
2. **io thread ownership**: if other modules in the same process statically link netmech
   separately, each gets its own thread pool (**mixing the same io_context across copies will
   crash**); for multi-module sharing, have netmech shared as a shared library (see the next
   section).
3. **Symbol hygiene**: when building shared libraries on Linux/macOS, use
   `-Wl,--exclude-libs,ALL` to hide symbols of statically linked dependencies (in shared mode
   netmech is a separate .so, unaffected by this option).
   The Windows export macro (`MODBUSMECH_API`, export.hpp) **is implemented**: dllexport inside
   the library, dllimport for consumers, with CMake automatically wiring
   `MODBUSMECH_SHARED`/`MODBUSMECH_BUILDING_LIBRARY`.
4. **Before unloading (dlclose)**, all objects must be `close()`d and `netmech::shutdown()`
   called: io threads run in the `.so`'s code, and executing after unload will crash. Normal
   process exit has a fallback (threads are joined in static destructors).
5. netmech must be compiled with PIC (`NETMECH_PIC` is ON by default).

## Deploying with Multiple Protocol Libraries in One Process (Shared netmech)

When modbusmech runs in the same process as httpmech / rtspmech / rtpmech, the recommendation is
**netmech as a shared library**, with each protocol library also built as a shared library and
linked against the shared netmech:

```cmake
# Configure all libraries this way (modbusmech shown as an example)
cmake -S modbusmech -B build -DBUILD_SHARED_LIBS=ON -DNETMECH_LIBRARY_TYPE=SHARED
```

- Only one copy of netmech in the process → one io thread pool;
- The thread count is determined by the application's `netmech::initialize(N)` at the very start
  of `main`, and is shared by all protocol libraries afterward;
- Before exiting, `close()` each library's objects first, then call `netmech::shutdown()`.
- **If you need multiple isolated pools / don't use the default pool**: modbusmech's `create_*`
  all support injecting a `std::shared_ptr<netmech::Runtime>` (default `nullptr` = process-level
  default runtime):

  ```cpp
  netmech::Runtime::Options o;
  o.io_threads = 4;                      // chosen by the application
  auto rt = netmech::Runtime::create(o);

  auto slave  = modbusmech::Slave::create_tcp(1502, sc, bank, ec, rt);
  auto master = modbusmech::Master::create_tcp("127.0.0.1", 1502, mc, ec, rt);
  auto async  = modbusmech::AsyncMaster::create_tcp(host, port, ac, ec, rt);

  // ... use ...

  rt->shutdown();                        // stop only this pool
  ```

  The RTU entry point (`create_rtu`) supports this as well; when no runtime is passed, behavior
  is exactly the same as before.

For implementation details and verification data, see the "Multiple Libraries Sharing netmech"
section of netmech's `docs/packaging.md`.
