# Examples

<img src="https://github.com/ivmarkov/rs-matter-embassy/blob/master/examples/acme.jpg" alt="ACME" width="300" height="670">

The examples are tested and should work on the nrfXX, rPI Pico and esp32XX.

With that said, it is still early days for all of `rs-matter`, `trouble` (the bare-metal BLE stack in use) 
and `openthread` (the OpenThread Rust wrappers) so you might face issues during the initial commissioning.

Please [report](https://github.com/ivmarkov/rs-matter-embassy/issues) those!

Also, currently the persistence is (temporarily) switched off, so if you stop/restart the MCU, you'll have to go over
the commissioning process again, by first removing your device from your Matter Controller.

## Matter Controller

You need one of:
* **Google**:
  * Google Home/Nest or other Google Matter Controller (only the devices with screens support Thread)
  * The Google Home app on your phone
* **Alexa**:
  * Alexa Echo Hub, Echo Dot or other Amazon Matter Controller
  * The Alexa app on your phone
* **Apple**:
  * Apple TV or other Apple Matter Controller
  * An iPhone with the Apple Home app
* **Samsung**
  * A recent TV can act as a SmartThings controller, or the Samsung / Aeotec SmarthThings standalone hub
  * The SmartThings app on your phone
* **IKEA**
  * You need the Dirigera hub, which is a Matter controller and a Thread Border Router

Once you build and flash the firmware, follow the instructions in the phone app.

To start the commissioning process, all apps will ask you to take a screenshot of the QR code which is printed by the firmware when it starts.
Once you do that, you should see a bunch of logs for the commissioning process.

NOTE: Since the firmware is not certified, the app will warn you about that. Disregard and let it proceed anyway.

Upon successful commissioning, you should end up with a Light device which you can turn on/off, and which will also turn on/off by itself every 5 secs.

## How to build and flash

The examples build with stable Rust, except on the Xtensa chips (esp32, esp32s3), which need the `esp` toolchain.
With nightly Rust, you can uncomment the `[unstable]` section in the example's `.cargo/config.toml`, to build
`core` and `alloc` with the example's size-optimized profile instead of linking the prebuilt ones. That also
allows replacing the panic machinery with a plain abort (`-Cpanic=immediate-abort`, see the comment there). For the
nRF52840 `light_thread` example, the first saves 3.6 KB of flash and the second another 57 KB, out of 719 KB.

### rPI Pico and Pico W (RP2040)

(The stock Pico only supports Ethernet using the `light_eth` example and W5500)

```sh
rustup target add thumbv6m-none-eabi

cd rp
cargo build

# Replace `light_wifi` with `light_eth` below to flash the Ethernet example
probe-rs run --chip rp2040 target/thumbv6m-none-eabi/debug/light_wifi
```

### rPI Pico 2 and Pico 2 W (RP2350)

(The stock Pico 2 only supports Ethernet using the `light_eth` example and W5500)

The RP2350 uses a different core and target, so select the matching chip feature
and target (use `rp235xb` instead of `rp235xa` for the QFN-80 RP2350B):

```sh
rustup target add thumbv8m.main-none-eabihf

cd rp
cargo build --no-default-features --features trouble,rp235xa --target thumbv8m.main-none-eabihf

# Replace `light_wifi` with `light_eth` below to flash the Ethernet example
probe-rs run --chip RP235x target/thumbv8m.main-none-eabihf/debug/light_wifi
```

### Espressif MCUs

The RISC-V chips (esp32c3, esp32c6, esp32h2) build with stable Rust, 1.100 or newer:

```sh
rustup target add riscv32imc-unknown-none-elf riscv32imac-unknown-none-elf
```

The Xtensa chips (esp32, esp32s3) need the `esp` toolchain from `espup`:

```sh
cargo install espup
# esp-hal needs Rust 1.100; a plain `espup install` gives an older toolchain
espup install --toolchain-version 1.100.0.0
# Once in every new shell
. $HOME/export-esp.sh
```

The Xtensa targets come without a prebuilt `core` library, so their build commands below build it with
`-Zbuild-std=core,alloc`.

Flashing needs `espflash` (`cargo install espflash`).

`light_wifi`, `light_wifi_persistent` and `light_eth` run on all chips below except the esp32h2, which has no Wifi.
`light_eth` reads the Wifi credentials at build time, so `WIFI_SSID` and `WIFI_PASS` have to be set for every
Wifi build, even if you only flash `light_wifi`.

`light_wifi_ble_central` is `light_wifi` with a BLE stack of the application, which scans for BLE advertisements
while Matter commissions over the same stack, and with a user task that uses the `embassy-net` stack of the
operational network directly. It needs the `trouble` feature (the default).

The Thread examples (`light_thread`, `light_thread_coex`, `light_eth2`, `trv_battery_thread` and
`temp_sensor_battery_thread`) need an esp32c6 or esp32h2. `light_eth2` reads the Thread dataset at build time,
so `THREAD_DATASET` has to be set for every Thread build. `trv_battery_thread` also needs the `case-resumption`
feature, and `temp_sensor_battery_thread` both `case-resumption` and `persistent-subscriptions`.

The Thread examples build the MbedTLS and OpenThread C libraries, which needs `clang`, `cmake` (3.19 or newer)
and `ninja`. Any `clang` that knows the RISC-V target will do, e.g. the one from your Linux distribution.
`espup install --extended-llvm` installs one too, and `export-esp.sh` then points `CLANG_PATH` to it.

`--no-default-features` drops the default BLE host backend along with the default chip, so the commands below
name `trouble`. For the NimBLE host, use `nimble` instead. It builds the NimBLE C code with the `clang` on your
`$PATH`; on the esp32 and esp32s3 that has to be the `clang` from `espup install --extended-llvm`.

#### esp32

```sh
# Wifi credentials should be valid only if you plan to run the `light_eth` "ethernet" example.
# The `light_wifi` example gets your Wifi settings from the Matter Controller automatically.
export WIFI_SSID=foo
export WIFI_PASS=bar

cd esp
cargo +esp build -Zbuild-std=core,alloc --target xtensa-esp32-none-elf --no-default-features --features esp32,wifi,trouble

# Replace `light_wifi` with `light_eth` below to flash the "Ethernet" example
espflash flash target/xtensa-esp32-none-elf/debug/light_wifi --baud 1500000
espflash monitor --elf target/xtensa-esp32-none-elf/debug/light_wifi
```

#### esp32s3

```sh
# Wifi credentials should be valid only if you plan to run the `light_eth` "ethernet" example.
# The `light_wifi` example gets your Wifi settings from the Matter Controller automatically.
export WIFI_SSID=foo
export WIFI_PASS=bar

cd esp
cargo +esp build -Zbuild-std=core,alloc --target xtensa-esp32s3-none-elf --no-default-features --features esp32s3,wifi,trouble

# Replace `light_wifi` with `light_eth` below to flash the "Ethernet" example
espflash flash target/xtensa-esp32s3-none-elf/debug/light_wifi --baud 1500000
espflash monitor --elf target/xtensa-esp32s3-none-elf/debug/light_wifi
```

#### esp32c3

```sh
# Wifi credentials should be valid only if you plan to run the `light_eth` "ethernet" example.
# The `light_wifi` example gets your Wifi settings from the Matter Controller automatically.
export WIFI_SSID=foo
export WIFI_PASS=bar

cd esp
cargo build --target riscv32imc-unknown-none-elf --no-default-features --features esp32c3,wifi,trouble

# Replace `light_wifi` with `light_eth` below to flash the "Ethernet" example
espflash flash target/riscv32imc-unknown-none-elf/debug/light_wifi --baud 1500000
espflash monitor --elf target/riscv32imc-unknown-none-elf/debug/light_wifi
```

#### esp32c6

Wifi:

```sh
# Wifi credentials should be valid only if you plan to run the `light_eth` "ethernet" example.
# The `light_wifi` example gets your Wifi settings from the Matter Controller automatically.
export WIFI_SSID=foo
export WIFI_PASS=bar

cd esp
cargo build --target riscv32imac-unknown-none-elf --no-default-features --features esp32c6,wifi,trouble

# Replace `light_wifi` with `light_eth` below to flash the "Ethernet" example
espflash flash target/riscv32imac-unknown-none-elf/debug/light_wifi --baud 1500000
espflash monitor --elf target/riscv32imac-unknown-none-elf/debug/light_wifi
```

Thread:

```sh
# Thread dataset should be valid only if you plan to run the `light_eth2` "ethernet" example.
# The `light_thread` example gets the Thread dataset from the Matter Controller automatically.
# Get the Thread dataset from a commissioned device (`ot cli dataset active -x`)
# or from your Thread Border Router
export THREAD_DATASET="000003..."

cd esp
cargo build --target riscv32imac-unknown-none-elf --no-default-features --features esp32c6,thread,trouble

# Replace `light_thread` with `light_thread_coex` or `light_eth2` below to flash those examples
espflash flash target/riscv32imac-unknown-none-elf/debug/light_thread --baud 1500000
espflash monitor --elf target/riscv32imac-unknown-none-elf/debug/light_thread
```

#### esp32h2

The `esp32h2` feature turns on `thread`, as the chip has no Wifi.

```sh
# Thread dataset should be valid only if you plan to run the `light_eth2` "ethernet" example.
# The `light_thread` example gets the Thread dataset from the Matter Controller automatically.
# Get the Thread dataset from a commissioned device (`ot cli dataset active -x`)
# or from your Thread Border Router
export THREAD_DATASET="000003..."

cd esp
cargo build --target riscv32imac-unknown-none-elf --no-default-features --features esp32h2,trouble

# Replace `light_thread` with `light_thread_coex` or `light_eth2` below to flash those examples
espflash flash target/riscv32imac-unknown-none-elf/debug/light_thread --baud 1500000
espflash monitor --elf target/riscv32imac-unknown-none-elf/debug/light_thread
```

### Nordic nRF

The nRF examples build with stable Rust and run with `probe-rs` (`cargo install probe-rs-tools`).
The nRF52840 needs the `thumbv7em-none-eabi` target and the nRF54L15 `thumbv8m.main-none-eabihf`
(`rustup target add thumbv7em-none-eabi thumbv8m.main-none-eabihf`).

They build the MbedTLS and OpenThread C libraries and generate the MPSL bindings with `bindgen`, which needs
`clang`, `cmake` (3.19 or newer) and `ninja`. Any `clang` will do, as long as `bindgen` finds the `libclang` of
the same version. Where the two differ (e.g. Ubuntu 26.04 ships `clang` 21 and `libclang` 22), the generated
bindings come out broken; point `LIBCLANG_PATH` to the `lib` directory of your `clang` then.

`light_eth` reads the Thread dataset at build time, so `THREAD_DATASET` has to be set to build it.
`trv_battery_thread` also needs the `case-resumption` feature.

The debug builds of some examples do not fit in the flash of the nRF52840, so the commands below build in release
mode.

#### nRF52840

```sh
# Thread dataset should be valid only if you plan to run the `light_eth` "ethernet" example.
# Get the Thread dataset from a commissioned device (`ot cli dataset active -x`)
# or from your Thread Border Router and set the environment variable
export THREAD_DATASET="000003..."

cd nrf

# Replace `light_thread` with `light_thread_coex` or `light_eth` below to run those examples
cargo run --release --bin light_thread
```

#### nRF54L15

The `light_thread`, `light_thread_coex` and `trv_battery_thread` examples run here;
`light_eth` sets up the radio with the nRF52 peripherals, so it runs on the nRF52840
only. The chip is picked with a Cargo feature, and the target and the `probe-rs` chip
name have to be matched to it by hand.

Note that `--no-default-features` drops the default BLE host backend, RTT logging (`log-rtt`)
and CSL (`csl`) along with the default chip, so these have to be named too. For the BLE host,
that is `trouble` here, or `nimble` for the NimBLE host.

```sh
cd nrf

cargo run --release --no-default-features --features nrf54l15,trouble,log-rtt,csl \
    --target thumbv8m.main-none-eabihf \
    --config 'target."cfg(all(target_arch = \"arm\", target_os = \"none\"))".runner = "probe-rs run --chip nRF54L15"' \
    --bin light_thread_coex
```
