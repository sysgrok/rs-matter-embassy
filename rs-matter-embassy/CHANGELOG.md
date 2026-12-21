# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [?.??.?] - ????-??-??
* Fix: `OtNetCtl::connect` waits 60 s for Thread to attach, rather than 20 s, longer than OpenThread's restore of a Leader or Router role saved before a reboot (~35 s); a node that had been Leader of a partition of its own never re-attached
* Breaking: `embassy-sync` 0.9, like `rs-matter` and `openthread`
* New: `TroubleBtpGattService`: the BTP GATT peripheral of the `trouble` backend over a `trouble-host` stack which the user builds, e.g. to use the central role of the same BLE controller too
* New: `NimbleBtpGattService`: the same for the `nimble` backend, over a `nimble-rs` host which the user builds; the user passes the events of the host to its `NimbleBtpGattContext` first
* New: `PreexistingWifiRadio` and `PreexistingThreadRadio` take a GATT peripheral of the user, in a `PreexistingGatt`, instead of a BLE controller, e.g. one of the two services above
* New: `wireless::esp::create_wifi_controller`: the `esp-radio` Wi-Fi controller with the settings of `EspWifiRadio`, e.g. for a `PreexistingWifiRadio`
* New: ESP example `light_wifi_ble_central`: a BLE central and a user task on the native `embassy-net` stack next to Matter
* `cyw43` is no longer built with its `firmware-logs` feature; an application can enable it itself
* New: over `embassy-net`, routes to the prefixes that routers advertise in Route Information Options, such as those of Thread networks behind border routers, which `embassy-net` ignores (`XARXA_ROUTE_COUNT=19` for the 16 Matter asks for)
  * Breaking: `create_enet_stack` returns an `EnetRunner`, which keeps them, rather than the `embassy-net` `Runner`
* New: over `embassy-net`, the node also gets routable IPv6 addresses (ULA / GUA) with SLAAC, besides the link-local one, so that controllers in other subnets can reach it; room for the three Matter asks for needs `XARXA_IFACE_ADDR_COUNT=5` and `XARXA_SLAAC_PREFIX_COUNT=3` (see `create_enet_stack`)
* Breaking: Matter runs over TCP with one of the new `large-buffers-*` features, which enable those of `rs-matter` and `tcp`; with `tcp` alone, the application has TCP sockets over `embassy-net`, and Matter stays on UDP
* New: the build fails when `embassy-net` has room for fewer sockets than the Matter stack opens (`XARXA_UDP_SOCKET_COUNT`, `XARXA_TCP_SOCKET_COUNT`; see `EnetStack`)
* New: on esp-hal `main`, an ESP image can have both the Wi-Fi and the Thread radio (esp-rs/esp-hal#6990), and `EmbassyAnyNetwork` runs one of them
* Fix: the ESP and RP Wi-Fi drivers name their network controller by reference, as they hand it to the stack, so the data model handler is compiled once rather than twice
* New: `EspWifiRadio::with_controller_config`, for the configuration of the `esp-radio` Wi-Fi controller, such as fewer static RX buffers
* New: the node sizes the `openthread` resources: `OtMatterResources` takes the sizes as const generics, which default to the `OT_*_DEFAULT` constants, and `EmbassyThreadNetwork`, `EmbassyAnyNetwork` and `OtNetContext` take the resources type (`OtMatterResourcesAccess`), e.g. `EmbassyThreadNetwork<ThreadNetworks, OtMatterResources<1, 4096>>`
  * Breaking: where Rust does not infer them, the defaults have to be named, e.g. `<OtNetContext>::new()`
  * The UDP receive buffer defaults to 4 KB (`OT_UDP_RX_BUF_SZ_DEFAULT`), as on the `openthread` with esp-rs/openthread#135 it holds the received packets of all sockets, rather than one packet per socket
* New: the node sizes the Matter-over-TCP buffers of `embassy-net` the same way: `EnetMatterTcpBuffers` takes the sizes as const generics, which default to the `ENET_*_DEFAULT` constants, and `EmbassyEthNetwork`, `EmbassyWifiNetwork`, `EmbassyAnyNetwork` and `EmbassyNetContext` take the buffers type (`EnetMatterTcpBuffersAccess`)
  * Breaking: `ENET_MATTER_TCP_RX_BUF_SIZE` and `ENET_MATTER_TCP_TX_BUF_SIZE` are now `ENET_MATTER_TCP_RX_BUF_SIZE_DEFAULT` and `ENET_MATTER_TCP_TX_BUF_SIZE_DEFAULT`
* New: `OtStackId` and `EnetStackId`, which name the native stacks of `OtNetStack` and `EnetStack`: a task run with `NetStack::run_native`, such as a `UserTask`, gets the `OpenThread` instance or the `embassy-net` interface, e.g. for TCP sockets of its own
* New: TCP sockets over OpenThread for the application, behind the `openthread-tcp` feature (`EmbassyThread::with_tcp`)
  * With a `large-buffers-*` feature too, Matter runs over TCP on them (`T=4`), with one listener and two sockets of them (`EmbassyThread::with_tcp_config`, `OtNetStack::new_with_tcp`)
  * Breaking: on the `openthread` with TCP support (esp-rs/openthread#133, from its `main` until its release), which creates OpenThread with `OpenThread::new_with`
  * Breaking: `OtThreadRunner::run` and `run_coex` take `&mut self`
* New: for a factory reset, `ot::reset_settings`, which forgets the persisted OpenThread settings but the SRP key, and `EspNvsKvBlobStore::remove_all`
* New: Software Diagnostics (`sw_diag`): `EmbassySwDiag` reports the heap and the call stacks (`CallStack`, painted to measure how deep they went) as threads; `sw_diag::esp` has the main stack and the `esp-alloc` heap
  * With the `executor-trace` feature, `sw_diag::trace` keeps how busy each executor is, and the polls of each task, from the trace hooks of `embassy-executor`, which it takes
* New: the Thread active and pending timestamps and the delay, in Thread Network Diagnostics
* New: `EspNvsKvBlobStore`, behind the `esp-nvs` feature: a `KvBlobStore` over an NVS partition in the format of ESP-IDF (the `esp-nvs` crate), with the keys of `rs-matter-espidf`, so that a node moving from ESP-IDF keeps its state
* Breaking: on `rs-matter` 0.5, `openthread` 0.5 and `nrf-802154` 0.2
* Breaking: on `esp-hal` 1.3 and `esp-radio` 1.0.0-rc.0
* Fix: the Thread network scan finds the network names, as it uses an MLE Discovery scan (`OpenThread::discover`) rather than a beacon scan; it keeps the strongest answer of each network and reports the strongest networks first
  * Breaking: `OtNetCtl::new` takes the buffer for the scan results, `OtMatterResources::scan_results` (new: `OtScanResults`)
* Breaking: on `embassy-net` from GIT, which runs on `xarxa` instead of `smoltcp`
* nRF54L: `embassy-time` runs on GRTC CC 0, as MPSL takes CC 7 to 11
* New: Matter over TCP with `embassy-net`, behind the `tcp` feature (`EnetStack::new_with_tcp`, `with_tcp_config`)
* New: `WifiConfig` and `with_wifi_config` on `EspWifiRadio` and `EspWifiController`, to configure Matter scan settings (default per channel: `ESP_WIFI_SCAN_TYPE_DEFAULT`), 802.11 protocols (e.g. 802.11ax on ESP32-C6), and station association options
* Fix: the ESP Wi-Fi scan reports the strongest networks first, and scans each channel for 120 ms, as ESP-IDF does
* Fix: with the `nimble` backend, the BLE peripheral stops advertising and disconnects when the commissioning window closes; before, a controller that outlives the peripheral's run (`ControllerGattPeripheral`, e.g. the Pico W) kept advertising. The `trouble` backend still has this problem (TODO)
* Breaking: no `edge-nal`, `edge-nal-embassy` or `edge-nal-openthread`; `EnetStack` and `OtNetStack` implement the `NetStack` of `rs_matter::stack` themselves. The `nal` module and the `edge-nal-embassy` re-export in `enet` are gone
  * `embassy-net` gets only the features the stack needs (UDP, IPv4, IPv6, multicast, DHCPv4, Ethernet); an app that needs e.g. TCP or DNS turns them on itself
  * `EnetMatterUdpBuffers::init`, for building the buffers in place
* Fix: a Thread node joins the IPv6 multicast groups the stack asks for (Matter groups), instead of ignoring them
* New: `EmbassyAnyNetwork`, for a node that runs Ethernet, Wifi or Thread, picked at runtime with `wireless::select_net_type`; its `EmbassyAnyNetContext` holds the `embassy-net` or the `openthread` context in the same memory. Drive it with an `AnyNetDriver` of the Embassy drivers. `EmbassyGatt::net_context_mut`
* The stacks that commission over BLE need `BTP_BUMP_SIZE` more in their bump arena, as the examples show, since `rs_matter::stack` keeps the BTP transport there
* Breaking: no stack aliases; a stack is a plain `MatterStack` over `EmbassyEthNetwork`, `EmbassyWifiNetwork`, `EmbassyThreadNetwork` or `EmbassyAnyNetwork` (a networks store plus the contexts the drivers need), as in `MatterStack<'a, B, EmbassyWifiNetwork, E>`. Each takes a store of its network type. `EmbassyEthMatterStack`, `EmbassyWifiMatterStack`, `EmbassyThreadMatterStack`, `EmbassyWirelessMatterStack`, `EmbassyWirelessBle`, `EmbassyEth` and `EmbassyNet` are gone, and `EmbassyGatt` no longer holds the user data
* Breaking: on the `stack` of `rs-matter`; the driver traits are gone, as `EmbassyWifi`, `EmbassyThread` and `EmbassyEthernet` implement the drivers of the stack for each radio, and `*Driver` is `*Radio`
* Breaking: update to the `rs-matter` split into crates; `root_handler` takes the `Matter` instance, as per `rs-matter-stack`
* Raise MSRV to 1.92, as per `rs-matter`
* Use `rs-matter`'s `utils::futures`, `utils::timers` and `utils::storage` instead of depending on `embassy-futures`, `embassy-time` and `heapless`
* `SeqMapKvBlobStore` tracks the keys in flash, so a missing key (e.g. an unused fabric index) costs no flash scan anymore; on `sequential-storage` 8
  * Breaking: `SeqMapKvBlobStore::new` is no longer `const`; MSRV is 1.87
* Fix: a Thread ICD's child timeout follows its slowest polling interval as the ICD sets it, not as it was when Thread came up, so that the parent keeps a LIT child between its polls
* Fix: the Thread SRP host name comes from the Thread extended address, not the factory EUI-64, so that the SRP server does not refuse a node whose flash was erased for up to 14 days
* Fix: `OtMdns` serves resolves and browses only while the SRP client has a server, so that a resolve (e.g. an ICD Check-In) right after boot isn't sent before the node can reach it
* Thread Network Diagnostics: the MAC and MLE counters (advertise with `thread_diag(mac_counts, mle_counts)`); the hardware address of the Thread interface is its extended address
* Wi-Fi Network Diagnostics: BSSID, security type, channel and RSSI with `esp-radio`; RSSI with `cyw43`
* Ethernet Network Diagnostics over `embassy-net`: carrier detect and packet counts (advertise with `eth_diag(carrier_detect, packet_counts)`)
  * Breaking: the Ethernet `run_preex` takes an `EthDiag`, as per `rs-matter-stack`
* The Wi-Fi and Thread networks take the networks store type as a parameter, `S` (`EmbassyWifiNetwork<S>`, `EmbassyThreadNetwork<S>`), as per `rs-matter-stack`; by default a `WirelessNetworks` with `DEFAULT_MAX_NETWORKS` networks
