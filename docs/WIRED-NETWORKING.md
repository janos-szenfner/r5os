<!--
SPDX-FileCopyrightText: 2026 R5 Operating System Contributors
SPDX-License-Identifier: MIT
-->
# Wired networking validation and hardware audit

This is the wired-networking test contract. A row is done only when the
test ran on the named system and the build/log is recorded in the pull
request or changelog. QEMU user networking is useful for basic smoke
tests, but it is not a LAN and cannot validate multicast, router
advertisements, or real link-layer behavior.

## Validation matrix

| Area | Required test | Status |
|---|---|---|
| IPv4 DHCP | Acquire address, mask, gateway, and DNS on a normal LAN | Not validated for the current hardening branch |
| IPv4 DHCP renewal | Renew a lease after the server changes gateway, mask, broadcast, and DNS; confirm the interface and resolver follow the new lease | Not validated |
| IPv4 DHCP failure | Remove the DHCP server; confirm fallback happens without a panic or resolver corruption | Not validated |
| IPv4 link-local | Confirm a random non-reserved `169.254` candidate, ARP probing, conflict retry, DHCP recovery afterward, and no conflict with a second host | Implementation started; not runtime-validated |
| IPv4 malformed input | Truncated packets, truncated options, bad fixed-width lengths, invalid masks, invalid routers, and out-of-bounds overload data must be ignored safely | Compile-tested only |
| Static IPv4 | Valid manual configuration applies; invalid address, non-contiguous mask, or off-subnet gateway is rejected visibly in Settings | Compile-tested only |
| IPv6 link-local | Link-local address is installed only after DAD; a DAD failure does not leave the tentative address usable | Not runtime-validated |
| IPv6 SLAAC | SLAAC-only network configures a global address, prefix route, default route, and RDNSS DNS | Previously tested only in the older implementation; current branch not validated |
| IPv6 stable privacy | Global SLAAC addresses do not embed the MAC address, are stable per network, and change after a DAD collision retry | Compile-tested only |
| DHCPv6 coordination | No DHCPv6 traffic before the first RA; M=0/O=0 means no DHCPv6; M=0/O=1 uses stateless information-request; M=1 permits IA_NA | Compile-tested only |
| DHCPv6 lease | IA_NA acquire, renew, rebind, expire, release, and removal are correct on a server-backed LAN | Not validated |
| Multiple routers | Two advertising routers produce predictable route selection, expiration, and recovery when one router disappears | Not implemented |
| Multihoming | Ethernet plus Wi-Fi, or two Ethernet interfaces, produce deterministic default-route priority and no resolver flapping | Not implemented |
| Interface lifecycle | Cable unplug/replug, interface down/up, DHCP lease cleanup, SLAAC withdrawal, DHCPv6 release, and DNS removal all behave consistently | Partially implemented; not validated |
| USB Ethernet hotplug | Insert/remove a supported USB Ethernet adapter while Settings is open; the list updates and networking recovers | Compile-tested only |
| DNS | DHCPv4 DNS, RDNSS, DHCPv6 DNS, manual DNS, link-local DNS zone IDs, atomic writes, and no partial `resolv.conf` after interruption | Compile/static-tested only |
| Settings errors | Invalid input and write failures are visible in the page and do not silently apply partial state | Compile-tested only |

## Virtual-machine smoke matrix

| System | NIC | Required coverage |
|---|---|---|
| QEMU | virtio-net | Boot, DHCPv4, IPv6 link-local, basic HTTP/DNS |
| QEMU | e1000 | Driver attach and DHCPv4 |
| QEMU | rtl8139 | Legacy driver attach and DHCPv4 |
| VirtualBox bridged | virtio or Intel PRO/1000 | Real LAN multicast, RA/DHCPv6 behavior, mDNS interaction |

QEMU user networking must not be recorded as LAN validation.

## Hardware audit (source tree, December 2026)

This table is an audit of what the tree appears to contain. It is not a
support promise. “Present” means a driver exists; it does not mean the
device was tested.

| Hardware family | Tree state | Audit result |
|---|---|---|
| Intel I210/I211 and many I219 generations | `ipro1000` present | Important modern Gigabit coverage; needs real-hardware link, throughput, suspend, and cable-event testing |
| Realtek RTL8125/8126/8127 PCI multi-gigabit | `rtl8125` present, including device IDs `0x8125`, `0x8126`, `0x8127` | Better coverage than expected; needs real-hardware validation and feature audit |
| Intel I225/I226 | No separate igc-style driver found | Important modern 2.5G gap |
| Realtek RTL8152/8153/8156 USB Ethernet | No dedicated driver found | Important USB-C/USB-A adapter gap; some adapters may not use standard ECM/NCM |
| USB CDC ECM/NCM | `usb_ecm` and `usb_ncm` present | Generic adapter coverage exists; device matrix required |
| USB RNDIS | `usb_rndis` present | Useful for some adapters/tethering; device matrix required |
| Aquantia/Marvell multi-gigabit | No current AQC107/AQC111/AQC113-class driver found | Multi-gigabit gap |
| Modern Intel 10G X710/X722/ixgbe class | No current driver coverage found | High-end wired gap |
| Legacy PCI Fast Ethernet/Gigabit | numerous inherited drivers (`rtl8139`, `ipro100`, `broadcom570x`, `marvell_yukon`, and others) | Keep, but test claims must name exact PCI IDs and systems |

## Driver feature audit required before support claims

For every wired driver that is claimed as supported, record:

- exact PCI or USB vendor/device ID and revision;
- link detection at 10/100/1000/2500 Mbit/s as applicable;
- cable unplug/replug recovery;
- DHCPv4 and IPv6 traffic;
- throughput and packet-loss smoke result;
- checksum/TSO/offload behavior;
- MTU behavior, including whether non-1500 MTUs work;
- Wake-on-LAN support, or explicitly unsupported;
- suspend/resume behavior;
- behavior when the device is removed (USB) or disappears;
- whether media type and speed are correctly reported to Settings.

## Architectural work still open

- Complete RFC 3927 behavior: correct probe timing, announcements,
  ongoing conflict defense, rate limiting, and interaction with later DHCP
  recovery.
- Replace the distributed IPv4/IPv6/DHCP/RA/DNS decisions with one explicit
  per-interface state machine.
- Model multiple IPv6 routers, router preferences, deprecating prefixes,
  and multiple simultaneous default routes.
- Add interface metrics/policy and deterministic wired-over-Wi-Fi behavior.
- Replace heuristic global `resolv.conf` merging with explicit per-interface
  resolver state, while preserving the simple Settings UI.
- Validate and, where necessary, correct media/link reporting in the wired
  drivers before exposing advanced controls.
