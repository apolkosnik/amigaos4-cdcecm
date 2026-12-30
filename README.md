# cdcecm.device

SANA-II driver for USB Ethernet adapters that speak standard CDC-ECM
(USB class 02/06) on AmigaOS 4.1, written for the Mac mini G4 port.

Adapters that offer ECM as an extra USB configuration are switched to it.
The Realtek RTL8153 (0BDA:8153) has ECM in configuration 2 and is
tested. The driver takes the first unclaimed ECM adapter it finds, unless
`ECM_DEVICE` names one.

**Status:** version 0.1 works on a real Mac mini G4 under AmigaOS 4.1 with
a Realtek RTL8153 adapter: ping, full 1500-byte frames and fragmented
3000/8000-byte pings. Other ECM adapters are untested, so treat it as
experimental. Version 0.2 copies packets through the native hook that
Roadshow offers (`S2_SANA2HOOK`) instead of its 68k functions; tested on the
same Mac mini and adapter chip: files identical both ways, 490 full packets a
second (0.7 MB/s over USB 1.1) at 6 % of the processor, overload, fragments.

An RTL8153 inside a USB hub can need more current than a port gives: on a
PowerBook G4 the port switched itself off (a restart without the hub brings
it back). Use a powered hub there.

## Building

```
make CC=$HOME/opt/ppc-amigaos/bin/ppc-amigaos-gcc
```

## Environment variables

Optional, read when the unit starts.

| Variable | Meaning |
|---|---|
| `ECM_DEBUG=1` | write a log (`RAM:cdcecm.log` unless `ECM_LOG`) |
| `ECM_LOG=<file>` | log file |
| `ECM_MAC=xx:xx:xx:xx:xx:xx` | station address (default: the adapter's own) |
| `ECM_DEVICE=vvvv:pppp` | use only this adapter (hex vendor:product) |

## Setting up the interface

Copy the driver to `DEVS:Networks/`, then add it with an interface file, e.g. `RAM:ECM`:

```
device=DEVS:Networks/cdcecm.device
unit=0
address=10.99.0.1
netmask=255.255.255.0
```

```
AddNetInterface RAM:ECM
```

## Known limitation: same subnet as the built-in Ethernet

Give the adapter **its own subnet**. Roadshow cannot add a second interface
on the subnet the built-in Ethernet (gmac.device) already uses: a full
netmask fails with "Object exists". Working around that with a /32 netmask
brings the interface up and normal traffic works, but a fragmented IP
packet arriving on it (e.g. `ping -s 3000`) crashes Roadshow's
"TCP/IP Control" task.

This is not a driver fault. With the adapter on its own subnet, 3000- and
8000-byte fragmented pings pass with no loss on both ax88179.device and
cdcecm.device. Using the adapter as the only interface should also avoid it.

## Speed

The Mac mini G4 runs its USB ports through OHCI only (USB 1.1, 12 Mbit/s),
so throughput is about 1 MB/s whatever link speed the adapter reports.

## License

GPL-2.0-or-later; see `LICENSE`. The USB Ethernet framing follows Linux's usbnet
(credited in the source); no code from AmigaOS itself is included.
The AmigaOS 4 SDK headers are needed to build it and are not part of this
repository.
