# wifi-Improve

[简体中文](README.md) · **English**

I modified the Linux `brcmsmac` driver for my Broadcom BCM43224 on Debian. Initially I could only run a 2.4 GHz hotspot, with PC downloads of 35.09–64.88 Mbps. On 5 GHz, **RC1.2.9** delivered **119.49 Mbps under saturated download, or 1.84–3.41× the speeds in the four original runs**.

## Stock brcmsmac and RC1.2.9

The daily RC1.2.9 setup runs Debian kernel `6.12.115+deb13.1-amd64` on 5 GHz channel 36 with 40 MHz bandwidth.

| Measurement | Original 2.4 GHz hotspot | RC1.2.9 |
| --- | --- | --- |
| PC download from the hotspot | Best on channel 1: 36.42 Mbps. Best on channel 11: 64.88 Mbps | **119.49 Mbps**, or **3.28× and 1.84×** the best runs on the respective channels |
| Local latency during download | **10 of 82 gateway pings exceeded 350 ms** during 4 MiB file downloads | Under saturated download, **the slowest of 1,600 local echoes took 152.18 ms**. P99 was 74.31 ms |
| Wireless CPU time to transfer 1 GB | Not recorded | An estimated **37.37 seconds** across six equally timed workloads and **31.59 seconds** under bidirectional saturation |

## Changes in RC1.2.9

The driver went from 54,335 to **48,843 lines**, a reduction of 5,492 lines (10.11%). In the 2026-12-11 comparison, estimated wireless CPU time per GB fell from **48.46 to 37.37 seconds (−22.89%)** across six equally timed workloads.

| Workload | RC1.2.8 → RC1.2.9 throughput (Mbps) | Echo P99 (ms) |
| --- | --- | --- |
| Bidirectional saturation | Upload 49.82 → 56.44, download 72.55 → 90.34 | 29.35 → 26.05 |
| Changing load | Upload 40.54 → 50.81, download 50.33 → 62.82 | 33.57 → 26.35 |
| Moderate upload | 30.00 → 30.00 | 40.33 → 95.41 |
| Saturated download | 108.57 → 119.49 | 15.65 → 74.31 |

Each version ran six workloads, with 2 runs of 20 seconds per workload. The same PC generated the traffic. The earlier build had 2 clients associated and the new build had 1, with different signal levels. On the new build, 15 echoes during moderate upload and 8 during saturated download exceeded 100 ms. Both bidirectional saturation and changing load had 0 such echoes. [2026-12-11 comparison](benchmarks/rc1.2.9.csv) · [2026-12-06 historical results](benchmarks/rc1.2.8.csv)

## Driver milestones and measurements

[![Eight stages of the BCM43224 driver, from the stock 2.4 GHz hotspot to RC1.2.9](assets/bcm43224-evolution.en.svg)](assets/bcm43224-evolution.en.svg)

<details>
<summary>Show the changes and measurements for all eight stages</summary>

Upload and download are from the client's perspective. Throughput is in Mbps. The one-way tests ran upload and download separately. The bidirectional tests ran both at the same time.

| Stage | Driver change | Local measurement |
| --- | --- | --- |
| Stock 2.4 GHz / 20 MHz | The stock driver started a 5 GHz hotspot, but clients received no usable beacon frame | Single TCP stream to the same PC: 36.42 and 35.09 on channel 1, 57.95 and 64.88 on channel 11 |
| 5 GHz / 20 MHz | Restored the initialization-table terminator lost in the 666.2 firmware conversion and corrected the beacon type written by the driver | Three consecutive 64 MiB downloads to the PC: 86.14, 85.96 and 85.87 |
| 5 GHz / 40 MHz | Updated channel registration, PHY configuration and the bandwidth advertised in beacons so clients could negotiate 40 MHz | The PC negotiated 270 Mbps in both directions. Its first 8 MiB HTTP download ran at about 11.5 Mbps |
| Transmit aggregation and rate control | Expanded A-MPDU batches from 4 to 16 frames, used Block ACK to confirm individual frames and later added rotation between devices | An early 15-second phone download averaged 86.11. In a later short guard interval (SGI) experiment, a single client reached 164.87 over a 60-second download |
| RC1.1 | Fixed missing transmit results when an aggregation session closed | PC retest on the daily build: 127.90 upload and 139.81 download in separate runs |
| RC1.2.2 → RC1.2.5 | Introduced hybrid CCMP and then added safe reuse of hardware key slots | In the same RC1.2.2 boot, enabling acceleration took saturated upload from 138.4 to 149.7 and download from 136.3 to 152.4. RC1.2.5 showed hardware decryption on every one of 55 consecutive reconnects |
| RC1.2.8 (2026-12-06) | Selected per-frame or batch checks according to traffic and combined task notifications within each batch | Separate tests: **135.01** upload and **138.05** download. Under simultaneous saturation: **72.50** upload, **102.40** download, echo P99 **9.93 ms** |
| **RC1.2.9 (2026-12-11)** | Refined bidirectional load detection, reused encryption work within a packet and narrowed the peer-slot scan | Separate runs: **108.70** upload and **119.49** download. Both directions saturated: **56.44** upload and **90.34** download, echo P99 **26.05 ms** |

</details>

## How the driver improves throughput, latency and CPU cost

### Throughput · Send more frames each time the radio wins the channel

Initially, Debian reported that the 5 GHz hotspot had started, yet the PC could not find it. Clients discover the network from **beacon frames** broadcast periodically by the access point. After restoring the missing firmware initialization-table terminator and correcting the beacon type, the PC could download at about 86 Mbps on 20 MHz. I then set both the radio's physical layer (PHY) and the bandwidth advertised in beacons to 40 MHz. The PC reported a 270 Mbps link, but its first file download ran at only about 11.5 Mbps.

Even with the wider channel, contending for airtime, transmitting a preamble and waiting for an acknowledgement take time. With **A-MPDU (frame aggregation)**, the driver groups several frames for the same client into a single transmission. The receiver sends a **Block ACK (block acknowledgement)** showing which frames arrived. The driver uses their sequence numbers to retry the missing frames. When several devices are downloading, each gets a bounded batch before the next device takes a turn.

### Latency · Handle a lone packet immediately and share checks under load

This batching happens on the host. At low load, the driver checks each packet as it arrives. When the upload is already busy, it reads the clock once for the frames in the current batch. Once the batch finishes, it notifies the receive and transmit tasks in their original order. The first packet need not wait for a timer to collect another packet.

RC1.2.9 normally checks the load every 80 ms. Once either direction has carried 800,000 bytes, the driver can reassess after just 40 ms. It starts batch checks at 8 Mbps total traffic and returns to per-frame checks below 4 Mbps. The gap between the two thresholds is called **hysteresis** and helps prevent repeated switching.

When downloads dominate, per-frame checks help preserve download speed. The earlier policy could mistake a busy two-way transfer for a download when the download rate exceeded twice the upload rate. Download priority now starts only at 80 Mbps or more downstream with less than 8 Mbps upstream. An upload rate of 16 Mbps is sufficient to exit. For example, at 100 Mbps down and 30 Mbps up, the driver uses batch checks.

### CPU cost · Let the radio handle some encryption and avoid repeated host checks

When the PC uploads, the hotspot's radio receives the ciphertext and decrypts it on the chip. On download, the radio encrypts individual frames. For an aggregate, the host CPU encrypts the frames using **SSSE3 vector instructions**, then hands them to the radio to transmit together, up to 32 frames at a time. This division of work applies to the enrolled PC's **CCMP-128 unicast** traffic, meaning data protected by CCMP-128 between the hotspot and that PC. The Linux wireless subsystem `mac80211` checks packet numbers to prevent old packets from being accepted again. Enabling this path in RC1.2.2 reduced wireless CPU time per GB by **36.0% on saturated upload** and **30.2% on saturated download**.

After a reconnect, the chip only reports which **key slot** it used, the location where the radio stored the key. Even after the key has been wiped, a frame that it decrypted may still be queued. The driver waits for old transmissions to settle and for the receive queue to pass the old frames before reusing the slot. Hardware decryption remained active on every one of 55 consecutive reconnects.

RC1.2.9 reuses the first round of counter encryption within a packet and moves duplicate key definitions into a shared header. The scheduler scans only up to the highest peer slot ever allocated, keeping disconnected clients with outstanding frames in scope. The driver combines repeated state checks under the same lock and verifies each frame on submission and reclamation.

## Convert the 666.2 firmware

Run these two commands from the repository root. The [converter](tools/convert_firmware.py) uses only the Python 3 standard library, preserves the terminators in all eight initialization tables and verifies the input and output SHA-256 digests. It writes both files to `out/brcm/gateway666/`.

```sh
curl -fLO https://sources.openwrt.org/broadcom-wl-5.100.138.tar.bz2
python3 tools/convert_firmware.py broadcom-wl-5.100.138.tar.bz2 out
```

## Build RC1.2.9

The source targets BCM43224 on Debian amd64 kernel `6.12.115+deb13.1-amd64`. On a Linux host with matching kernel headers and build tools, run this command from the repository root:

```sh
make -C /lib/modules/6.12.115+deb13.1-amd64/build M="$PWD/driver/brcmsmac" CONFIG_BRCMSMAC=m modules
```

The output is `driver/brcmsmac/brcmsmac.ko`. At runtime the driver needs the 666.2 firmware pair with the corrected initialization table. It requests both files under `brcm/gateway666/` in the firmware directory. Use the [firmware filenames and SHA-256 digests](firmware.sha256) to check your copies. This repository publishes the driver in source form.

The measurements above used the daily build enrolled for the test PC. In the public source, the six address bytes in `memcpy(wlc->cc.addr, ...)` in [main.c](driver/brcmsmac/main.c) are zero, so no device uses the dedicated hybrid acceleration path by default. To reproduce that path, replace the initializer locally with the six bytes of your test client's address and rebuild. The [tested module parameters](module-options.txt) list the wireless settings of the daily build.

The [measurements for six workloads (CSV)](benchmarks/rc1.2.9.csv) report upload and download from the client's perspective. Latency is the local echo round-trip time. Wireless CPU seconds/GB is sampled Linux wireless kernel-stack time divided by payload delivered in both directions, where 1 GB is one billion bytes.

Each source file retains its upstream copyright and license terms. The module declares GPL and the SSSE3 implementation is marked GPL-2.0-or-later. [Full GPLv2 license text](COPYING)
