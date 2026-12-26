# wifi-Improve

[简体中文](README.md) · **English**

I maintain this Debian hotspot driver for the Broadcom BCM43224. **RC1.3.0** updates both `brcmsmac` and Linux `mac80211`. Compared with the previous beta, saturated bidirectional echo P99 fell from **72.44 to 11.22 ms** and average host CPU utilization fell from **29.22% to 24.01%**.

## RC1.3.0 measurements

One PC generated LAN traffic on a 5 GHz, 40 MHz hotspot with a second station associated. Each build ran the same four 20-second workloads in both orders with 40 TCP echoes per second. The baseline was RC1.2.9 with the aggregation recovery patch. Rates are delivered payload throughput, summed across both directions for bidirectional and variable load.

| Workload | RC1.2.9 → RC1.3.0 Mbps | Echo P99 ms |
|---|---:|---:|
| Saturated download | 118.23 → 155.27 | 39.21 → 9.26 |
| Saturated bidirectional | 147.71 → 168.48 | 19.04 → 11.22 |
| Rapid load changes | 122.53 → 136.42 | 21.77 → 34.65 |
| 30 Mbps upload | 29.98 → 29.97 | 72.24 → 3.97 |

Equal-time throughput rose 17.1%. Host CPU time fell from 68.62 to 62.69 seconds/GB. Average host utilization rose from 22.43% to 24.01% while handling the higher traffic rate. Power was not measured. In 12 additional alternating windows, bidirectional and variable-load P99 reached 12.16 and 16.38 ms respectively. Variable load still had seven echoes above 100 ms and one AP transmit failure. Client sleep remains a source of long delays. The [workload CSV](benchmarks/rc1.3.0.csv) includes intermediate builds and the repeat. A second station joined during the first D run.

The driver tries pairing consecutive queued TCP segments in an A-MSDU and checks service time and retries to decide whether to continue. It shortens fresh batches after congestion or wake and keeps one absolute deadline for a sleeping batch. The first eligible station can use a single hardware RX address. Other stations use software without any client address in the source. Tests used `beacon_int=50` and `dtim_period=2` on the AP, keeping the DTIM interval at 100 TU. PC settings were unchanged.

## Historical comparison of stock brcmsmac and RC1.2.9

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
| **RC1.3.0** | Packet pairing, radio-wide load estimates and wake recovery | Download **155.27**, combined bidirectional **168.48**, P99 **11.22 ms** |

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

## Build RC1.3.0

Place the Debian Linux 6.12.115 original source archive at the repository root. Install matching amd64 headers, Git and build tools. These commands build both modules in a fresh directory.

```sh
set -eu
src=linux_6.12.115.orig.tar.xz
echo "eaccd6c987f438de08039859df5507600a31245bb041ca62f2ef3fd30bd2172d  $src" | sha256sum -c -
mkdir build-rc130
cp -r driver/brcmsmac driver/include build-rc130/
tar -xf "$src" -C build-rc130 --strip-components=1 linux-6.12.115/net/mac80211
git apply --directory=build-rc130 patches/mac80211-6.12.115.patch
cp build-rc130/brcmsmac/ccmp_ssse3.c build-rc130/brcmsmac/ccmp_ssse3.h build-rc130/net/mac80211/
(cd build-rc130 && sha256sum -c ../sources.sha256)
for dir in brcmsmac net/mac80211; do
    make -C /lib/modules/6.12.115+deb13.1-amd64/build M="$PWD/build-rc130/$dir" CONFIG_BRCMSMAC=m KCFLAGS=-fstack-usage modules
    name=$(basename "$dir")
    objcopy --strip-debug "build-rc130/$dir/$name.ko" "build-rc130/$name.ko"
done
```

The runtime modules are in `build-rc130/`. Each subdirectory retains the full debug copy. See the [tested module options](module-options.txt). The patch affects the shared wireless stack on the tested Debian amd64 kernel. Keep the original modules and an independent recovery path. These commands only build the modules.

The [measurements for six workloads (CSV)](benchmarks/rc1.2.9.csv) report upload and download from the client's perspective. Latency is the local echo round-trip time. Wireless CPU seconds/GB is sampled Linux wireless kernel-stack time divided by payload delivered in both directions, where 1 GB is one billion bytes.

Each source file retains its upstream copyright and license terms. The module declares GPL and the SSSE3 implementation is marked GPL-2.0-or-later. [Full GPLv2 license text](COPYING)
