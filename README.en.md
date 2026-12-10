# wifi-Improve

[简体中文](README.md) · **English**

I started modifying Linux's `brcmsmac` driver because my Broadcom BCM43224 could run a 2.4 GHz hotspot on Debian, but clients could not see its 5 GHz network. The same card now delivers **138.05 Mbps** to a PC on 5 GHz, **2.13–3.93×** the 35.09–64.88 Mbps recorded in the original four 2.4 GHz download runs.

## Stock driver and RC1.2.8

The daily configuration uses Debian kernel `6.12.115+deb13.1-amd64`, channel 36 and 40 MHz bandwidth. Upload and download are from the client's perspective.

| Measurement | Original 2.4 GHz hotspot | RC1.2.8 |
| --- | --- | --- |
| PC download | Best on channel 1: 36.42 Mbps. Best on channel 11: 64.88 Mbps | **138.05 Mbps**, or 3.79× and 2.13× the respective best runs |
| Local latency during download | 10 of 82 gateway pings exceeded 350 ms during 4 MiB transfers | 1,600 echoes under saturated download. P95 **5.38 ms**, P99 **6.24 ms**, maximum **8.90 ms** |
| Wireless CPU time per GB | No per-GB measurement | **44.73 CPU-s/GB** across six equally timed workloads, **38.62 CPU-s/GB** under bidirectional saturation |

## Driver milestones

| Stage | What changed | Local measurement |
| --- | --- | --- |
| Stock, 2.4 GHz / 20 MHz | Starting the 5 GHz AP produced no usable beacon | Single-stream PC downloads: 36.42 and 35.09 Mbps on channel 1, 57.95 and 64.88 on channel 11 |
| 5 GHz / 20 MHz | Restored a missing firmware initialization-table terminator and corrected the beacon type | Three 64 MiB downloads: 86.14, 85.96 and 85.87 Mbps |
| 5 GHz / 40 MHz | Matched channel registration, radio configuration and advertised bandwidth | The PC negotiated 270 Mbps in both directions. Its first 8 MiB HTTP download ran at about 11.5 Mbps |
| Frame aggregation and rate control | Expanded A-MPDU batches from 4 to 16 frames, used Block ACK feedback and rotated between clients | An early 15-second phone download averaged 86.11 Mbps. A later single-client short-guard-interval experiment reached 164.87 Mbps over 60 seconds |
| RC1.1 | Accounted for pending transmit results after an aggregation session closed | Separate PC upload and download: 127.90 and 139.81 Mbps |
| RC1.2.2–RC1.2.5 | Split CCMP work between radio and CPU, then added safe hardware key-slot reuse | On RC1.2.2, acceleration took saturated upload from 138.4 to 149.7 Mbps and download from 136.3 to 152.4 Mbps. RC1.2.5 retained hardware decryption through 55 reconnects |
| **RC1.2.8** | Selected per-frame or batch checks by load and coalesced work notifications | Separate upload/download: **135.01 / 138.05 Mbps**. Simultaneous upload/download: **72.50 / 102.40 Mbps**, echo P99 **9.93 ms** |

[Illustrated driver timeline (Chinese)](assets/bcm43224-evolution.svg)

## How the driver improves throughput, latency and CPU cost

### Throughput · Send more data each time the radio wins the channel

Clients discover an access point from the **beacons** it broadcasts. Fixing the firmware initialization table and beacon type made 5 GHz usable. Moving to 40 MHz raised the negotiated link rate, but the first file transfer still spent much of its time outside payload transmission.

**A-MPDU** groups frames for one client into a single transmission, sharing channel contention and preamble overhead. The receiver returns a **Block ACK** bitmap showing which sequence numbers arrived. The driver retries the missing frames. With several clients it rotates through bounded batches so another device gets a turn.

### Latency · Process a lone packet immediately and share checks when work is queued

At low load, the driver checks each frame as it arrives. With a busy uplink it can share work such as reading the clock across frames already in a batch, then notify the receive and transmit tasks in their original order. The first packet never waits for a batch-fill timer.

When downloads do not dominate, RC1.2.8 enters batch mode at 8 Mbps total traffic and returns to per-frame checks below 4 Mbps. This gap, called **hysteresis**, avoids repeated switching near a threshold. At 80 Mbps download and more than twice the upload rate, it returns to per-frame checks because fixed batching reduced download throughput.

Across 168 load changes in 120 seconds, adaptive checks reduced echo P99 from **28.74 to 14.47 ms**. The slowest echo rose from 52.28 to 123.14 ms. Under continuous bidirectional load, P99 was 9.96 ms with per-frame checks and 9.93 ms with adaptive checks.

### CPU cost · Split encryption work and avoid repeated scheduling checks

For the enrolled PC's **CCMP-128 unicast** traffic, the radio decrypts uploads. On download the radio encrypts individual frames. Frames destined for an aggregate are encrypted on the host using **SSSE3 vector instructions**, preserving transmit batches of up to 32 frames. Linux's `mac80211` manages packet numbers and replay checks. In the RC1.2.2 on/off comparison, this split cut wireless CPU time per GB by **36.0% on saturated upload** and **30.2% on saturated download**.

The hardware identifies a key by its physical slot. A frame decrypted with an old key can still be in the receive queue after that slot has been wiped. The driver waits for old transmissions to settle and for the receive queue to pass those frames before reusing the slot. Hardware decryption remained active on each of 55 successive reconnects.

RC1.2.8 skips transmit-ring scans for idle clients and reuses a scheduling permission already checked under the same lock. Submission and reclamation still validate each frame. With hybrid encryption active in both modes, sampled lock-wait time fell from **13.02 to 8.89 seconds/GB**. Over six equally timed workloads, adaptive checking reduced wireless CPU time from **50.72 to 44.73 seconds/GB (11.8%)**.

## Build RC1.2.8

The target is the BCM43224 on Debian amd64 kernel `6.12.115+deb13.1-amd64`. On Linux with matching headers and build tools, run from the repository root:

```sh
make -C /lib/modules/6.12.115+deb13.1-amd64/build M="$PWD/driver/brcmsmac" CONFIG_BRCMSMAC=m modules
```

The output is `driver/brcmsmac/brcmsmac.ko`. At runtime the driver requests the corrected 666.2 firmware pair under `brcm/gateway666/` in the firmware directory. [Firmware filenames and SHA-256 digests](firmware.sha256) identify the tested pair. This source snapshot does not bundle the firmware.

The measurements above used a build enrolled for the test PC. In the public source the six address bytes in `memcpy(wlc->cc.addr, ...)` in [main.c](driver/brcmsmac/main.c) are zero, leaving hybrid acceleration disabled for all peers by default. To reproduce the enrolled code path, substitute the six bytes of your own test client's address locally and rebuild. The [tested module parameters](module-options.txt) describe the original daily configuration.

The [six-workload dataset](benchmarks/rc1.2.8.csv) reports client upload/download, local echo round-trip latency and sampled wireless kernel CPU time per decimal GB of delivered payload across both directions.

Each source file retains its upstream copyright and license notices. The module declares GPL and the SSSE3 implementation is marked GPL-2.0-or-later. [GPLv2 license text](COPYING)
