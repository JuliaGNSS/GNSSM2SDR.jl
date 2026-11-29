# The loop process

`gnss_loop` reads the correlator records, closes the carrier and code loops and
writes the NCO words back. It is built from the `M2SDRLoop` package with
`juliac --trim=safe` (see [Setting up a board](setup.md)). Its entry point is
[`loop_main`](@ref).

## Command line

```
gnss_loop --csr=CSR_CSV [options]
```

| option | meaning | default |
|---|---|---|
| `--csr=PATH` | the gateware's `csr.csv` (required) | |
| `--sampling-frequency=HZ` | sampling frequency | `4e6` |
| `--num-channels=N` | hardware channels to drive | all the gateware has |
| `--rf-input=K` | RF input of the band (1 = RX1, 2 = RX2). The noise reference correlates on it; satellites use the input the receiver arms them on | `1` |
| `--nco-update-interval=SAMPLES` | how often the loops commit NCO commands | sampling frequency / 1000 |
| `--strobe-period=SAMPLES` | epoch-strobe period | sampling frequency / 4000 |
| `--flush-us=US` | pad a partly filled DMA buffer after this long | `100` |
| `--arm-lead=SAMPLES` | how far ahead of the sample counter an arm starts | sampling frequency / 500 |
| `--segment=PATH` | shared-memory segment | `/dev/shm/gnss-loop-m2sdr0` |
| `--csr-device=PATH` | litepcie CSR device | `/dev/m2sdr0` |
| `--dma-device=PATH` | DMA1 record device | `/dev/m2sdr1` |
| `--dma-buffer-size=B` | DMA1 buffer size of the kernel module | `512` |
| `--signals=LIST` | `GPSL1CA`, `GPSL1CA,GalileoE1B` (BOC(1,1)) or `GPSL1CA,GalileoE1B_CBOC` (needs `--sampling-frequency` ≥ 12.276 MHz) | `GPSL1CA` |
| `--core=K` | pin the loop thread to CPU core K | |
| `--fifo=PRIO` | run under `SCHED_FIFO` at PRIO (needs `CAP_SYS_NICE`) | |
| `--seconds=S` | stop after S seconds | run until shut down |
| `--report-interval=S` | print a status block every S seconds (0 turns it off) | `10` |
| `--wait-ms=MS` | longest wait for records per pass | `1` |

`gnss_loop --help` prints this list. [`gnss_loop_command`](@ref) builds the
same command from Julia keywords.

## Latency

A record waits in the gateware until an epoch strobe or a full DMA buffer sends
it, and a partly filled buffer is flushed after `--flush-us`. The strobe period
and the flush time therefore bound how long a record takes to reach the loop.

`--fifo` keeps the loop's latency below a millisecond when the host is busy.
On a Jetson Orin, `SCHED_FIFO` is what removed the scheduling tail under load;
pinning to a core alone did not. `build.sh` grants the binary `CAP_SYS_NICE`
so that this works without root.

## Status report

Every `--report-interval` seconds, and once more when it stops, the loop prints a status
block. Each value is printed on the line after its label. The counters include:

| label | meaning |
|---|---|
| `sample_count` | the gateware's sample counter |
| `sample_overflows`, `record_drops` | samples and records the gateware lost |
| `nco_updates_closed`, `records_seen`, `strobes_seen` | progress |
| `stale_records` | dumps the driver dropped because their assignment id is not the channel's current one |
| `core_stale_records` | records the loop core dropped because they belong to no armed channel or predate its start |
| `nco_commands_written`, `nco_commands_late` | NCO commands written to the gateware as carrier and code NCO words, and NCO commands that took effect after the sample they were due at |
| `arms`, `arm_retries`, `arm_failures`, `code_loads` | channel starts and code-memory loads |
| `lost_record_gaps` | gaps in a channel's dumps from lost records |
| `dropped_records` | records the loop core had no room to queue |
| `events_published`, `commands_handled` | traffic on the shared-memory segment |
| `max_pass_us`, `max_record_age_us` | the longest service pass and the oldest record integrated since the last report |
| `record_age_below_us` / `record_age_count` | a histogram of record ages |
| `allocated_bytes`, `gc_pauses` | should both stay 0 |

## What the driver does

[`TDMDriver`](@ref) is the loop core's view of the gateware:

- **Arming a channel.** The driver loads the PRN's code into a code-memory
  slot. Slots are cached by signal and PRN, and the least recently used slot is
  replaced first. It carries the handover's code phase forward to a start
  sample `arm_lead_samples` ahead of the sample counter and stages the whole
  assignment. The gateware starts the channel at exactly that sample. The
  driver confirms the start from the gateware's pending and missed bitmaps. If
  the start sample passed before the arm landed, it reschedules the start, up
  to three times.
- **Writing an NCO command.** The core's carrier and code Dopplers become a
  carrier and a code NCO word: three CSR writes, applied from the channel's
  next sample. An unchanged word is not written.
- **Reading records.** The driver reads dumps, epoch strobes and padding off
  DMA1. It drops a dump whose assignment id is not the channel's current one.
- **Scaling the dumps.** HardwareLoopCore takes correlator outputs on the
  software correlator's scale: the sums a unit carrier and a replica of the
  signal's code amplitude would give. The gateware's sums carry its carrier
  table's gain (≈ 127.16 for the rounded ±127 table) and its replica's RMS. The
  replica is GNSSSignals' own table, whose RMS is the signal's code amplitude,
  so the driver divides every dump by the carrier table's gain, and the
  receiver declares no amplitudes.
- **Correlator span.** Every correlator reads the 32-sample replica history, so the
  driver reports a correlator span of 31 samples. HardwareLoopCore places a
  noise reference's correlators within it: TrackingLoops' 1.5 chips where they
  fit, ±15 samples above that (1.25 chips at 12.276 MHz, for E1B's CBOC).

Nothing on the per-record or per-word path allocates.

[`start_device!`](@ref) resets the engine and starts the records.
[`stop_device!`](@ref) stops the records. The channels keep correlating until
the next `start_device!`, and the sample-tag bit that the raw stream relies on
is left alone.
