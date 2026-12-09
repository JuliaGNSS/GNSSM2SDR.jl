# Glossary

The terms of this package's own. The loop terms (integration, NCO command, NCO
update span, noise reference, accumulated carrier phase) are HardwareLoopCore's,
whose [glossary](https://JuliaGNSS.github.io/HardwareLoopCore.jl/dev/glossary/)
defines them, and the wire's are HardwareLoopProtocol's
([glossary](https://JuliaGNSS.github.io/HardwareLoopProtocol.jl/dev/glossary/)).

## The board

- **Gateware**: the FPGA design of
  [gnss-m2sdr](https://github.com/JuliaGNSS/gnss-m2sdr), the TDM correlator next
  to the RX datapath. Its *interface revision* (`gnss_id`) says what it can
  replicate; revision 2 adds the sub-chip replica.
- **TDM correlator**: one pipelined correlator datapath, time-multiplexed over the
  gateware's *hardware channels*.
- **RF input**: the board's receive port a channel correlates, `1` for RX1 and `2`
  for RX2, as HardwareLoopProtocol's `BandEntry` names it. An *antenna* is an
  element of an antenna array, which this receiver does not use.
- **CSR**: a control and status register of the gateware, reached through
  `/dev/m2sdr0` at the addresses the gateware's `csr.csv` gives.

## Samples

- **Sample index**: a position on the gateware's sample counter, which counts
  every RX sample since the engine was reset.
- **Raw stream**: the RX samples off DMA0, as [`start_raw_stream`](@ref) delivers
  them to the receiver.
- **Tag**: the gateware writes each RX word's sample index into the unused top
  bits of its 12-bit samples, so the raw stream knows which device sample each
  host sample is.
- **Sample index offset**: the device sample index of the raw stream's host
  sample 0 ([`sample_index_offset`](@ref)). Host sample `k` is device sample
  `sample_index_offset + k`; a lost buffer is filled with zeros to keep it so.

## Records

- **Record**: one 64-byte block off DMA1 ([`M2SDRLoop.TDMRecord`](@ref)): a
  *dump*, an *epoch strobe* or *padding*.
- **Dump**: one hardware channel's correlator outputs, integrated over one
  primary code period or part of one, with the sample index and code phase it
  ends at. The driver hands it to HardwareLoopCore as a record.
- **Epoch strobe, strobe period**: a record the gateware writes every
  `strobe_period_samples` samples, carrying the sample counter, and that sends a
  partly filled DMA buffer to the host. The driver hands it to HardwareLoopCore as
  a timebase strobe.
- **Flush**: the gateware pads and sends a partly filled DMA buffer after
  `flush_us`.

## Arming a channel

- **Arm lead**: how far ahead of the sample counter the driver schedules an arm
  (`arm_lead_samples`), so its CSR writes land before the gateware reaches it.
- **Start sample**: the sample the gateware starts the channel at. The driver
  confirms the start from the gateware's *pending* and *missed* bitmaps and
  reschedules a missed one.
- **Assignment, assignment id**: one arm of a hardware channel, and the 16-bit id
  the driver gives it. A dump that carries another id than the channel's current
  one is *stale* and dropped.
- **Code memory, slot**: the gateware's code RAM, cut into fixed-size slots, one
  PRN's code each; the driver caches them by signal and PRN.
- **Replica history, history offset**: the last 32 replica samples, which every
  correlator reads from. An arm's correlator sample offsets become *history
  offsets*, the entry each correlator reads
  ([`M2SDRLoop.correlator_layout`](@ref)); their spread is the *correlator span*
  (31 samples).
- **Lead, warm-up**: the code NCO runs `lead` samples ahead of the prompt; the
  first `warmup` samples fill the replica history before the first dump. The
  *assignment start*, `start + warmup`, is where HardwareLoopCore takes the
  replica's carrier phase to be zero.

## Replica and scaling

- **NCO word**: the 32-bit phase increment per sample of the carrier or the code
  NCO. An NCO command becomes one carrier and one code NCO word.
- **Carrier table, carrier gain**: the gateware's ±127 cosine and sine table, and
  the gain it gives a correlator output ([`M2SDRLoop.CARRIER_GAIN`](@ref), ≈ 127.16).
- **Sub-chip replica**: the replica's chips cut into sub-chips of up to two
  amplitudes, as
  GNSSSignals' Int8 code table has them: BPSK, BOC(1,1) and CBOC
  ([`M2SDRLoop.SubchipReplica`](@ref)).
- **Output scale**: what the driver multiplies a dump's correlator outputs by to
  put them on the software correlator's scale
  ([`M2SDRLoop.OUTPUT_SCALE`](@ref)).

## Names

- **Units**: as across JuliaGNSS, what the receiver process calls takes Unitful
  quantities under plain names ([`gnss_loop_command`](@ref)'s
  `sampling_frequency = 4e6u"Hz"`, `report_interval = 10u"s"`), as GNSSReceiver's
  `receive` does. The loop process and the shared-memory wire, which `--trim`
  keeps to plain numbers, take `Float64` with the unit at the end of the name
  (`_hz`, `_s`, `_us`, `_samples`, `_bytes`), as HardwareLoopCore and
  HardwareLoopProtocol do: [`M2SDRLoop.TDMDriver`](@ref)'s
  `sampling_frequency_hz`. A sample index or a count carries no unit.
  `dma_buffer_size` keeps the kernel module's name.
- **Frequencies**: spelled out in keywords and fields (`sampling_frequency`),
  `sampling_freq` in positional arguments and locals, as GNSSSignals does.
