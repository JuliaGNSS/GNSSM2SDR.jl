"""
    GNSSM2SDR

The LiteX-M2SDR as a hardware correlator for GNSSReceiver.jl.

The FPGA — the TDM correlator gateware of
[gnss-m2sdr](https://github.com/JuliaGNSS/gnss-m2sdr) — downconverts and
correlates every channel; the tracking loops are closed by a separate,
allocation-free process (`gnss_loop`, built from the `M2SDRLoop` sub-package
with `juliac --trim=safe`); acquisition, decoding and PVT run in the receiver
process off the raw sample stream. This package is the receiver's side of the
board: the tagged raw stream, its sample index offset, and the command that
starts the loop process.

```julia
using GNSSM2SDR, GNSSReceiver, GNSSSignals, Unitful
csr = "build/gnss_tdm_m2_x1_ch24_code4096/csr.csv"
raw = start_raw_stream(; csr, chunk = 4000, rf_input = 2)
loop = HardwareLoop(
    "/dev/shm/gnss-loop-m2sdr0";
    spawn = gnss_loop_command(; csr, rf_input = 2),
)
data = receive(
    loop,
    raw.channel,
    GPSL1CA(),
    4e6u"Hz";
    sample_index_offset = () -> sample_index_offset(raw),
)
```
"""
module GNSSM2SDR

using GNSSSignals
using SignalChannels: SignalChannel, BufferPool, next_buffer!
using Unitful
using Unitful: Hz

# The device layer and the loop driver live in the trimmable loop package.
using M2SDRLoop
using M2SDRLoop: LiteXCSR, TDMRegs, LitePCIeTDM, reg_read, reg_write

# What a receiver writes unqualified. `RawStream`, `enable_tagging!` and
# `default_loop_executable` are documented API, written qualified.
export start_raw_stream, sample_index_offset, gnss_loop_command

include("raw_stream.jl")
include("loop_command.jl")

end # module GNSSM2SDR
