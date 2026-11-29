# Starting the loop process.

"""
    default_loop_executable() -> String

Where `M2SDRLoop/build.sh` puts the trimmed `gnss_loop`.
"""
default_loop_executable() = joinpath(pkgdir(M2SDRLoop), "build", "gnss_loop")

"""
    gnss_loop_command(; csr, sampling_frequency = 4e6Hz, rf_input = 1,
                      segment = "/dev/shm/gnss-loop-m2sdr0",
                      executable = default_loop_executable(), fifo = 50, core = nothing,
                      num_channels = nothing, signals = "GPSL1CA", report_interval = 10u"s",
                      log = nothing, extra = String[])

The `Cmd` that starts the loop process on the board whose gateware's `csr.csv`
is `csr`, for the `spawn` of GNSSReceiver's `HardwareLoop`. The receiver must
sample at the same `sampling_frequency`, which is a Unitful frequency as in
`receive`. `rf_input` is the RF input of the band (1 = RX1, 2 = RX2);
`num_channels` how many hardware channels to drive (`nothing`: all); `fifo` the
`SCHED_FIFO` priority (`nothing` for the default scheduler; it needs
`CAP_SYS_NICE`, which `build.sh` grants the binary); `core` pins the loop thread.

`signals` are the replicas the receiver tracks: `"GPSL1CA"`,
`"GPSL1CA,GalileoE1B"` (E1B's BOC(1,1) component) or `"GPSL1CA,GalileoE1B_CBOC"`
(the full CBOC, at a `sampling_frequency` of 12.276 MHz or more).

The loop prints a status report every `report_interval` (a Unitful time; zero
for none); with `log`, they go to that file.
"""
function gnss_loop_command(;
    csr::AbstractString,
    sampling_frequency::Unitful.Frequency = 4e6Hz,
    rf_input::Integer = 1,
    segment::AbstractString = "/dev/shm/gnss-loop-m2sdr0",
    executable::AbstractString = default_loop_executable(),
    fifo::Union{Nothing,Integer} = 50,
    core::Union{Nothing,Integer} = nothing,
    num_channels::Union{Nothing,Integer} = nothing,
    signals::AbstractString = "GPSL1CA",
    report_interval::Unitful.Time = 10u"s",
    log::Union{Nothing,AbstractString} = nothing,
    extra::Vector{String} = String[],
)
    args = String[
        "--csr=$csr",
        "--sampling-frequency=$(Float64(ustrip(Hz, sampling_frequency)))",
        "--rf-input=$rf_input",
        "--segment=$segment",
        "--signals=$signals",
        "--report-interval=$(Float64(ustrip(u"s", report_interval)))",
    ]
    isnothing(fifo) || push!(args, "--fifo=$fifo")
    isnothing(core) || push!(args, "--core=$core")
    isnothing(num_channels) || push!(args, "--num-channels=$num_channels")
    append!(args, extra)
    cmd = Cmd([String(executable); args])
    isnothing(log) ? cmd : pipeline(cmd; stdout = log, stderr = log)
end
