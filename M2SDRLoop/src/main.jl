# ─────────────────────────────────────────────────────────────────────────────
# The `gnss_loop` executable: parse the command line, open the board, create
# the shared-memory segment, build the loop core and run it until a shutdown
# command (or the requested duration) ends it. Everything printed goes through
# `report`, one value per line, because that is what `--trim=safe` can prove
# resolvable.
# ─────────────────────────────────────────────────────────────────────────────

const USAGE = """
usage: gnss_loop --csr=CSR_CSV [options]
  --csr=PATH            the gateware's csr.csv (required)
  --sampling-frequency=HZ
                        sampling frequency (default 4e6)
  --num-channels=N      hardware channels to drive (default: all the gateware has)
  --rf-input=K          RF input of the band (1 = RX1, 2 = RX2; default 1); the noise
                        reference correlates on it, satellites on what the receiver arms
  --nco-update-interval=SAMPLES
                        how often the loops commit NCO commands
                        (default: sampling frequency / 1000, 1 ms)
  --strobe-period=SAMPLES
                        epoch-strobe period (default: sampling frequency / 4000, 250 µs)
  --flush-us=US         pad a part-filled DMA buffer after this long (default 100)
  --arm-lead=SAMPLES    how far ahead of now an arm starts
                        (default: sampling frequency / 500, 2 ms)
  --segment=PATH        shared-memory segment (default /dev/shm/gnss-loop-m2sdr0)
  --csr-device=PATH     litepcie CSR device (default /dev/m2sdr0)
  --dma-device=PATH     DMA1 record device (default /dev/m2sdr1)
  --dma-buffer-size=B   DMA1 buffer size the kernel module uses (default 512)
  --signals=LIST        GPSL1CA (default), GPSL1CA,GalileoE1B (E1B's BOC(1,1) component,
                        GNSSSignals' GalileoE1B()) or GPSL1CA,GalileoE1B_CBOC (the full
                        CBOC, GalileoE1B(CBOC), which needs 12.276 MHz or more)
  --core=K              pin the loop to CPU core K
  --fifo=PRIO           run under SCHED_FIFO at PRIO (needs CAP_SYS_NICE)
  --seconds=S           stop after S seconds (default: run until shut down)
  --report-interval=S   print a status block every S seconds (default 10, 0 off)
  --wait-ms=MS          longest wait for records per pass (default 1)
"""

report(label::String, value) =
    (Core.println(Core.stdout, label); Core.println(Core.stdout, value))
report(label::String) = Core.println(Core.stdout, label)

# `--key=value` pairs into a dictionary; anything else is an error.
function parse_options(args::Vector{String})
    opts = Dict{String,String}()
    for arg in args
        startswith(arg, "--") || return nothing
        body = arg[3:end]
        eq = findfirst('=', body)
        if isnothing(eq)
            opts[body] = ""
        else
            opts[body[1:(eq-1)]] = body[(eq+1):end]
        end
    end
    opts
end

option(opts, key::String, default::String) = get(opts, key, default)
option_float(opts, key::String, default::Float64) =
    haskey(opts, key) ? parse(Float64, opts[key]) : default
option_int(opts, key::String, default::Int) =
    haskey(opts, key) ? parse(Int, opts[key]) : default

# Pin the calling thread to one core: every other thread of the process keeps
# its mask, so a `taskset` at launch time reserves the core for this one.
function pin_thread!(core::Integer)
    mask = zeros(UInt8, 128)
    0 <= core < 8 * length(mask) || return false
    mask[core÷8+1] = UInt8(1) << (core % 8)
    rc = ccall(:sched_setaffinity, Cint, (Cint, Csize_t, Ptr{UInt8}), 0, length(mask), mask)
    rc == 0
end

# `SCHED_FIFO` for the calling thread; `struct sched_param` is one `int`.
function set_fifo!(priority::Integer)
    param = Ref{Cint}(Cint(priority))
    rc = ccall(:sched_setscheduler, Cint, (Cint, Cint, Ptr{Cint}), 0, 1, param)
    rc == 0
end

# One status line's worth of counters.
function report_status(core::LoopCore, driver::TDMDriver, gc_before)
    gc = Base.gc_num()
    r = driver.regs
    report("sample_count", sample_count(driver, 1))
    report("sample_overflows", reg_read(driver.io, r.sample_overflows))
    report("record_drops", reg_read(driver.io, r.record_drops))
    report("nco_updates_closed", core.nco_updates_closed)
    report("records_seen", driver.records_seen)
    report("strobes_seen", driver.strobes_seen)
    report("stale_records", driver.stale_records)
    report("nco_commands_written", driver.nco_commands_written)
    report("nco_commands_late", core.nco_commands_late)
    report("arms", driver.arms)
    report("arm_retries", driver.arm_retries)
    report("arm_failures", driver.arm_failures)
    report("code_loads", driver.code_loads)
    report("core_stale_records", core.stale_records)
    report("lost_record_gaps", core.lost_record_gaps)
    report("dropped_records", core.dropped_records)
    report("events_published", core.events_published)
    report("commands_handled", core.commands_handled)
    report("max_pass_us", div(core.max_pass_ns, 1000))
    report("max_record_age_us", core.max_record_age_us)
    for (i, edge) in enumerate(LATENCY_EDGES_US)
        report("record_age_below_us", edge)
        report("record_age_count", core.latency_hist[i])
    end
    report("record_age_overflow_count", core.latency_hist[end])
    report("allocated_bytes", Base.gc_total_bytes(gc) - Base.gc_total_bytes(gc_before))
    report("gc_pauses", Int(gc.pause - gc_before.pause))
    core.max_pass_ns = 0
    core.max_record_age_us = 0
    nothing
end

# The service loop with a deadline and periodic status, in a function of its
# own so the core's type is concrete throughout.
function run_loop!(
    core::LoopCore,
    driver::TDMDriver,
    seconds::Float64,
    report_interval_s::Float64,
    wait_ms::Int,
)
    set_loop_state!(core.segment, HardwareLoopProtocol.LOOP_STATE_RUNNING)
    loop_heartbeat!(core.segment)
    deadline = seconds > 0 ? time_ns() + round(UInt64, seconds * 1e9) : typemax(UInt64)
    next_report =
        report_interval_s > 0 ? time_ns() + round(UInt64, report_interval_s * 1e9) :
        typemax(UInt64)
    gc_before = Base.gc_num()
    while core.running && time_ns() < deadline
        service_pass!(core; wait_ms)
        if time_ns() >= next_report
            report_status(core, driver, gc_before)
            gc_before = Base.gc_num()
            next_report = time_ns() + round(UInt64, report_interval_s * 1e9)
        end
    end
    set_loop_state!(core.segment, HardwareLoopProtocol.LOOP_STATE_STOPPED)
    report_status(core, driver, gc_before)
    nothing
end

# Build the core over `driver` and `signals` and run it. A function barrier so
# the tuple type — and with it every bank the core compiles — is concrete.
function serve(
    driver::TDMDriver,
    signals::Tuple,
    segment_path::String,
    nco_update_interval::Int,
    seconds::Float64,
    report_interval_s::Float64,
    wait_ms::Int,
)
    caps = driver_capabilities(driver)
    # Room for a few seconds of events while the receiver is busy (an
    # acquisition). The signal table tells the receiver each signal's pull-in
    # range, to size its acquisition's Doppler bins by.
    segment = create_segment(
        segment_path,
        SegmentConfig(;
            channel_count = caps.num_channels,
            bands = caps.bands,
            signals = signal_table_entries(signals),
            event_capacity = 16384,
        ),
    )
    core = LoopCore(
        driver,
        signals,
        segment;
        config = LoopConfig(; nco_update_interval_samples = nco_update_interval),
    )
    report("segment", segment_path)
    report("num_channels", caps.num_channels)
    report("nco_update_interval_samples", nco_update_interval)
    run_loop!(core, driver, seconds, report_interval_s, wait_ms)
    nothing
end

# The lowest sampling rate GNSSSignals generates `signal`'s sub-chip table at.
cboc_min_sampling_frequency(signal::AbstractGNSSSignal) =
    ustrip(Hz, uconvert(Hz, get_chip_rate(signal))) * signal.lut.subchip_factor

"""
    loop_main(args) -> Cint

The `gnss_loop` entry point. See `USAGE`.
"""
function loop_main(args::Vector{String})::Cint
    opts = parse_options(args)
    if isnothing(opts) || !haskey(opts, "csr") || haskey(opts, "help")
        Core.println(Core.stderr, USAGE)
        return Cint(2)
    end
    sampling_freq = option_float(opts, "sampling-frequency", 4e6)
    nco_update_interval =
        option_int(opts, "nco-update-interval", round(Int, sampling_freq / 1000))
    strobe_period =
        option_int(opts, "strobe-period", max(1, round(Int, sampling_freq / 4000)))
    flush_us = option_float(opts, "flush-us", 100.0)
    arm_lead = option_int(opts, "arm-lead", round(Int, sampling_freq / 500))
    rf_input = option_int(opts, "rf-input", 1)
    segment_path = option(opts, "segment", "/dev/shm/gnss-loop-m2sdr0")
    csr_device = option(opts, "csr-device", "/dev/m2sdr0")
    dma_device = option(opts, "dma-device", "/dev/m2sdr1")
    dma_buffer_size = option_int(opts, "dma-buffer-size", 512)
    seconds = option_float(opts, "seconds", 0.0)
    report_interval_s = option_float(opts, "report-interval", 10.0)
    wait_ms = option_int(opts, "wait-ms", 1)
    signal_choice = option(opts, "signals", "GPSL1CA")
    if !(signal_choice in ("GPSL1CA", "GPSL1CA,GalileoE1B", "GPSL1CA,GalileoE1B_CBOC"))
        Core.println(Core.stderr, USAGE)
        return Cint(2)
    end
    # The receiver samples at the same rate and GNSSSignals generates E1B's
    # CBOC only from chip rate × sub-chips up: below that no receiver arms it,
    # and it has to track the BOC(1,1) replica.
    if signal_choice == "GPSL1CA,GalileoE1B_CBOC" &&
       sampling_freq < cboc_min_sampling_frequency(GalileoE1B(CBOC))
        Core.println(
            Core.stderr,
            "--signals=GPSL1CA,GalileoE1B_CBOC needs --sampling-frequency >= " *
            "$(cboc_min_sampling_frequency(GalileoE1B(CBOC))); use GPSL1CA,GalileoE1B",
        )
        return Cint(2)
    end

    if haskey(opts, "core")
        pin_thread!(parse(Int, opts["core"])) ||
            report("warning", "could not pin the loop thread")
    end
    if haskey(opts, "fifo")
        set_fifo!(parse(Int, opts["fifo"])) ||
            report("warning", "could not switch to SCHED_FIFO")
    end

    csr = LiteXCSR(opts["csr"]; device = csr_device)
    io = LitePCIeTDM(csr; dma_device, dma_buffer_size)
    num_channels = option_int(opts, "num-channels", 0)
    # The signal tuples a build knows, fixed at compile time; the command line
    # picks one, and each is its own code path so the core's type is concrete.
    if signal_choice == "GPSL1CA,GalileoE1B_CBOC"
        run_with(
            io,
            (GPSL1CA(), GalileoE1B(CBOC)),
            sampling_freq,
            num_channels,
            rf_input,
            arm_lead,
            strobe_period,
            flush_us,
            nco_update_interval,
            segment_path,
            seconds,
            report_interval_s,
            wait_ms,
        )
    elseif signal_choice == "GPSL1CA,GalileoE1B"
        run_with(
            io,
            (GPSL1CA(), GalileoE1B()),
            sampling_freq,
            num_channels,
            rf_input,
            arm_lead,
            strobe_period,
            flush_us,
            nco_update_interval,
            segment_path,
            seconds,
            report_interval_s,
            wait_ms,
        )
    else    # "GPSL1CA", checked above
        run_with(
            io,
            (GPSL1CA(),),
            sampling_freq,
            num_channels,
            rf_input,
            arm_lead,
            strobe_period,
            flush_us,
            nco_update_interval,
            segment_path,
            seconds,
            report_interval_s,
            wait_ms,
        )
    end
    report("stopped")
    return Cint(0)
end

function run_with(
    io::LitePCIeTDM,
    signals::Tuple,
    sampling_freq::Float64,
    num_channels::Int,
    rf_input::Int,
    arm_lead::Int,
    strobe_period::Int,
    flush_us::Float64,
    nco_update_interval::Int,
    segment_path::String,
    seconds::Float64,
    report_interval_s::Float64,
    wait_ms::Int,
)
    driver = TDMDriver(
        io,
        signals;
        sampling_frequency_hz = sampling_freq,
        num_channels,
        rf_input,
        arm_lead_samples = arm_lead,
        strobe_period_samples = strobe_period,
        flush_us,
    )
    start_device!(driver)
    report("num_channels", length(driver.channels))
    report("strobe_period_samples", strobe_period)
    report("sample_count_at_start", sample_count(driver, 1))
    try
        serve(
            driver,
            signals,
            segment_path,
            nco_update_interval,
            seconds,
            report_interval_s,
            wait_ms,
        )
    finally
        stop_device!(driver)
        close(io.csr)
    end
    nothing
end
