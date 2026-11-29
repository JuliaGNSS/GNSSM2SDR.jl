# API

## GNSSM2SDR: the receiver's side

```@docs
GNSSM2SDR
start_raw_stream
sample_index_offset
gnss_loop_command
GNSSM2SDR.RawStream
GNSSM2SDR.enable_tagging!
GNSSM2SDR.default_loop_executable
```

## M2SDRLoop: the loop process

```@docs
M2SDRLoop
loop_main
```

### Driver

```@docs
TDMDriver
start_device!
stop_device!
```

### Reaching the gateware

```@docs
LitePCIeTDM
LiteXCSR
TDMEmulator
feed!
M2SDRLoop.TDMIO
M2SDRLoop.TDMRegs
M2SDRLoop.reg_read
M2SDRLoop.reg_write
M2SDRLoop.DMAWriterStream
```

### Replica

```@docs
M2SDRLoop.subchip_replica
M2SDRLoop.SubchipReplica
M2SDRLoop.OUTPUT_SCALE
M2SDRLoop.CARRIER_GAIN
```

### Record format

```@docs
M2SDRLoop.TDMRecord
M2SDRLoop.decode_record
M2SDRLoop.TDMCapabilities
M2SDRLoop.decode_capabilities
M2SDRLoop.correlator_layout
```
