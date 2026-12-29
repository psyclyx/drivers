# halos-qcom-cci

A Qualcomm camera control interface driver with two I²C masters and two
command queues per master. It runs without allocation, unsafe code or
kernel services. Its only normal dependencies are `halos-hw` and
`halos-i2c`.

## Scope

* Detect the CCI 1.2.9 short FIFO variant and the newer integrated
  sequencer through major revision 2. CCI 1.10.0 (`Revision::V1_10_0`)
  has a 1024-word priority queue and reads up to 35840 bytes. Reset the
  shared controller, set independent bus timings, mask and acknowledge
  both IRQ banks.
* Send an I²C write or read, including a register-address write followed
  by a repeated START. Continue long writes without a STOP. Drain long
  reads over successive FIFO threshold interrupts.
* Batch writes with per-write hardware delays. Optionally wait for a
  frame line using the CSID timer. A pending batch reserves its selected
  CID across the two masters.
* Submit on both masters, distribute a shared interrupt and service
  each independently. HALT and reset one failed master without losing
  the other master's pending status.

## Linux files covered

| Linux | Driver |
| --- | --- |
| `drivers/i2c/busses/i2c-qcom-cci.c` | Timings at 19.2 and 37.5 MHz, queues, reset and IRQ masks |
| `techpack/camera/drivers/cam_sensor_module/cam_cci/cam_cci_hwreg.h` and `cam_cci_dev.h` | Register layout, command numbers, version and size limits |
| `cam_cci_soc.c` | Master setup, global reset, FIFO threshold |
| `cam_cci_core.c` | Combined read, write continuation, queue reports, waits and flush |
| `cam_cci_dev.c` | Dual-bank interrupt handling and threshold rearming |

The OnePlus 15 (SM8850) `camera-kernel` copy of `cam_cci` was compared
with the SM4350 one. The registers and masks this crate uses, the reset
values and the command words are the same. New are the 1.10.0 queue size
and the queue threshold interrupts for streamed writes. The bus timings in
the phone's device tree equal `Timing::linux` at 37.5 MHz.

## Layout and ownership

`Controller<M>` owns the mapping, timings and per-master progress.
`wire` encodes timing, packet, delay and capacity calculations. The
synchronous path copies commands to hardware, so the input bytes can
be released after `submit` returns. Supply the same complete read buffer
to `service` or `poll` until completion. The controller uses no DMA.

An `IrqHandle` owns a clone of the mapping. Dispatch every acknowledged
snapshot once to `on_irq`. Its two-bit result identifies the masters to
service. Serialize threshold masking and rearming, and keep the IRQ
consumer quiescent during polled waits, reset and shutdown. The
`Port` adapter takes an exclusive mutable borrow of the controller for
the generic `i2c::I2c` path.

## Integrating

1. Enable the domain, clock source, interconnect and pads. Supply their
   actual clock rate and an `Option<Timing>` per master to `Config::new`.
   `Timing::linux` returns characterised standard and fast timings at
   both source rates, and fast-plus at 37.5 MHz. The caller chooses
   whether targets may stretch SCL and can provide its own counts.
   `Timing::linux` allows stretching. The OnePlus 15 device tree turns it
   off for standard, fast and fast-plus, so set `stretch` to false there.
2. Call `Controller::new` then `start`. Use `port(Master::M0)` or
   `port(Master::M1)` with an I²C client. The adapter validates the entire
   message list, including explicit STOP boundaries, before loading RAM.
3. For frame-timed work, supply the external CSID, CID and line to
   `Operation::Batch`. The caller owns the timing signal and routing.
   Use `submit` then `wait`, or the IRQ path above. The same operation
   is available through `i2c::batch::Sequencer` on `Port`. Call
   `check_batch` to preflight the complete sequence, then `batch` to
   arm one hardware list and wait for its report. Supply `Some(SyncPoint)`
   for the timer queue or `None` for immediate execution. Configure a
   watchdog long enough for the line and requested hardware delays.
   WAIT_SYNC encodes the line. In the model use `CciModel::line` for
   a shared timer and `line_for` for an externally routed edge.
4. Recover cancelled transfers and failed synchronous submissions with
   `recover`. No write is replayed by software. Hardware NACK retry count
   is configurable from zero through three. Call `stop` before removing
   the clock or mapping.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Wire arithmetic | T3 | Five properties plus five Kani harnesses for packet lanes, FIFO counts, status masks, timing fields and device delay rounding |
| Controller and adapter | T2 | Seventeen scenarios over `halos-qcom-cci-model` and `halos-i2c-model`, including concurrent masters, 20 KiB reads, NACK, corrupt counts, dropped commands, timer conflicts, sequencer cancellation, halt and reset timeouts |
| Audit and ownership | T2 | Three tests covering fence and sync audits, removal at every one of 401 accesses, and `Send` control futures |

On x86-64 debug with `ZeroMmio` and `NopHal`, `start` uses 456 B,
`I2c::transfer` 696 B, `Sequencer::batch` 672 B and `stop` 528 B. The WASI example
`qcom_cci_wasm_demo` exercises both masters and a frame event. The
Criterion target measures packet packing and queue sizing. No benchmark
numbers are available.

## Known gaps

Only seven-bit targets, fixed read lengths and zero to three prefix bytes
are supported. More complex combined transactions require explicit STOP
boundaries. Each write batch fits one hardware queue, with room for the
continuation watermark and the report. Split longer register programs
at legal transaction boundaries. The SM8850 driver can also stream a write
longer than the queue, refilled from the queue threshold interrupt
(`cam_cci_data_queue_burst`). This crate returns `Invalid::Full` instead.
The read FIFO depth of 1.10.0 is not published, so its level is bounded
only by the words still expected. The device tree does not name the CCI
revision of the OnePlus 15, which `start` reads from the hardware.
GPIO event commands, ten-bit addressing and secure control are outside
scope. The model checks packet handling and target bus events. There is no
physical timing or trace-equivalence claim.
