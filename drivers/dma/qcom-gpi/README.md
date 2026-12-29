# halos-qcom-gpi

## Scope

Controls one Qualcomm GPI instance and its TX, RX and event rings.
Implements the paired serial DMA interface in `dma::gpi` for I²C, SPI
and UART commands. Register and descriptor formats follow
[msm_gpi_mmio.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/dma/qcom/msm_gpi_mmio.h)
and [msm_gpi.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/include/linux/msm_gpi.h).
Context setup and lifecycle follow
[gpi.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/dma/qcom/gpi.c).
The transfer paths use
[i2c-msm-geni.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/i2c/busses/i2c-msm-geni.c),
[spi-msm-geni.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/spi/spi-msm-geni.c) and
[upstream gpi.c](https://github.com/torvalds/linux/blob/master/drivers/dma/qcom/gpi.c).

## Integration

The caller provides a free, powered execution environment and selects a
serial engine, protocol and DMA mappings. Map the window returned by
`regs::instance(ee_offset, index, mapping_length)`. Supply each ring as
a separate coherent buffer aligned to its byte length, a power of two
from 64 bytes through 32 KiB. Each descriptor occupies 16 bytes. A
typical event queue has four times the transfer ring capacity.

Start, then submit one operation at a time. A receive descriptor is
published before the GO descriptor it is linked to. Maintain payload
cache coherency through both completions. Use explicit lock and unlock
requests to bracket transactions on shared sequencers. For IRQ service,
construct the snapshot with `IrqHandle::take_irq` and pass it to `on_irq`
on the same controller. Poll to completion. Retire the handler before
issuing channel commands. Recreate it after a retained pause or fresh
allocation. Queued records from an earlier run return `Invalid::Stale`
without latching their fault.

Start verifies the interrupt masks, context format, ring geometry and
engine pairing before transfer start. A command cancelled while waiting
can complete inside `stop`. The command IRQ carries no opcode, so each
control acknowledgement must drain before the next command can use
that channel. Keep buffers mapped until stop
succeeds. Permanent command loss requires a platform reset.

## Verification

| [T1 properties](tests/fields.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Buffer and event ring geometry | Paired DMA completions and faults | Descriptor and interface bounds |

Twenty tests cover raw records, a chained write, paired DMA above 4 GiB, both event
orders, ring wrap, late interrupts, corrupt cursors, status faults,
shared I²C repeated START, SPI echo, UART flow control and removal over
209 accesses. Four Kani harnesses cover cursor and instance bounds, SPI
word counts and buffer encoding. The WASI demo exchanges five messages
through four-slot transfer rings. Criterion builds submission packing
and event decoding. On a debug x86-64 build with zero MMIO the Send
futures measure 408 bytes for start, 456 for stop, 384 each for pause
and resume, 336 for execute and 328 for UART control.

## SM8850

The OnePlus 15's four instances (`qcom,gpi-dma@800000`, `@a00000`,
`@1900000` and `@1a00000`) keep their registers. New is `Tx::Split`, for
engines marked `qcom,split-tx-dma-tre`: up to three chained transmit
descriptors, of which only the last ends the transfer (`setup_tx_tre` in
`i2c-msm-geni.c`). The vendor never reads the byte count of a transmit
event, and whether a chain's event counts its last part or all of it is
not documented. So a chain that ends without an error counts as sent in
full. In the vendor tree's
`msm_gpi_mmio.h` the registers this driver uses keep their offsets.
`GPI_GPII_n_CH_K_SCRATCH_0` gained an `init_config` bit, which
`gpi_of_dma_xlate` in `msm_gpi.c` sets for the Q2SPI protocol only. The
I²C, SPI and UART contexts are the same words as before. This rests on
reading the source. Nothing ran on the phone.

## Known gaps

Q2SPI, I3C and QSPI descriptors are not implemented.
The interface permits one outstanding transaction per channel pair.
Each direction uses one contiguous buffer. Transmit also takes an
immediate payload, alone or after a buffer. Firmware boot, execution environment allocation, clock votes
and board resources remain the caller's responsibility. Testing uses
simulated devices.
