# halos-qcom-jpeg

The JPEG encoder and the JPEG scaler DMA of the Qualcomm camera subsystem,
revision 780: `qcom,cam_jpeg_enc_780` and `qcom,cam_jpeg_dma_780` of SM8850.
Model-only: no silicon has run this code.

## Scope

- Reset, start, completion, error and stop of both blocks, with the drain
  reset that the scaler DMA needs after each pass.
- Ownership of the source and target buffers during a pass, with the
  fences and cache maintenance around it.
- Register programs supplied by the caller, checked against the window and
  the registers of the driver. They load from the CPU or become a command
  list for [CDM](../qcom-cdm).

The programs hold image format, quantization and Huffman tables, scaler
phases and buffer addresses. In Linux they come finished from a proprietary
user space library and no open source describes the registers. This crate
passes them through and knows only the registers the kernel itself uses.

## Linux files covered

| Linux | Here |
| --- | --- |
| `cam_jpeg_enc_780_hw_info_ver_4_2_0.h`, `cam_jpeg_dma_780_hw_info_ver_4_2_0.h` | `regs`, `wire` |
| `jpeg_enc_core.c`, `jpeg_dma_core.c` | `ctrl` |
| `cam_jpeg_hw_mgr.c`: `cam_jpeg_process_next_hw_update()`, `cam_jpeg_insert_cdm_change_base()` | `Program`, `Controller::prepare` |

The 680 encoder has the same registers and values apart from the signature
unit of the camera NoC, which is a test feature and left out here.

## Layout and ownership

`Controller<M, D>` owns the mapping and, between `launch` and the end of the
pass, a `Buffers<D>`. An error leaves the buffers inside until `abort`
proves that the block stopped. `IrqHandle` samples and acknowledges.

## Integrating

1. Vote bandwidth through CPAS, power the camera domain, set the JPEG
   clock.
2. For each pass call `prepare`, then `load` the program, or submit
   `Program::commands` with the block's `reg-cam-base` to CDM and wait for
   the ticket. Linux starts the block without that wait.
3. `launch` with the buffers whose addresses the program holds. More planes
   than one source and one target, such as separate chroma, belong into the
   same buffer. The driver cannot check addresses inside a program: put an
   IOMMU domain around the block.
4. Deliver interrupts to `on_irq` and take the result with `finish`, or use
   `wait`. For two planes repeat from step 2 with the same buffers.
5. After an error or timeout call `abort`, then start over.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Rows and programs | T3 | Three Kani harnesses and one property: distinct status bits, reserved registers, command list size and contents |
| Passes | T2 | Five scenarios on both blocks: size report, two planes, error status, hung pass, dead stop and reset, cancelled reset and abort |
| Integration | T2 | Two tests: fence and sync audits with removal across 41 encoder and 43 DMA accesses, `Send` |

On x86-64 debug the `prepare`, `wait` and `abort` futures take 456, 248 and 456 B.
`qcom_jpeg_wasm_demo` runs one pass on each block. The Criterion target
encodes a program. No timings.

## Known gaps

- Everything behind the program registers, and with it the layout of the
  stream that the encoder writes.
- The bus error bit of the encoder is defined but unused in Linux. It stays
  visible in `Irq` and has no effect.
- The thumbnail size limit and request queue of `cam_jpeg_hw_mgr.c` are
  policy of the caller.
- Signature capture (MISR) and event injection are test features.
