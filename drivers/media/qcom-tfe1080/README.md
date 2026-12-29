# halos-qcom-tfe1080

The write side of the Qualcomm multi-context front end 1080
(`qcom,mc_tfe1080`) and of the lite front end 108x
(`qcom,vfe-lite1080`), as in SM8850. Model-only.

A new crate beside `halos-qcom-tfe`: the TFE 530 there resets itself, owns
its CAMIF, its register update and its buffer-done interrupts. Here the
decoder in front owns all of these, addresses have 40 bits, and the write
masters are banked by hardware context.

## Scope and Linux files covered

Paths are in the vendor camera kernel, under
`drivers/cam_isp/isp_hw_mgr/isp_hw/vfe_hw`.

- `vfe17x/cam_tfe1080.h` and `vfe17x/cam_vfe_lite108x.h`: write masters,
  done groups, packers, violation masks and the two top blocks.
- `vfe_bus/cam_vfe_bus_ver3.c`: write master setup, sample formats, address
  words with an expanded address space, per-frame updates, last finished
  addresses, bus errors.
- `vfe_top/cam_vfe_top_ver4.c`: start, revision and violation interrupts.

Outputs: raw paths 0 to 4 (0 to 3 in the lite variant), the raw samples of
the pixel path, all statistics and focus blobs, and dual pixel phase data.
Raw paths 0 to 2 of the full variant pack CSI-2 RAW10, RAW12 and RAW14 or
16-bit containers; the others store the decoder's 128-bit words.

## Layout and ownership

`wire` maps an output to its write master and an image to register words.
`ctrl` starts and stops, `frame` leases the slots of one DMA buffer, `irq`
acknowledges violations. A slot holds one plane per output, each aligned to
256 bytes, because the hardware counts addresses and sizes in that unit.

An output holds at most two frames: the one it writes and the one it takes
at the next update. A finished address retires its frame and everything
older on that output, so a merged interrupt loses nothing.

## Integrating

1. Reset the decoder (`halos-qcom-csid1080`), pass `Layout::done` as its
   `Config::buffers`, and give raw paths 0 to 2 left-aligned output when a
   write master packs the samples.
2. Allocate `Layout::bytes`, aligned to 256 bytes, below 2^40. `start`.
3. `submit` a frame, then resume the decoder. After each later `submit`
   ask the decoder for an update that includes the addresses.
4. Hand every buffer-done word to `on_done`. Read or pass on the planes of
   a finished frame, then `release` it.
5. Feed `irq_handle().take_irq()` to `on_irq`. A named output spoils its
   frame only; the owner decides whether to restart.
6. Stop the sensor, the decoder, then this front end. `into_buffers` before
   `stop` leaves a write master with a live address.

Command lists: `submit_cdm` writes the same words through the camera
dispatcher and leaves the slot free when the dispatch was refused.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Tables, geometry, addresses | T3 | Four Kani harnesses, one property over random slots and images |
| Queue, retirement, violations | T2 | Seven scenarios on the model, which decodes the write masters and writes real bytes |
| Fences, cache maintenance, removal | T2 | Clean audits and removal after each of 65 accesses; the controller is `Send` |

No operation waits, so there are no futures. `qcom_tfe1080_wasm_demo` writes
two RAW10 frames.

## Known gaps

- FULL, DS2, DS4, DS16 and FD outputs and their UBWC words. They need the
  image pipeline, whose module programs come from user space.
- Preprocessed and parsed phase data (write masters 20 and 21), and the
  preprocessed raw output of the lite variant.
- One hardware context per controller. The three-context composition for
  staggered HDR needs one queue per context.
- Frame-based raw paths, HFR drop and interrupt subsampling patterns, the
  bandwidth limiter, frame headers, early-done interrupts, secure buffers.
- The lite variant's pixel path violations: the kernel's own table puts
  their mask on a status word it does not read.
- Bus and top performance counters and the debug registers (debugfs).
