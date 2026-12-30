# halos-q6apm

AudioReach clients for the audio DSP of the SM8850: readiness, graph
lifecycle, shared memory data and LPASS resource votes over GPR. This is
a new crate and not a row of [`halos-q6audio`](../q6audio). The AVS
services with their sessions, ports and matrix are gone. One process
manager opens graphs of modules, and one resource manager owns clocks.

Status: model-only. Messages are in [`halos-audioreach`](../../../spec/audioreach),
the channel is [`halos-qcom-gpr`](../../platform/qcom-gpr).
Sources: OnePlus SM8850 modules `68e2422e`
`audio-kernel/{dsp/spf-core.c,dsp/audio_prm.c,ipc/audio-pkt.c,asoc/msm_common.c,asoc/codecs/audio-ext-clk-up.c}`
and mainline `sound/soc/qcom/qdsp6/{q6apm.c,audioreach.c,q6apm-dai.c,q6prm.c}`.

## Use on this phone

The vendor kernel opens no graph. User space opens them through the
packet service. The kernel then needs these parts:

1. `Client::start` polls the process manager after each DSP boot.
2. `Votes` counts users of clocks, hardware cores and the sleep vote.
   `Clocks` offers them to the codec macros through `lpass_clock`.
3. `BitClock` describes the I2S clock of the speaker amplifiers: clock
   `0x100` at rate x 2 x 16 or 32. The machine takes it at stream setup
   and releases it with the last user.
4. `relay::translate` checks user packets and replaces the buffer handle
   in a map request with the DSP address.
5. `Client::close_all` closes the graphs of a user space that exited.

A kernel that runs its own graphs also uses `Graph`, `Stream` for tagged
periods and `SharedStream` for a ring that the DSP drains on its clock.
The order is that of `q6apm_dai_prepare`: open, map, set the formats and
the interface, prepare, start. After the end: drain, stop, close, unmap.

`Graph::stored` runs a graph as the audio data base of the phone describes
it (`halos-acdb`). Write its properties with `Mapping::place`, open it with
`Graph::open_stored` and send its calibration as `audioreach::remote`
commands. Register the libraries of the data base before the first graph.

## Ownership

- One control command is outstanding. A command that gets no answer
  fails the channel, because its effect is unknown. All memory then stays
  pinned until the caller resets the DSP and calls `after_reset`.
- Readiness queries and resource requests are the exception. A request
  without an answer is released again, as `audio-ext-clk-up.c` does. The
  token keeps a late answer away from the next command.
- A period belongs to the DSP from `try_write` or `try_read` to its
  completion, a flush or the close of the graph. `Stream::close` refuses
  earlier. A completion must name the lent address, map and range.
- A ring belongs to the DSP until the graph is closed. After an overtake
  or a late observation no data moves until `realign`.

| Behaviour | Linux | Here |
| --- | --- | --- |
| Lost command answer | Error, then further use | Channel fails until reset |
| Clock rate conflict | The last request wins | Rejected |
| Reply matching | Opcode only (vendor) | Token, ports and opcode |
| Map request with several regions | Translates the first | Refused |
| Capture ranges | Trusted | Checked against the period |

| Component | Tier | Evidence |
| --- | --- | --- |
| Graph, periods, faults | T1, T2 | 14 model tests, 1 property test |
| Rings | T1, T2 | 2 model tests, 1 property test |
| Votes, clock manager | T2 | 5 model tests |
| Relay | T1 | 3 vector tests, 1 property test |
| Removal, fences, DMA | T2 | 2 sweeps over GPR, GLINK, SMEM and IPCC with audit, 1 direct sweep, 1 order test |
| Matching, ranges, cursor, relay, epochs | T3 | 7 Kani harnesses |

## Known gaps

- The caller reads graph descriptions and calibration from the audio data
  base of the device.
- The caller resolves buffer handles and maps memory for SMMU stream
  `0x1001`. A user packet may also carry a physical address. The caller
  must decide whether to admit it.
- `APM_CMD_GET_CFG`, voice calls and the satellite DSP
  have no typed client. `Client::command` accepts any message.
- The module events other than the watermark report only their first word.
