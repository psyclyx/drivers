# halos-audioreach

AudioReach messages: graph management, memory maps, module parameters,
shared memory data and LPASS resource votes. The SM8850 replaces the
AVS services of [`halos-q6`](../q6) with them, so this is a new crate and
not a row. [`halos-gpr`](../gpr) owns the envelope.

`Command::encode` writes one payload and names its destination port, its
opcode and the reply that completes it. Discard the output on failure.
The caller owns tokens, ordering, memory and handles.

| Module | Messages |
| --- | --- |
| `apm` | Ready query, close all, prepare, start, stop, flush, close, suspend, settings, regions, events, watermarks |
| `graph` | Sub-graphs, containers, modules, port properties and connections of one open command |
| `param` | Media formats, endpoint interfaces, gain, volume, speaker protection, ring buffers, raw calibration |
| `media` | PCM, AAC, FLAC, MP3 and Opus formats with channel maps |
| `data` | Buffer writes and reads, end of stream, completions, ring position record |
| `remote` | Graphs, settings and libraries whose parameters stay in shared memory |
| `prm` | Clocks, hardware core votes, sleep votes, ear amplifier registers |

| Component | Tier | Evidence |
| --- | --- | --- |
| Layouts | T1 | 15 vector tests against the C structures |
| Graphs, raw parameters, responses | T1, T3 | 3 property tests with an independent reader, 9 Kani harnesses |

Sources: mainline `sound/soc/qcom/qdsp6/{audioreach.h,audioreach.c,q6apm.c,q6prm.c}`,
`include/dt-bindings/soc/qcom,gpr.h`; OnePlus SM8850 modules `68e2422e`
`audio-kernel/{dsp/spf-core.c,dsp/audio_prm.c,include/dsp/audio_prm.h,ipc/audio-pkt.c}`.
No firmware interface document is public.

Choices where the references differ or are loose:

- Clock identifiers follow the vendor header. Mainline numbers the
  quinary and later I2S clocks differently.
- A graph is encoded at its exact size. Linux allocates 20 spare bytes
  per container. The map, unmap and reformat commands also omit the
  command header that Linux leaves behind their payload.
- The end of stream command keeps the empty 16-byte header that Linux
  sends before the policy word.
- A setting starts on eight bytes. The size word of a scalar parameter
  excludes that padding, as in Linux.

Known gaps: the reply to `APM_CMD_GET_CFG`, loading a
module ahead of its graph and the voice call manager have no message here. Graph shapes and
calibration come from the caller (`param::Parameter::Raw`).
