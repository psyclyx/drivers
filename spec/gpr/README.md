# halos-gpr

Generic Packet Router wire codec, the envelope of AudioReach messages.
It replaces APR on the SM8850 (`qcom,gpr` under the ADSP GLINK edge).
The header is 24 bytes with 32-bit ports. An opcode is a GUID whose upper
byte gives the message class. The caller owns storage, routing, tokens
and outstanding requests.

This is a new crate and not a row of [`halos-apr`](../apr): header layout,
address width, domain numbers and basic opcodes all differ.

Sources: OnePlus SM8850 modules `68e2422e`,
`qcom/opensource/audio-kernel/{ipc/gpr-lite.c,include/ipc/gpr-lite.h,include/bindings/qcom,gpr.h}`,
and mainline `include/linux/soc/qcom/apr.h`, `drivers/soc/qcom/apr.c`.

The parser accepts versions 0 and 1, as mainline does, and skips optional
header words. A reply must have the reversed ports and the token of its
request. The vendor clients ignore tokens and match by opcode only.

| Component | Tier | Evidence |
| --- | --- | --- |
| Header, packet, reply | T1, T3 | 4 vector tests, 3 property tests, 5 Kani harnesses |

Known gaps: payloads are in [`halos-audioreach`](../audioreach).
