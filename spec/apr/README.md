# halos-apr

Qualcomm Asynchronous Packet Router v2 wire codec. The caller supplies
packet storage, channel routing, tokens and outstanding request state.
The codec reads v0/v1 headers, writes v0 commands and replies, and
distinguishes an acceptance from a final result. The response matcher
checks the reversed pair of endpoints and token. Service-specific replies
that allocate a new source port need their own matching rule.

Derived from LineageOS OnePlus SM4350 revision
`98a38783f42f5588bf00cd933e299aedc589bc10`, under
`techpack/audio/{include/ipc/apr.h,ipc/apr.c,ipc/apr_tal_rpmsg.c}`,
`techpack/audio/include/dsp/apr_audio-v2.h` and
`include/linux/soc/qcom/apr.h`.

Wire vectors cover command, acceptance, result and extended headers.
Property tests check field round trips and response correlation. Kani
covers packet length, header and payload bounds and basic replies.
Service payloads and ADSP firmware execution belong to clients.
