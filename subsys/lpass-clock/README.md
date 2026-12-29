# halos-lpass-clock

## Scope and Linux sources

Shared LPASS hardware and audio core clock claims. Resource ordering
follows [bolero-clk-rsc.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/bolero/bolero-clk-rsc.c).
Hardware vote names and the distinction between codec clock and
hardware block requests follow [audio-ext-clk-up.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/audio-ext-clk-up.c).

## Layout and integration

- Assign one `Manager` slot per independent client. Each `Port`
  replaces that slot's complete `Mask`. Dropping the borrowed port
  keeps the claim. Clear it with an empty request before reusing a slot.
- A `Provider` translates resources into physical gates and hardware
  votes. Keep its remote handles valid until the last user releases.
  `Provider::current` validates cached ownership before every request
  and recovery, including identical votes and shared clocks that need no
  physical change. A stale provider returns `Gone` and blocks new votes.
  Providers without a reset indication use the default implementation.
  Their callers must report loss and reset the manager before reuse.
- Acquire each LPASS hardware block before enabling its core and NPL
  clocks. For a switch, acquire the new clocks before disabling any
  old clocks. NPL clocks always require their matching core.
- Codec 2.8 adds the receive and second speaker cores at the transmit
  rate. They stand alone and have no NPL.
- `BT_SWR` and `BT_SWR_2X` are the two clocks of the Bluetooth
  SoundWire link (`lpass-bt-swr.c`), acquired in this order. Here they are released
  in reverse, where the vendor driver drops the master clock first, after
  the link has stopped. The [qcom-swr test](../../drivers/sound/qcom-swr/tests/bluetooth.rs)
  shows the complete sequence with the pads and the link.
- A confirmed rejection permits `recover`, which returns to the
  previous union of client claims. After ambiguous completion, loss
  of communication or cancellation, reset the underlying provider
  and clock domain before clearing manager state. Clients then
  submit fresh requests.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Set arithmetic and prerequisites | T1/T3 | One property test and three Kani proofs |
| Provider transitions | T2 | Ordered request trace, per-gate rejection and recovery, cancellation, removal on each of 28 gates |

Eight native tests. The x86-64 debug `Send` request and recovery
futures are each 280 bytes with the model provider. The WASI example
balances a shared digital-codec vote. No benchmark measurements.

## Known gaps

The arbiter has no MMIO or message transport of its own. Clock IDs,
frequencies, mux registers and any restart delay belong to provider
and consumer drivers. No physical clock measurements.
