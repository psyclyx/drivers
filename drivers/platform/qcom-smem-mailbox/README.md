# halos-qcom-smem-mailbox

Records between Linux and the modem in one SMEM item, the
`qcom,smem_mailbox` node of the OnePlus 15 (SM8850). The modem lays out up
to four client channels with a ring per direction. An SMP2P bit per client
marks a record as urgent. On this phone only the WLAN driver uses it: it
writes its channel state to client zero (`cnss_utils.c`). The reference is
`smem-mailbox.c` in
[data-kernel](https://github.com/LineageOS/android_kernel_oneplus_sm8850-modules/tree/68e2422e0ef71e3938f5b545256b53e4807093de/qcom/opensource/data-kernel/drivers/smem-mailbox).

This is model-only. Nothing ran on hardware.

## Integration

1. Start [qcom-smem](../qcom-smem/) and wait for the modem.
2. Call `Mailbox::attach`. It returns `None` until the modem has written the
   map.
3. `open` a client number, then `write` with the architected virtual counter
   as time. `None` means that the ring is full.
4. For an urgent record call `ring` with the [qcom-smp2p](../qcom-smp2p/)
   port of the entry `smem-mailbox`.
5. Watch both edges of the inbound entry `smem-mailbox`, pass them to
   `woken`, and `read` the clients it names until they are empty.
6. After a modem restart drop the `Mailbox`, stop using the item and attach
   again.

## Differences from the vendor driver

- The map is checked in full: rings inside the item, whole words, no overlap
  and no repeated client. Vendor code checks the cookies and version.
- One word always stays free. The vendor space check allows a record that
  fills the last word, after which the ring looks empty.
- The free bytes after a write come from the size of the ring written to.
  The vendor code uses the size of the other one.
- The reader skips padding only when there is some, like the vendor writer.
  The vendor reader skips a whole word after data that ends on a word.
- Indices out of range and records that do not fit are errors. A malformed
  record empties the ring.
- `close` clears both rings.

The outgoing record format is the one of the vendor writer. What the modem
puts into its ring has no other reference than the vendor reader, and no
client on this phone reads it.

## Verification

| Tier | Evidence |
| --- | --- |
| T1 | Any traffic in any ring size and position arrives in order. Any ring content ends in an error or an empty ring |
| T2 | Sixteen tests in all with a modem model that uses the rings byte by byte: map checks, late modem, full rings, wrap, padding, order of data and index, urgent bits over the real SMP2P driver, DMA and barrier audits, removal at each access |
| T3 | Four Kani harnesses: capacity, no overrun, rings inside the item, record size |

The WASI demo sends a record each way. Benchmarks compile only.
