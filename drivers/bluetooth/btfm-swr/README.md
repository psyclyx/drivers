# halos-btfm-swr

Bluetooth and FM audio ports of Qualcomm WCN radios on a SoundWire link.
Model-only. No on-device validation.

## Scope and sources

A new crate beside `btfm-slim`. SLIMbus radios program vendor port
registers and shared channel numbers. SoundWire radios have only
standard data ports, driven by the manager's schedule, and need a
reset before each audio session.

| Part | Source in `qcom/opensource/bt-kernel/soundwire` |
| --- | --- |
| Reset and lookup | `btfm_swr.c` `btfm_swr_hw_init` |
| Port on and off | `btfm_swr.c` `btfm_swr_enable_port`, `btfm_swr_disable_port` |
| Identities and ports | `btfm_swr_slave.c` `slave_port`, `btfm_swr_slave.h` |
| Formats, rates, targets | `btfm_swr_hw_interface.c` `btfmswr_dai_driver`, `btfm_get_sampling_rate` |

| Interface | Port on Evros | Port on Ganges | Target | Rates |
| --- | ---: | ---: | --- | --- |
| FM capture | 5 | none | 0x6b | 48 kHz, one or two channels |
| Capture | 3 | 4 | 0x66 | 8 to 192 kHz, mono |
| Playback | 1 | 1 | 0x65 | 8 to 192 kHz, mono |
| Playback 2 | 2 | 2 | 0x67 | 8 to 192 kHz, mono |
| Capture 2 | 4 | 5 | 0x68 | 8 to 192 kHz, mono |

The OnePlus 15 radio is a Ganges at address `0x0208170220`.

## Integration

1. Power the radio with `qcom-wcn-power` and start the link manager,
   `qcom-swr` on this phone.
2. Choose `Variant::for_soc` from the HCI SoC ID. The vendor driver takes
   unknown IDs for Ganges. Here the caller decides.
3. `reset` with the current number, serve the manager's attach events,
   then `bind` the new number.
4. For each change take `requests`, resolve them against the channel map
   and add transport timing. The device tree map lists two channels per
   port. A mono stream uses the first. Include the paths of any other
   device, build the `Schedule` and call `open`, `close` or `stop`.
5. Closing the last stream takes 200 ms and requires a reset before the
   next one.

After a failed or dropped change `pending` names the interface. Close it
or stop everything. If the radio lost power or left the link, call
`detached`.

## Verification

| T1 properties | T2 model tests | T3 Kani proofs |
| --- | --- | --- |
| Port channels against open streams, formats | [tests](tests/) | [proofs](src/proofs.rs) |

15 tests and three Kani harnesses. The model tests cover both layouts,
re-enumeration, failed and interrupted changes, foreign schedules and
removal after each of 46 link commands. On the `qcom-swr` manager 473
register accesses are audited, with removal after each.

Debug x86-64 futures on the link model take 304 bytes for `reset` and
`bind`, 344 for `open` and 352 for `close` and `stop`. The controller has
144.


Criterion builds the format check. The WASI example is
`btfm_swr_wasm_demo`.

## Differences from the vendor driver

- A failed status read before a change is an error. The vendor driver
  ignores it.
- The peripheral is found by its identity registers instead of the
  manager's enumeration table.
- Capability limits are enforced here. The vendor driver leaves them to
  ALSA.

## Known gaps

- Transport timing for the radio's ports belongs to the manager's table
  in `swr-mstr-ctrl` and is not in this crate.
- The DSP interface setup and the manager itself belong to other crates.
- No peripheral interrupt handling. The vendor driver has none.
