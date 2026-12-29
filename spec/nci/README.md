# halos-nci

Allocation-free NFC Controller Interface packets for NCI 1.x and 2.x.
Wire layouts follow Linux
[include/net/nfc/nci.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/include/net/nfc/nci.h)
and AOSP
[libnfc-nci](https://android.googlesource.com/platform/packages/modules/Nfc/+/b01e3991865799e55d095a30a0b86b5f4030b929/libnfc-nci/src/)
(`include/nci_defs.h`, `nci_hmsgs.cc`, `nci_hrcv.cc`, `nfc_main.cc`,
`nfc_ncif.cc` and `nfa_ee_act.cc`).

- `Packet` and `Tag` check complete packets and reserved header bits.
  `Command::packets` and `Fragments` emit one or more packets within
  negotiated limits. Dispatch fragments to one `Assembly` per stream.
- `init::Init` decodes static HCI limits, interface extensions, NFC-V
  size and vendor fields. `Info` is a common summary whose bitmap
  omits interface IDs above 31.
- `params` covers counted one-byte TLVs and CORE configuration.
  `rf` encodes discovery maps and schedules, parses technology and
  activation fields and exposes RF data limits.
- `connection::Links` tracks RF, HCI and dynamic connections. Reserve
  one credit per packet before publication. Incoming credit batches
  update atomically, including repeated entries.
- `ee` covers NFCEE discovery, actions and activation. `routing::Table`
  checks negotiated limits and splits at whole routing entries. Its
  continuation flag spans separate commands and responses. A command
  packet's PBF only fragments one message.

The transport owns waits, command serialization, resets, cancellation
and dispatch. The host selects polling, routing, power and access-control
policy, supplies vendor protocols and handles application traffic.

13 boundary and property tests cover exact lengths, fragmentation,
reassembly, credit conservation, both init layouts, RF parameters,
NFCEEs and routing tables. Six Kani proofs cover header round trips,
credit consumption, atomic credit returns, connection identifiers,
packet boundaries and system-code routing.
