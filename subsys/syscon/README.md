# halos-syscon

A borrowed system controller exposes aligned word reads, writes and
masked updates. Clients describe the fields they own. The controller
selects direct MMIO, bit aliases or a firmware transaction. Like Linux
`drivers/mfd/syscon.c` and regmap, this separates the register bank from
the many drivers using it. Discovery and external serialization belong
to the host.

`Direct` covers a bounded MMIO range under exclusive software control.
Use a hardware-specific implementation for banks shared with firmware.
`read` and `update` allow an all-ones payload, while `status` maps that
word to removal. The unit provider rejects every request.

Proptest checks preservation of other fields and words. Native tests
cover alignment, short ranges, overflow and the two read conventions.
Kani proves the register bounds and masked update laws.
