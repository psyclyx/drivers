# halos-spmi

The extended long transfers from Linux `drivers/spmi/spmi.c` and
`include/linux/spmi.h` use a 4-bit slave ID, a 16-bit address and
1 to 8 bytes. Adapters validate each transfer before submission and
reject crossing a peripheral page. Split longer operations explicitly
where the target permits. `update_checked` verifies ordinary R/W
fields and skips redundant writes and readbacks. No master arbitration, bus enumeration or
non-data commands.

T1 properties and T3 Kani proofs check spans and PPID packing. T2
`halos-spmi-model` provides replaceable targets, a RAM page, a `Page` with read and write faults, an ideal
adapter and error injection. It is also the target side of the Qualcomm
arbiter model. `PauseAfter` holds a chosen successful completion
after the peripheral side effects. Drop that request to exercise caller
recovery. Errors do not consume the selected boundary. Client helper futures are generic over the adapter and
measured in the adapter and PMIC crates.

The `irq` module describes the optional QPNP interrupt page and
programs a line without changing its neighbors. It is used by both
the PMIC arbiter and the I²C PMIC bridge. Properties and Kani check
all five senses against `hw::irq::Trigger`.
