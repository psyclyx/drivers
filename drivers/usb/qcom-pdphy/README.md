# halos-qcom-pdphy

## Scope and layout

QPNP USB PD PHY over SPMI, including PM7250B.
[LineageOS qpnp-pdphy.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/usb/pd/qpnp-pdphy.c)
and `usbpd.h` define the two windows, interrupt causes and timing.

`wire` handles frame filters, automatic GoodCRC roles, retry budgets
and IRQ arbitration. `ctrl` owns enable, reception, signal and packet
transmission, BIST and recovery. Supply the SPMI page and handle its
latched lines on the arbiter. Deliver those bits through `on_irq` or
use `send` with a callback consuming queued events. Drain any receive
token before retrying a collision. Reconfigure after hard reset.

`policy::Link` lends the bus to an asynchronous IRQ worker and
binds a `charger::pd::Lines` provider such as SMB5. After a debounced
attachment, run `charger::pd::Port` to set roles, discover the source
and request a contract. A pending frame preempts TX. A fast role swap
or hard reset immediately withdraws the previous sink budget. The next
poll still checks RX ownership after a fast swap. After detach, failed
negotiation or cancellation, stop the secondary charger, release
the input through the lines provider and reset the PHY as needed.

## Verification

Sixteen tests. T1 compares register encodings against field arithmetic.
Three T3 Kani harnesses check roles, filters and signal precedence.
T2 uses `halos-qcom-pdphy-model` for window ownership, receive races,
errors and retries, packet lengths, reset precedence, timeouts and
BIST. A reactive source negotiates fixed and PPS agreements through
real SPMI frames, with CC arbitration, input readback and maintenance.
Three removal sweeps cover 574 MMIO accesses on the arbiter with fence
and sync audits, including a fixed contract over shared PMIC pages. The WASI example delivers a VDM and resets
the cable. Debug x86-64 Send futures measure 784 bytes for start, 784
for submit and receive, 664 for IRQ handling and 912 for send. Over
the split PMIC, discovery measures 1856 bytes and poll 1760 bytes. The
Criterion target compiles control encoding and IRQ resolution.

## Known gaps

SOP and SOP' traffic only. The caller owns VDD, CC, the VBUS path,
test mode authorization, port policy and any fast role swap action.
No physical cable, timing or compliance tests.
