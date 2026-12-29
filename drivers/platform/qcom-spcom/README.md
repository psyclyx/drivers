# halos-qcom-spcom

Messages to the applications of the Qualcomm Secure Processor, and the
utilities around its firmware. The references are `drivers/spcom.c` and
`drivers/spss_utils.c` of `spu-kernel` in the
[SM8850 modules](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850-modules).

[qcom-pas](../qcom-pas/) starts the processor, and
[qcom-glink](../qcom-glink/) carries its channels on the edge `spss`.

## Integration

1. Read the two configuration fuses and choose the image with
   `Image::choose`.
2. Before each start map the page behind the image and write the expected
   measurements with `Measurements`. Without them a restarted
   processor refuses to come up. The hypervisor takes the page away later.
3. Bind a `Channel` for `sp_kernel`, `sp_ssr` and each application. The first
   message decides who asks and who answers.
4. `request` puts the addresses of shared buffers into the message. Lend them to the processor
   first and take them back only when the application says so.
5. Close all channels before the edge goes away.

A cancelled request does not block the channel. Its late response has an old
number and is dropped.

Left out as policy of the character devices: which process may use which channel or
buffer, the arbitration of a shared channel, and the events that
tell user space about a restart. Loading applications
is a message like any other.

## Verification

| Tier | Evidence |
| --- | --- |
| T1 | Frames of any number and content survive a round trip |
| T2 | Fourteen tests in all, with a model of an application: both roles, buffers, late and cancelled exchanges, full link, restart, images, measurements, removal at each access, also over the QRTR and GLINK models |
| T3 | Three Kani harnesses |

Send futures take 696 bytes for a request and 616 for a response.
The WASI demo exchanges a message. Benchmarks compile only. Nothing ran on
hardware.
