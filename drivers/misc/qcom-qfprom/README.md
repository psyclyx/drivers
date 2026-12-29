# halos-qcom-qfprom

Read-only access to the corrected fuse aperture. Byte reads match
[qfprom.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/nvmem/qfprom.c) and scalar access follows
[qfprom-sys.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/qfprom-sys.c).
The ADSP and feature cells come from
[holi.dtsi](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/boot/dts/vendor/qcom/holi.dtsi).
So do the GPU speed and gaming bins. The GPU driver must refuse a speed
bin it does not know: zero is a real value, and the fastest.
The transmitter trim is from
[holi-usb.dtsi](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/boot/dts/vendor/qcom/holi-usb.dtsi).

SM8850 uses `Config::CANOE` and the cells in `canoe`. They come from the
`qcom,canoe-qfprom` node of the phone, and the newer
[qfprom.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/nvmem/qfprom.c)
reads aligned words and names the areas no one may read. A request that
touches one is refused here, where Linux returns zeroes for it.

For platforms reporting OEM configuration, `oem_stage` reads two aligned
words in this window. Pass byte offsets from the platform description.
The optional serial binding input comes from a separate mapping on
platforms that implement that report. See
[oplus_secure_common.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/input/oplus_secure_drivers/oplus_secure_common/oplus_secure_common.c).
The stage only describes the fuse contents.

The caller maps a readable region, owns access control and provides
cell descriptors. No fuse programming, raw array or programming voltage
support is included. Values can legitimately be all ones. To detect
surprise removal, provide the offset of a separately readable byte
known to have at least one clear bit. Without such a byte, there is no
way to distinguish a removed ROM from valid erased contents.

T1 checks arbitrary intervals and bit extraction through NVMEM. T2
covers unaligned byte accesses, all eight HSTX trims with QUSB2,
OEM access widths, presence-checked removal, register audit and WASI.
T3 checks interval bounds, built-in cells and their distance from kept out areas and OEM reports. Direct calls are synchronous.
On x86-64 debug the NVMEM scalar future is 96 bytes. The field
extraction bench is compile-only.
