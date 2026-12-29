# CoreSight trigger generation unit

The controller programs the group, condition, select and timer/counter
words in [coresight-tgu.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-tgu.c).
The host provides a permitted AMBA mapping and the trigger program,
its signal encodings and the number of resources in each bank. The
caller controls clocks, routes and edge delivery.

The [device-tree binding](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/boot/dts/vendor/bindings/arm/coresight.txt#L114-L122)
describes counts. Keep every index strictly below its count. In the
vendor driver some inclusive checks accept an extra index. For example,
decode index four aliases select index zero, and group four would reach
beyond the step. A program is a complete image. It starts with the
vendor default condition pattern and clears unused group, select and
compare words. One compare slot can exist independently of a step.

[apss_tgu.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/apss_tgu.c) registers rising-edge
interrupts. Bind one handle per connected line. Consume the reported
status only in the same activation. After interrupt synchronization
and suspend, release the claim and replay the image on resume.

The TGU of the SM8850 has seventeen words per priority group (`tgu-regs`).
The driver accepts up to 24. The programming order in `coresight-tgu.c` of the
[SM8850 kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850) is the same,
with the inclusive checks above corrected.

Ten tests include T1 dimension and nonaliasing properties, T2 removal
at 320 accesses, failed configuration and teardown, stale IRQs, ownership
loss, power transitions and a trigger delivered to a CTI model. The
model accepts logical matches from the fixture and reports comparator
equality. It does not interpret SoC-specific input signals. All 256,896
offsets across 2,304 shapes with up to eight words matched the compiled kernel address macros.
Three T3 Kani harnesses check shape, offsets and selector bounds. A WASI
demo delivered a timer and counter status. No control futures. Criterion
benchmarks compile without running. The tests passed under Miri before the SM8850 additions. No hardware test.

## Known gaps

`Controller` takes the claim tag. No Linux TGU driver does, and whether the
SM8850 part implements the tag is not known.
