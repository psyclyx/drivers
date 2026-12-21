# NFC and secure element ownership

`Package` keeps claims from an NFC controller and direct host access
to a secure element. It covers the reset notifications and exclusive
element route in the [ST21 kernel interface](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/nfc/st21nfc/st21nfc.c)
and the power retention used by [ST54 SPI](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/nfc/ese/st54spi.c).

Give both workers the same owner and serialize operations on the
package. Claim each endpoint before touching it. Reserve a route before
letting the contactless controller use the element. Complete physical
reset before calling `Reset::complete`. A cancelled reset blocks transfers
until the same owner completes recovery. Query `retain` before shutdown
and `release` after the pins and controller have settled.

The host selects reset domains, owns the regulators and handles RF and
access policy. Three tests include a property check over event streams.
Two Kani harnesses cover reset exclusion, route arbitration and power
retention. Electrical timing requires hardware validation.
