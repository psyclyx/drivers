# ISO 7816

Borrowed command and response APDUs, answer-to-reset fields and T=1
blocks. The command codec handles cases 1, 2S, 3S, 4S, 2E, 3E and 4E.
`Command::parse` preserves the exact length form. `Command::new` picks the
shortest valid one. `Response::parse` separates trailing SW1 and SW2.
The caller owns instruction semantics, response handling, authorization,
logical channels and all storage.

T=1 block and ATR layouts follow the
[AOSP secure element implementation](https://android.googlesource.com/platform/hardware/st/secure_element2/+/70c8003e8f365e905db73894bc69b5298b4ffb89/secure_element/esehal/src/iso7816_t1.c).
The node address codec uses the three-bit source and destination fields.
`Checksum::Crc` seeds `hw::crc16` with all ones and emits the reflected
CRC-16 in high-byte-first order without final inversion.
`Control` supports chained information, receive and supervisory blocks,
including the GTO reset extension. Use `Atr::body` for the TS-less answer
from that extension and `Atr::parse` for a conventional card ATR.
The transport enforces direction, state, timing and negotiated block limits.

Eight tests cover boundary encodings, command round trips, status,
control blocks, exact ATR lengths and single-bit corruption. Four Kani
harnesses check PCB and NAD round trips, CRC arithmetic, response lengths
and exact re-encoding of accepted commands up to ten bytes. No card
applications, keys or production data are included.
