//! On-the-wire structures, pure and usable alone (a capture decoder or a
//! fuzzer wants these without the driver): buffer descriptors and release
//! reports ([`bd`]), TX descriptors ([`txwd`]), RX descriptors
//! ([`rxdesc`]), the firmware file ([`fw`]) and the H2C/C2H headers
//! ([`h2c`]).

pub mod bd;
pub mod fw;
pub mod h2c;
pub mod rxdesc;
pub mod txwd;
