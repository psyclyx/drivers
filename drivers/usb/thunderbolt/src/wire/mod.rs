//! On-the-wire data, pure and usable alone (a reader of a control-channel
//! capture or a fuzzer wants these without the driver):
//!
//! | Module | Contents | Linux |
//! |--------|----------|-------|
//! | [`crc`] | CRC-32C of a control frame | `tb_crc()` |
//! | [`route`] | route strings, depth, parent/child arithmetic | `tb_route()`, `tb_port_at()`, `tb_downstream_route()`, `tb_route_length()` |
//! | [`ctl`] | control packets, frame encode/decode, answer matching | `tb_msgs.h`, `ctl.c` |
//! | [`desc`] | the 16-byte NHI ring descriptor | `struct ring_desc` |
//! | [`config`] | router, adapter and path configuration-space layouts and registers | `tb_regs.h` |
//! | [`usb4`] | router operations, buffer allocation, credit and USB3 bandwidth arithmetic | `usb4.c`, `tunnel.c` |

pub mod config;
pub mod crc;
pub mod ctl;
pub mod desc;
pub mod route;
pub mod usb4;

pub use config::{AdapterHeader, AdapterType, Hop, PortState, RouterHeader};
pub use ctl::{Address, CfgError, ErrorPkg, EventPkg, Packet, PkgType, Request, Space};
pub use desc::Desc;
pub use route::Route;
