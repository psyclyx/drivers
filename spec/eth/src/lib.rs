//! # halos-eth (`eth`)
//!
//! The parts of IEEE 802.3 and the Internet protocols that every NIC
//! driver, NIC model and NIC test needs and that no one vendor owns: a
//! `spec` crate (`docs/cohesion-pass-4.md` D1). Pure codecs and
//! arithmetic only: no registers, no waiting, no `Hal`. `no_std`, no
//! allocation, `#![forbid(unsafe_code)]`.
//!
//! | Module | What | Linux |
//! |--------|------|-------|
//! | [`addr`] | [`MacAddr`]: multicast/broadcast/valid/local predicates, `%pM` | `include/linux/etherdevice.h` |
//! | [`crc`] | the Ethernet CRC-32: `crc32_le`, `ether_crc_le`, `ether_crc`, the FCS | `lib/crc32.c`, `include/linux/crc32.h` |
//! | [`link`] | [`Speed`], [`Duplex`] | `include/uapi/linux/ethtool.h` |
//! | [`pause`] | [`FcMode`], PAUSE advertisement, Table 28B-3 resolution (IEEE and Intel's) | `include/linux/mii.h`, `e1000_config_fc_after_link_up()` |
//! | [`mii`] | clause-22 register numbers and bits, PHY ids, clause-45-over-22 access | `include/uapi/linux/mii.h` |
//! | [`mmd`] | clause-45 device addresses and the EEE registers | `include/uapi/linux/mdio.h` |
//! | [`frame`] | Ethernet II header, 802.1Q TCI and tag insertion, EtherTypes | `include/uapi/linux/if_ether.h`, `if_vlan.h` |
//! | [`arp`] | ARP for IPv4 over Ethernet | `include/uapi/linux/if_arp.h` |
//! | [`ip`] | the Internet checksum, IPv4 headers, UDP/TCP headers and pseudo-header checksums, frame builders | RFC 791/768/793/1071 |
//! | [`rss`] | the Toeplitz hash, Microsoft's verification key, the default indirection table | `ethtool_rxfh_indir_default()` |
//!
//! Users: the Intel family (`intel-eth`, e1000e, igb, igc), r8169, their
//! device models (which must compute the same CRCs, checksums and hashes
//! the hardware does) and the QEMU network scenarios.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

pub mod addr;
pub mod arp;
pub mod crc;
pub mod frame;
pub mod ip;
pub mod link;
pub mod mii;
pub mod mmd;
pub mod pause;
pub mod rss;

#[cfg(kani)]
mod proofs;

pub use addr::MacAddr;
pub use link::{Duplex, Speed};
pub use pause::FcMode;
