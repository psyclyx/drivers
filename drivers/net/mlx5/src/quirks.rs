//! `mlx5_core_pci_table` as data (Linux `main.c`).
//!
//! Every ConnectX generation from Connect-IB on speaks the same command
//! interface; Linux binds them all to one driver and distinguishes only
//! physical functions from virtual ones (`MLX5_PCI_DEV_IS_VF`). Whatever
//! else differs between generations the firmware reports in its
//! capabilities, which land in [`Detected`](crate::ctrl::Detected).

use hw::pci::vendor::MELLANOX;
use hw::{PciKey, flags};

flags! {
    /// What the id table says about a function.
    pub struct Quirks(u32) {
        /// A virtual function (`MLX5_PCI_DEV_IS_VF`): it holds no PCIe
        /// link information and its page requests may be the PF's to serve.
        IS_VF = 0, "MLX5_PCI_DEV_IS_VF";
    }
}

/// One row of `mlx5_core_pci_table`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board {
    /// The device id.
    pub device: u16,
    /// Linux's comment for the row.
    pub name: &'static str,
    /// Its flags.
    pub quirks: Quirks,
}

const fn pf(device: u16, name: &'static str) -> Board {
    Board {
        device,
        name,
        quirks: Quirks::NONE,
    }
}

const fn vf(device: u16, name: &'static str) -> Board {
    Board {
        device,
        name,
        quirks: Quirks::IS_VF,
    }
}

/// `mlx5_core_pci_table`, in Linux's order (vendor Mellanox throughout).
pub const BOARDS: [Board; 25] = [
    pf(0x1011, "Connect-IB"),
    vf(0x1012, "Connect-IB VF"),
    pf(0x1013, "ConnectX-4"),
    vf(0x1014, "ConnectX-4 VF"),
    pf(0x1015, "ConnectX-4LX"),
    vf(0x1016, "ConnectX-4LX VF"),
    pf(0x1017, "ConnectX-5, PCIe 3.0"),
    vf(0x1018, "ConnectX-5 VF"),
    pf(0x1019, "ConnectX-5 Ex"),
    vf(0x101a, "ConnectX-5 Ex VF"),
    pf(0x101b, "ConnectX-6"),
    vf(0x101c, "ConnectX-6 VF"),
    pf(0x101d, "ConnectX-6 Dx"),
    vf(0x101e, "ConnectX Family mlx5Gen Virtual Function"),
    pf(0x101f, "ConnectX-6 LX"),
    pf(0x1021, "ConnectX-7"),
    pf(0x1023, "ConnectX-8"),
    pf(0x1025, "ConnectX-9"),
    pf(0x1027, "ConnectX-10"),
    pf(0x2101, "ConnectX-10 NVLink-C2C"),
    pf(0xa2d2, "BlueField integrated ConnectX-5 network controller"),
    vf(
        0xa2d3,
        "BlueField integrated ConnectX-5 network controller VF",
    ),
    pf(
        0xa2d6,
        "BlueField-2 integrated ConnectX-6 Dx network controller",
    ),
    pf(
        0xa2dc,
        "BlueField-3 integrated ConnectX-7 network controller",
    ),
    pf(
        0xa2df,
        "BlueField-4 integrated ConnectX-8 network controller",
    ),
];

/// The row Linux would bind `key` with, if any.
#[must_use]
pub fn board_for(key: PciKey) -> Option<Board> {
    if key.id.vendor != MELLANOX {
        return None;
    }
    BOARDS.iter().copied().find(|b| b.device == key.id.device)
}

/// The flags of `key`'s row (none when Linux would not bind it).
#[must_use]
pub fn quirks_for(key: PciKey) -> Quirks {
    board_for(key).map_or(Quirks::NONE, |b| b.quirks)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::PciId;
    use std::vec::Vec;

    #[test]
    fn table_rows() {
        let k = |d| PciKey::new(PciId::new(MELLANOX, d));
        assert_eq!(board_for(k(0x1017)).unwrap().name, "ConnectX-5, PCIe 3.0");
        assert!(quirks_for(k(0x1018)).contains(Quirks::IS_VF));
        assert!(board_for(k(0x1020)).is_none());
        assert!(board_for(PciKey::new(PciId::new(0x8086, 0x1017))).is_none());
        let mut ids: Vec<u16> = BOARDS.iter().map(|b| b.device).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), BOARDS.len());
    }
}
