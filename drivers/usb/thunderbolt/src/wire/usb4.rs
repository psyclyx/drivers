//! USB4 router operations and the arithmetic around tunnels (Linux
//! `usb4.c`, `tunnel.c`): opcodes, the buffer-allocation parameters a
//! router reports, the credit budget of a lane adapter, and the USB3
//! bandwidth unit conversion.

/// Data dwords a router operation moves (`USB4_DATA_DWORDS`).
pub const USB4_DATA_DWORDS: usize = 16;

/// `enum usb4_switch_op`: router operation opcodes (`ROUTER_CS_26.OPCODE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u16)]
pub enum RouterOp {
    /// `USB4_SWITCH_OP_QUERY_DP_RESOURCE`.
    QueryDpResource = 0x10,
    /// `USB4_SWITCH_OP_ALLOC_DP_RESOURCE`.
    AllocDpResource = 0x11,
    /// `USB4_SWITCH_OP_DEALLOC_DP_RESOURCE`.
    DeallocDpResource = 0x12,
    /// `USB4_SWITCH_OP_NVM_WRITE`.
    NvmWrite = 0x20,
    /// `USB4_SWITCH_OP_NVM_AUTH`.
    NvmAuth = 0x21,
    /// `USB4_SWITCH_OP_NVM_READ`.
    NvmRead = 0x22,
    /// `USB4_SWITCH_OP_NVM_SET_OFFSET`.
    NvmSetOffset = 0x23,
    /// `USB4_SWITCH_OP_DROM_READ`.
    DromRead = 0x24,
    /// `USB4_SWITCH_OP_NVM_SECTOR_SIZE`.
    NvmSectorSize = 0x25,
    /// `USB4_SWITCH_OP_BUFFER_ALLOC`.
    BufferAlloc = 0x33,
}

/// The metadata of a DROM read (`usb4_switch_drom_read_block()`): dword
/// address in bits 14:2, dword count in bits 19:15.
#[must_use]
pub const fn drom_read_metadata(dwaddress: u32, dwords: u32) -> u32 {
    ((dwords << 15) & 0x000f_8000) | ((dwaddress << 2) & 0x0000_7ffc)
}

/// `enum usb4_ba_index`: buffer-allocation parameter indices.
pub mod ba_index {
    /// `USB4_BA_MAX_USB3`.
    pub const MAX_USB3: u16 = 0x1;
    /// `USB4_BA_MIN_DP_AUX`.
    pub const MIN_DP_AUX: u16 = 0x2;
    /// `USB4_BA_MIN_DP_MAIN`.
    pub const MIN_DP_MAIN: u16 = 0x3;
    /// `USB4_BA_MAX_PCIE`.
    pub const MAX_PCIE: u16 = 0x4;
    /// `USB4_BA_MAX_HI`.
    pub const MAX_HI: u16 = 0x5;
}

/// One buffer-allocation entry: index in bits 15:0, value in 31:16.
#[must_use]
pub const fn ba_entry(index: u16, value: u16) -> u32 {
    index as u32 | (value as u32) << 16
}

/// What `USB4_SWITCH_OP_BUFFER_ALLOC` reported, each `None` when the
/// router did not report it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BufferAlloc {
    /// `baMaxUSB3`.
    pub max_usb3: Option<u16>,
    /// `baMinDPaux`.
    pub min_dp_aux: Option<u16>,
    /// `baMinDPmain`.
    pub min_dp_main: Option<u16>,
    /// `baMaxPCIe`.
    pub max_pcie: Option<u16>,
    /// `baMaxHI` (DMA).
    pub max_dma: Option<u16>,
}

impl BufferAlloc {
    /// Parse the first `metadata & 0xff` entries of `data`
    /// (`usb4_switch_credits_init()`), ignoring unknown indices. `None`
    /// if the length exceeds the 16 data dwords ("WARN_ON(length >
    /// ARRAY_SIZE(data))").
    #[must_use]
    pub fn parse(metadata: u32, data: &[u32; USB4_DATA_DWORDS]) -> Option<Self> {
        let length = (metadata & 0xff) as usize;
        if length > USB4_DATA_DWORDS {
            return None;
        }
        let mut ba = Self::default();
        for &w in &data[..length] {
            let value = Some((w >> 16) as u16);
            match w as u16 {
                ba_index::MAX_USB3 => ba.max_usb3 = value,
                ba_index::MIN_DP_AUX => ba.min_dp_aux = value,
                ba_index::MIN_DP_MAIN => ba.min_dp_main = value,
                ba_index::MAX_PCIE => ba.max_pcie = value,
                ba_index::MAX_HI => ba.max_dma = value,
                _ => {}
            }
        }
        Some(ba)
    }

    /// Linux's validation of the parameters against the router's
    /// adapters (`usb4_switch_credits_init()`): the host router must
    /// report `baMaxHI`; more than two lane adapters need the DP minima;
    /// a DP OUT needs `baMinDPmain`; any DP adapter `baMinDPaux`; USB3
    /// adapters `baMaxUSB3`; PCIe adapters `baMaxPCIe`.
    #[must_use]
    pub const fn valid_for(&self, f: &RouterFacts) -> bool {
        if f.host && self.max_dma.is_none() {
            return false;
        }
        let dp = self.min_dp_aux.is_some() && self.min_dp_main.is_some();
        if f.lane_adapters > 2 && !dp {
            return false;
        }
        if f.dp_out && self.min_dp_main.is_none() {
            return false;
        }
        if (f.dp_in || f.dp_out) && self.min_dp_aux.is_none() {
            return false;
        }
        if f.usb3 && self.max_usb3.is_none() {
            return false;
        }
        if f.pcie && self.max_pcie.is_none() {
            return false;
        }
        true
    }
}

/// What [`BufferAlloc::valid_for`] needs to know about a router.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RouterFacts {
    /// Is it the host router?
    pub host: bool,
    /// Number of lane adapters.
    pub lane_adapters: u8,
    /// Has a DP IN adapter.
    pub dp_in: bool,
    /// Has a DP OUT adapter.
    pub dp_out: bool,
    /// Has a USB3 adapter.
    pub usb3: bool,
    /// Has a PCIe adapter.
    pub pcie: bool,
}

/// A router's credit parameters (`struct tb_switch`'s `max_*_credits`,
/// `min_dp_*_credits`, `credit_allocation`), zero where not reported.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Credits {
    /// Buffer allocation passed validation: lane adapters use these
    /// numbers (`tb_port_use_credit_allocation()`).
    pub allocation: bool,
    /// `max_usb3_credits`.
    pub max_usb3: u16,
    /// `min_dp_aux_credits`.
    pub min_dp_aux: u16,
    /// `min_dp_main_credits`.
    pub min_dp_main: u16,
    /// `max_pcie_credits`.
    pub max_pcie: u16,
    /// `max_dma_credits`.
    pub max_dma: u16,
}

impl Credits {
    /// The credits a validated buffer allocation gives (values of zero are
    /// left at zero, as Linux only copies positive ones).
    #[must_use]
    pub fn from_alloc(ba: &BufferAlloc) -> Self {
        Self {
            allocation: true,
            max_usb3: ba.max_usb3.unwrap_or(0),
            min_dp_aux: ba.min_dp_aux.unwrap_or(0),
            min_dp_main: ba.min_dp_main.unwrap_or(0),
            max_pcie: ba.max_pcie.unwrap_or(0),
            max_dma: ba.max_dma.unwrap_or(0),
        }
    }
}

/// Which tunnels the platform allows (`tb_acpi_may_tunnel_*()`,
/// `tb_acpi_is_xdomain_allowed()`; all true without the ACPI `_OSC`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Allowed {
    /// USB3 tunnelling.
    pub usb3: bool,
    /// PCIe tunnelling.
    pub pcie: bool,
    /// DisplayPort tunnelling.
    pub dp: bool,
    /// Host-to-host (XDomain) DMA.
    pub xdomain: bool,
}

impl Allowed {
    /// Everything allowed: Linux without ACPI restrictions.
    pub const ALL: Self = Self {
        usb3: true,
        pcie: true,
        dp: true,
        xdomain: true,
    };
}

/// Default credits for a DMA tunnel (`TB_DMA_CREDITS`, the `dma_credits`
/// module parameter).
pub const TB_DMA_CREDITS: u16 = 14;
/// Minimum credits for a DMA path (`TB_MIN_DMA_CREDITS`).
pub const TB_MIN_DMA_CREDITS: u16 = 1;
/// Minimum credits for a PCIe path (`TB_MIN_PCIE_CREDITS`).
pub const TB_MIN_PCIE_CREDITS: u16 = 6;
/// Largest `initial_credits` (7 bits, `TB_MAX_CREDITS`).
pub const TB_MAX_CREDITS: u16 = 127;

/// Credits left for PCIe and DMA on a lane adapter
/// (`tb_available_credits()`): its usable credits (total minus the
/// control path's), less the DP streams that fit after reserving USB3,
/// PCIe and spare DMA credits, less USB3's. Returns `(credits, max DP
/// streams)`.
#[must_use]
pub fn available_credits(total: u16, ctl: u16, c: &Credits, allowed: Allowed) -> (u16, u16) {
    let usb3 = if allowed.usb3 {
        i32::from(c.max_usb3)
    } else {
        0
    };
    let pcie = if allowed.pcie {
        i32::from(c.max_pcie)
    } else {
        0
    };
    let spare = if allowed.xdomain {
        // min_not_zero(sw->max_dma_credits, dma_credits) + TB_MIN_DMA_CREDITS
        let dma = if c.max_dma == 0 {
            TB_DMA_CREDITS
        } else {
            c.max_dma.min(TB_DMA_CREDITS)
        };
        i32::from(dma) + i32::from(TB_MIN_DMA_CREDITS)
    } else {
        0
    };
    let mut credits = i32::from(total) - i32::from(ctl);
    let per_dp = i32::from(c.min_dp_aux) + i32::from(c.min_dp_main);
    let ndp = if allowed.dp && per_dp > 0 {
        // Linux divides into size_t: a negative numerator wraps to a huge
        // stream count, which the subtraction below then drives negative
        // and the clamp makes zero; keep the observable result (credits
        // 0) without the wrap.
        let free = credits - (usb3 + pcie + spare);
        if free < 0 { -1 } else { free / per_dp }
    } else {
        0
    };
    if ndp < 0 {
        return (0, 0);
    }
    credits -= ndp * per_dp;
    credits -= usb3;
    (
        u16::try_from(credits.max(0)).unwrap_or(u16::MAX),
        u16::try_from(ndp).unwrap_or(u16::MAX),
    )
}

/// Initial credits of a PCIe path hop (`tb_pci_init_credits()`): with
/// credit allocation on a lane adapter, `max(TB_MIN_PCIE_CREDITS,
/// min(baMaxPCIe, available))`, or `None` (`-ENOSPC`) if fewer than the
/// minimum are available; otherwise 32 on a bonded lane adapter, 16 on
/// one lane, 7 on a protocol adapter.
#[must_use]
pub fn pcie_hop_credits(lane: bool, bonded: bool, allocation: Option<(u16, u16)>) -> Option<u16> {
    match allocation {
        Some((max_pcie, available)) if lane => {
            let credits = max_pcie.min(available);
            if credits < TB_MIN_PCIE_CREDITS {
                None
            } else {
                Some(credits.max(TB_MIN_PCIE_CREDITS))
            }
        }
        _ => Some(legacy_credits(lane, bonded)),
    }
}

/// Initial credits of a USB3 path hop (`tb_usb3_init_credits()`):
/// `baMaxUSB3` with credit allocation on a lane adapter, else the
/// legacy numbers.
#[must_use]
pub const fn usb3_hop_credits(lane: bool, bonded: bool, max_usb3: Option<u16>) -> u16 {
    match max_usb3 {
        Some(v) if lane => v,
        _ => legacy_credits(lane, bonded),
    }
}

const fn legacy_credits(lane: bool, bonded: bool) -> u16 {
    if !lane {
        7
    } else if bonded {
        32
    } else {
        16
    }
}

/// USB3 bandwidth register value to Mb/s at `scale`
/// (`usb3_bw_to_mbps()`): `bw * 512 << scale` bytes per 125 µs
/// microframe, rounded to the closest Mb/s.
#[must_use]
pub const fn usb3_bw_to_mbps(bw: u32, scale: u8) -> u32 {
    let uframes = (bw as u64 * 512) << scale;
    let num = uframes * 8000;
    ((num + 500_000) / 1_000_000) as u32
}

/// Mb/s to a USB3 bandwidth register value at `scale`
/// (`mbps_to_usb3_bw()`), rounded up.
#[must_use]
pub const fn mbps_to_usb3_bw(mbps: u32, scale: u8) -> u64 {
    let uframes = mbps as u64 * 1_000_000 / 8000;
    let unit = 512u64 << scale;
    uframes.div_ceil(unit)
}

/// The smallest scale at which `max(up, down)` Mb/s fits the 12-bit
/// fields (`usb4_usb3_port_write_allocated_bandwidth()`), or `None` past
/// scale 63 (never, for any `u32` Mb/s).
#[must_use]
pub const fn usb3_scale(mbps: u32) -> Option<u8> {
    let mut scale = 0u8;
    while scale < 40 {
        if mbps_to_usb3_bw(mbps, scale) < 4096 {
            return Some(scale);
        }
        scale += 1;
    }
    None
}

/// Maximum USB3 link rate of an adapter in Mb/s
/// (`usb4_usb3_port_max_link_rate()`): 20 Gb/s if `MSLR` says so, else
/// 10 Gb/s.
#[must_use]
pub const fn usb3_max_link_rate(mslr: u32) -> u32 {
    if mslr == super::config::MSLR_20G {
        20_000
    } else {
        10_000
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn buffer_alloc_parses_linux_indices() {
        let mut data = [0u32; USB4_DATA_DWORDS];
        data[0] = ba_entry(ba_index::MAX_USB3, 109);
        data[1] = ba_entry(ba_index::MAX_PCIE, 32);
        data[2] = ba_entry(ba_index::MAX_HI, 16);
        data[3] = ba_entry(0x77, 1);
        let ba = BufferAlloc::parse(4, &data).unwrap();
        assert_eq!(ba.max_usb3, Some(109));
        assert_eq!(ba.max_pcie, Some(32));
        assert_eq!(ba.max_dma, Some(16));
        assert_eq!(ba.min_dp_aux, None);
        assert_eq!(BufferAlloc::parse(17, &data), None);
        let host = RouterFacts {
            host: true,
            lane_adapters: 2,
            usb3: true,
            pcie: true,
            ..RouterFacts::default()
        };
        assert!(ba.valid_for(&host));
        assert!(
            !BufferAlloc {
                max_dma: None,
                ..ba
            }
            .valid_for(&host)
        );
        assert!(!ba.valid_for(&RouterFacts {
            lane_adapters: 4,
            ..host
        }));
    }

    #[test]
    fn usb3_units_follow_linux() {
        // 10 Gb/s at scale 0 does not fit; the scale that does.
        let s = usb3_scale(9000).unwrap();
        assert!(mbps_to_usb3_bw(9000, s) < 4096);
        assert!(s == 0 || mbps_to_usb3_bw(9000, s - 1) >= 4096);
        // One unit at scale 0 is 512 B / 125 us = 4.096 Mb/s -> 4.
        assert_eq!(usb3_bw_to_mbps(1, 0), 4);
        assert_eq!(mbps_to_usb3_bw(4, 0), 1);
        assert_eq!(usb3_max_link_rate(1), 20_000);
        assert_eq!(usb3_max_link_rate(0), 10_000);
    }

    #[test]
    fn credits_follow_linux() {
        let c = Credits {
            allocation: true,
            max_usb3: 109,
            min_dp_aux: 1,
            min_dp_main: 18,
            max_pcie: 32,
            max_dma: 16,
        };
        // 160 total, 2 control: 158 usable; reserve 109 + 32 + (14 + 1).
        // 158 - 156 = 2 -> no DP stream fits; minus USB3 -> 49.
        assert_eq!(available_credits(160, 2, &c, Allowed::ALL), (49, 0));
        assert_eq!(pcie_hop_credits(true, false, Some((32, 49))), Some(32));
        assert_eq!(pcie_hop_credits(true, false, Some((32, 5))), None);
        assert_eq!(pcie_hop_credits(false, false, Some((32, 49))), Some(7));
        assert_eq!(pcie_hop_credits(true, true, None), Some(32));
        assert_eq!(usb3_hop_credits(true, false, Some(109)), 109);
        assert_eq!(usb3_hop_credits(true, false, None), 16);
    }

    proptest! {
        #[test]
        fn usb3_round_trip_never_loses_bandwidth(mbps in 0u32..200_000) {
            let s = usb3_scale(mbps).unwrap();
            let bw = mbps_to_usb3_bw(mbps, s);
            prop_assert!(bw < 4096);
            // Rounding up means the register never grants less than asked
            // (up to the closest-Mb/s rounding on the way back).
            prop_assert!(usb3_bw_to_mbps(bw as u32, s) + 1 >= mbps);
        }

        #[test]
        fn available_credits_never_exceed_usable(total in 0u16..1024, ctl in 0u16..8,
                                                 usb3 in 0u16..200, aux in 0u16..4, main in 0u16..40,
                                                 pcie in 0u16..64, dma in 0u16..32) {
            let c = Credits { allocation: true, max_usb3: usb3, min_dp_aux: aux, min_dp_main: main, max_pcie: pcie, max_dma: dma };
            let (credits, ndp) = available_credits(total, ctl, &c, Allowed::ALL);
            prop_assert!(i32::from(credits) <= (i32::from(total) - i32::from(ctl)).max(0));
            if aux + main == 0 { prop_assert_eq!(ndp, 0); }
        }
    }
}
