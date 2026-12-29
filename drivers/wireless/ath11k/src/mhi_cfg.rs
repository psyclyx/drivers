//! The MHI controller tables (`ath11k/mhi.c`, `ath12k/wifi7/mhi.c`, `cnss2/pci.c`) as
//! `mhi::ControllerConfig` consts, and the controller parameters
//! `ath11k_mhi_register()` sets (`fbc_download`, `sbl_size`, `seg_len`,
//! `rddm_size`, the DMA window, `MHI_TIMEOUT_DEFAULT_MS`).

use mhi::image::{FbcSplit, fbc_split, fbc_split_tme};
use mhi::{ChannelConfig, ControllerConfig, DbMode, Dir, ErType, EventConfig, FwLoad};

use crate::quirks::{Chip, MhiTable};

/// The QRTR uplink channel number.
pub const IPCR_UL: u32 = 20;
/// The QRTR downlink channel number.
pub const IPCR_DL: u32 = 21;
/// `SZ_512K`: `sbl_size` and `seg_len`.
pub const SZ_512K: u32 = 512 * 1024;
/// `RDDM_DUMP_SIZE` (ath11k; per chip in [`Chip::rddm_size`]).
pub const RDDM_DUMP_SIZE: usize = 0x42_0000;
/// `ATH11K_PCI_DMA_MASK` (36 bits): the device's DMA window.
pub const DMA_MASK: u64 = (1 << 36) - 1;

const fn ipcr(num: u32, dir: Dir, elements: u32, ee_mask: u32) -> ChannelConfig {
    ChannelConfig {
        num,
        name: "IPCR",
        num_elements: elements,
        event_ring: 1,
        dir,
        ee_mask,
        pollcfg: 0,
        doorbell: DbMode::Disable,
        ..ChannelConfig::DEFAULT
    }
}

/// The two event rings every table has: control (irq 1) and data (irq 2).
const EVENTS: [EventConfig; 2] = [
    EventConfig {
        num_elements: 32,
        irq_moderation_ms: 0,
        irq: 1,
        mode: DbMode::Disable,
        data_type: ErType::Ctrl,
        ..EventConfig::DEFAULT
    },
    EventConfig {
        num_elements: 256,
        irq_moderation_ms: 1,
        irq: 2,
        mode: DbMode::Disable,
        data_type: ErType::Data,
        ..EventConfig::DEFAULT
    },
];

const CH_QCA6390: [ChannelConfig; 2] = [
    ipcr(IPCR_UL, Dir::ToDevice, 64, 0x4),
    ipcr(IPCR_DL, Dir::FromDevice, 64, 0x4),
];
const CH_QCN9074: [ChannelConfig; 2] = [
    ipcr(IPCR_UL, Dir::ToDevice, 32, 0x14),
    ipcr(IPCR_DL, Dir::FromDevice, 32, 0x14),
];
const CH_QCN9274: [ChannelConfig; 2] = [
    ipcr(IPCR_UL, Dir::ToDevice, 32, 0x4),
    ipcr(IPCR_DL, Dir::FromDevice, 32, 0x4),
];

/// `ath11k_mhi_config_qca6390`.
pub static QCA6390: ControllerConfig = ControllerConfig {
    max_channels: 128,
    timeout_ms: 2000,
    ready_timeout_ms: None,
    buf_len: 8192,
    m2_no_db: false,
    channels: &CH_QCA6390,
    events: &EVENTS,
};

/// `ath11k_mhi_config_qcn9074`.
pub static QCN9074: ControllerConfig = ControllerConfig {
    max_channels: 30,
    timeout_ms: 10000,
    ready_timeout_ms: None,
    buf_len: 0,
    m2_no_db: false,
    channels: &CH_QCN9074,
    events: &EVENTS,
};

/// `ath12k_wifi7_mhi_config_wcn7850`.
pub static WCN7850: ControllerConfig = ControllerConfig {
    max_channels: 128,
    timeout_ms: 2000,
    ready_timeout_ms: None,
    buf_len: 8192,
    m2_no_db: false,
    channels: &CH_QCA6390,
    events: &EVENTS,
};

/// `ath12k_wifi7_mhi_config_qcn9274`.
pub static QCN9274: ControllerConfig = ControllerConfig {
    max_channels: 30,
    timeout_ms: 10000,
    ready_timeout_ms: None,
    buf_len: 0,
    m2_no_db: false,
    channels: &CH_QCN9274,
    events: &EVENTS,
};

/// The two event rings of `cnss_mhi_events`: the data ring unmoderated.
const EVENTS_PEACH: [EventConfig; 2] = [
    EVENTS[0],
    EventConfig {
        irq_moderation_ms: 0,
        ..EVENTS[1]
    },
];

/// `cnss_mhi_config_no_diag` (`cnss2/pci.c`) without
/// `CONFIG_MHI_SATELLITE`: 32 channels, the QRTR pair and the control and
/// data event rings. The `LOOPBACK` test channels, the bandwidth-scale
/// event ring and the audio processor's satellite channels (50, 51, 70,
/// 71) and event ring are left out. `CONFIG_MHI_BUF_LEN` is the bounce
/// buffer of a client this driver does not have.
pub static PEACH: ControllerConfig = ControllerConfig {
    max_channels: 32,
    timeout_ms: 10000,
    ready_timeout_ms: None,
    buf_len: 0,
    m2_no_db: true,
    channels: &CH_QCA6390,
    events: &EVENTS_PEACH,
};

/// The table for a chip.
#[must_use]
pub const fn table(t: MhiTable) -> &'static ControllerConfig {
    match t {
        MhiTable::Qca6390 => &QCA6390,
        MhiTable::Qcn9074 => &QCN9074,
        MhiTable::Wcn7850 => &WCN7850,
        MhiTable::Qcn9274 => &QCN9274,
        MhiTable::Peach => &PEACH,
    }
}

/// `ath11k_mhi_register()` + `ath11k_mhi_start()`: the MHI parameters for
/// `chip`'s table on a BAR of `reg_len` bytes: FBC download (BHI SBL of up
/// to 512 KiB, then BHIe in 512 KiB segments), RDDM collection, a 36-bit
/// DMA window, and `MHI_TIMEOUT_DEFAULT_MS` for every wait.
#[must_use]
pub const fn mhi_config(table: MhiTable, timeout_ms: u32, reg_len: usize) -> mhi::Config {
    let t = self::table(table);
    let mut c = mhi::Config::new(t, reg_len);
    c.fw_load = FwLoad::Fbc;
    c.sbl_size = SZ_512K;
    c.seg_len = SZ_512K;
    c.iova_start = 0;
    c.iova_stop = DMA_MASK;
    c.rddm = true;
    c.timeouts = mhi::host::Timeouts::from_ms(timeout_ms, None);
    c
}

/// `mhi_fw_load_handler()` for `table`: where the firmware file splits into
/// the SBL and the BHIe image. Peach has a TME image (`cnss_is_tme_supported()`).
/// `None` for a TME file too short to hold both.
#[must_use]
pub fn fw_split(table: MhiTable, fw: &[u8]) -> Option<FbcSplit> {
    match table {
        MhiTable::Peach => fbc_split_tme(fw, SZ_512K as usize),
        _ => Some(fbc_split(fw, SZ_512K as usize)),
    }
}

/// The parameters for a chip row.
#[must_use]
pub const fn for_chip(chip: &Chip, reg_len: usize) -> mhi::Config {
    mhi_config(chip.mhi, chip.mhi_timeout_ms, reg_len)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn peach_table_validates() {
        table(MhiTable::Peach).validate().unwrap();
        let c = PEACH.channel(IPCR_UL).unwrap();
        assert_eq!((c.num_elements, c.event_ring, c.ee_mask), (64, 1, 0x4));
    }

    /// `cnss_mhi_config_no_diag`: `.m2_no_db = true`; mainline ath11k and
    /// ath12k leave it out.
    #[test]
    fn only_peach_holds_doorbells_in_m2() {
        assert!(PEACH.m2_no_db);
        assert!(!QCA6390.m2_no_db && !WCN7850.m2_no_db && !QCN9274.m2_no_db);
    }

    #[test]
    fn peach_firmware_splits_without_a_second_elf_header() {
        let mut fw = std::vec![0u8; SZ_512K as usize + 16];
        let at = |t, fw: &[u8]| fw_split(t, fw).map(|s| s.amss_offset);
        assert_eq!(at(MhiTable::Peach, &fw), Some(SZ_512K as usize));
        assert_eq!(at(MhiTable::Wcn7850, &fw), Some(0));
        fw.truncate(SZ_512K as usize);
        assert_eq!(at(MhiTable::Peach, &fw), None);
    }

    #[test]
    fn tables_validate() {
        for t in [
            MhiTable::Qca6390,
            MhiTable::Qcn9074,
            MhiTable::Wcn7850,
            MhiTable::Qcn9274,
        ] {
            table(t).validate().unwrap();
        }
    }
}
