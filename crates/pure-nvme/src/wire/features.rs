//! Set Features / Get Features payloads (NVMe base spec §5.27, §5.15;
//! Linux `NVME_FEAT_*`).
//!
//! Most features are a 32-bit value in CDW11 and come back in CQE DW0.

use pure_hw::bitfield;

/// Feature Identifiers (`NVME_FEAT_*`).
pub mod fid {
    #![allow(missing_docs)]
    pub const ARBITRATION: u8 = 0x01;
    pub const POWER_MGMT: u8 = 0x02;
    pub const LBA_RANGE: u8 = 0x03;
    pub const TEMP_THRESH: u8 = 0x04;
    pub const ERR_RECOVERY: u8 = 0x05;
    pub const VOLATILE_WC: u8 = 0x06;
    pub const NUM_QUEUES: u8 = 0x07;
    pub const IRQ_COALESCE: u8 = 0x08;
    pub const IRQ_CONFIG: u8 = 0x09;
    pub const WRITE_ATOMIC: u8 = 0x0a;
    pub const ASYNC_EVENT: u8 = 0x0b;
    pub const AUTO_PST: u8 = 0x0c;
    pub const HOST_MEM_BUF: u8 = 0x0d;
    pub const TIMESTAMP: u8 = 0x0e;
    pub const KATO: u8 = 0x0f;
    pub const HCTM: u8 = 0x10;
    pub const NOPSC: u8 = 0x11;
    pub const RRL: u8 = 0x12;
    pub const PLM_CONFIG: u8 = 0x13;
    pub const PLM_WINDOW: u8 = 0x14;
    pub const HOST_BEHAVIOR: u8 = 0x16;
    pub const SANITIZE: u8 = 0x17;
    pub const FDP: u8 = 0x1d;
    pub const SW_PROGRESS: u8 = 0x80;
    pub const HOST_ID: u8 = 0x81;
    pub const RESV_MASK: u8 = 0x82;
    pub const RESV_PERSIST: u8 = 0x83;
    pub const WRITE_PROTECT: u8 = 0x84;
}

/// Get Features CDW10.SEL values.
pub mod sel {
    /// Current value.
    pub const CURRENT: u8 = 0;
    /// Default value.
    pub const DEFAULT: u8 = 1;
    /// Saved value.
    pub const SAVED: u8 = 2;
    /// Supported capabilities.
    pub const SUPPORTED: u8 = 3;
}

bitfield! {
    /// Set Features CDW10.
    pub struct SetFeaturesDw10(u32) {
        /// Feature Identifier.
        FID: [0..8],
        /// Save.
        SV: [31],
    }
}

bitfield! {
    /// Get Features CDW10.
    pub struct GetFeaturesDw10(u32) {
        /// Feature Identifier.
        FID: [0..8],
        /// Select; see [`sel`].
        SEL: [8..11],
    }
}

/// Number of Queues (FID 07h). Counts here are 1-based; the wire encoding
/// is 0's based in both halves of the dword.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NumberOfQueues {
    /// I/O submission queues (not counting the admin queue).
    pub nsq: u16,
    /// I/O completion queues.
    pub ncq: u16,
}

impl NumberOfQueues {
    /// Ask for the same number of SQs and CQs, as Linux `nvme_set_queue_count()`
    /// does: `q_count = (count - 1) | ((count - 1) << 16)`.
    #[must_use]
    pub const fn symmetric(count: u16) -> Self {
        Self {
            nsq: count,
            ncq: count,
        }
    }
    /// Encode as CDW11 (both fields 0's based). Counts of 0 encode as 0.
    #[must_use]
    pub const fn to_dword(self) -> u32 {
        (self.nsq.saturating_sub(1) as u32) | ((self.ncq.saturating_sub(1) as u32) << 16)
    }
    /// Decode from CDW11 or the completion's DW0.
    #[must_use]
    pub const fn from_dword(d: u32) -> Self {
        Self {
            nsq: (d & 0xffff) as u16 + 1,
            ncq: (d >> 16) as u16 + 1,
        }
    }
    /// The number of queue pairs usable given the controller's answer:
    /// Linux `nr_io_queues = min(result & 0xffff, result >> 16) + 1`.
    #[must_use]
    pub const fn usable_pairs(self) -> u16 {
        if self.nsq < self.ncq {
            self.nsq
        } else {
            self.ncq
        }
    }
}

bitfield! {
    /// Asynchronous Event Configuration (FID 0Bh). Bit numbers match
    /// Identify `OAES` and Linux `NVME_AEN_CFG_*`.
    pub struct AsyncEventConfig(u32) {
        /// SMART / Health Critical Warnings to report, one bit per warning.
        SMART: [0..8],
        /// Namespace Attribute Notices (`NVME_AEN_CFG_NS_ATTR`).
        NS_ATTR: [8],
        /// Firmware Activation Notices (`NVME_AEN_CFG_FW_ACT`).
        FW_ACT: [9],
        /// Telemetry Log Notices.
        TELEMETRY: [10],
        /// Asymmetric Namespace Access Change Notices (`NVME_AEN_CFG_ANA_CHANGE`).
        ANA_CHANGE: [11],
        /// Predictable Latency Event Aggregate Log Change Notices.
        PLA: [12],
        /// LBA Status Information Notices.
        LBA_STATUS: [13],
        /// Endurance Group Event Aggregate Log Change Notices.
        EG: [14],
        /// Discovery Log Page Change Notification (`NVME_AEN_CFG_DISC_CHANGE`).
        DISC_CHANGE: [31],
    }
}

impl AsyncEventConfig {
    /// The events Linux enables when the controller supports them
    /// (`NVME_AEN_SUPPORTED`, masked with Identify `OAES` in
    /// `nvme_enable_aen()`).
    pub const LINUX_SUPPORTED: u32 = (1 << 8) | (1 << 9) | (1 << 11) | (1 << 31);

    /// What Linux would enable for a controller advertising `oaes`.
    #[must_use]
    pub const fn linux_default(oaes: u32) -> Self {
        Self(oaes & Self::LINUX_SUPPORTED)
    }
}

bitfield! {
    /// Volatile Write Cache (FID 06h).
    pub struct VolatileWriteCache(u32) {
        /// Write Cache Enable.
        WCE: [0],
    }
}

bitfield! {
    /// Interrupt Coalescing (FID 08h).
    pub struct IrqCoalescing(u32) {
        /// Aggregation Threshold, 0's based.
        THR: [0..8],
        /// Aggregation Time, 100 microsecond units.
        TIME: [8..16],
    }
}

bitfield! {
    /// Interrupt Vector Configuration (FID 09h).
    pub struct IrqVectorConfig(u32) {
        /// Interrupt Vector.
        IV: [0..16],
        /// Coalescing Disable.
        CD: [16],
    }
}

bitfield! {
    /// Arbitration (FID 01h).
    pub struct Arbitration(u32) {
        /// Arbitration Burst as a power of two; 7 means no limit.
        AB: [0..3],
        /// Low Priority Weight, 0's based.
        LPW: [8..16],
        /// Medium Priority Weight, 0's based.
        MPW: [16..24],
        /// High Priority Weight, 0's based.
        HPW: [24..32],
    }
}

bitfield! {
    /// Power Management (FID 02h).
    pub struct PowerManagement(u32) {
        /// Power State.
        PS: [0..5],
        /// Workload Hint.
        WH: [5..8],
    }
}

bitfield! {
    /// Temperature Threshold (FID 04h).
    pub struct TemperatureThreshold(u32) {
        /// Temperature Threshold, kelvin.
        TMPTH: [0..16],
        /// Threshold Temperature Select (0 composite, 1..8 sensors).
        TMPSEL: [16..20],
        /// Threshold Type Select: 0 over, 1 under.
        THSEL: [20..22],
    }
}

bitfield! {
    /// Host Memory Buffer (FID 0Dh) CDW11. CDW12..15 carry HSIZE, HMDLLA,
    /// HMDLUA and HMDLEC (`nvme_set_host_mem()`).
    pub struct HostMemoryBuffer(u32) {
        /// Enable Host Memory.
        EHM: [0],
        /// Memory Return.
        MR: [1],
    }
}

bitfield! {
    /// Error Recovery (FID 05h).
    pub struct ErrorRecovery(u32) {
        /// Time Limited Error Recovery, 100 ms units.
        TLER: [0..16],
        /// Deallocated or Unwritten Logical Block Error Enable.
        DULBE: [16],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_queue_count_encoding() {
        // nvme_set_queue_count(ctrl, 8): q_count = 7 | 7 << 16
        assert_eq!(NumberOfQueues::symmetric(8).to_dword(), 0x0007_0007);
        let r = NumberOfQueues::from_dword(0x0003_0007);
        assert_eq!(r, NumberOfQueues { nsq: 8, ncq: 4 });
        assert_eq!(r.usable_pairs(), 4);
    }

    #[test]
    fn aen_default() {
        let oaes = 0x100 | 0x200 | 0x400;
        assert_eq!(AsyncEventConfig::linux_default(oaes).raw(), 0x300);
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn queues_roundtrip(nsq in 1u16..=0xffff, ncq in 1u16..=0xffff) {
            let q = NumberOfQueues { nsq, ncq };
            prop_assert_eq!(NumberOfQueues::from_dword(q.to_dword()), q);
            prop_assert_eq!(q.usable_pairs(), nsq.min(ncq));
        }
    }
}
