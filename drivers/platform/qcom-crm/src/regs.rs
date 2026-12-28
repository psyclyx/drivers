//! Register layouts. linux: crm-v2.c, the version 3 descriptions.
use hw::Reg;

/// Bits of the first parameter word, and the second for `nodes`.
/// linux: CRM_CFG_PARAM_1, CRM_CFG_PARAM_2.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Parameters {
    /// Resources by kind: levels, bandwidth nodes, pass-through nodes.
    pub resources: [u8; 3],
    /// Software clients.
    pub software: u8,
    /// Hardware clients.
    pub hardware: u8,
    /// Vote channels of a hardware client.
    pub channels: u8,
    /// Power states of a hardware client.
    pub states: u8,
}
impl Parameters {
    /// Decode both words.
    #[must_use]
    pub const fn decode(a: u32, b: u32) -> Self {
        const fn field(v: u32, low: u32, bits: u32) -> u8 {
            (v >> low & ((1 << bits) - 1)) as u8
        }
        Self {
            resources: [field(a, 6, 4), field(b, 26, 5), field(a, 26, 5)],
            software: field(a, 18, 5),
            hardware: field(a, 14, 4),
            channels: field(a, 4, 2),
            states: field(a, 0, 4),
        }
    }
}

/// Registers of the common window.
pub mod common {
    use hw::Reg;
    /// Hardware version.
    pub const VERSION: Reg<u32> = Reg::new(0);
    /// First parameter word.
    pub const PARAM_1: Reg<u32> = Reg::new(4);
    /// Second parameter word.
    pub const PARAM_2: Reg<u32> = Reg::new(8);
    /// Not zero while the block runs.
    pub const ENABLE: Reg<u32> = Reg::new(0xc);
}

/// Channel registers of a hardware client.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Channel {
    /// The channel the hardware follows. linux: CHN_BUSY.
    Busy,
    /// The channel it shall follow. linux: CHN_UPDATE.
    Update,
    /// Switching policy. linux: CHN_BEHAVE.
    Behave,
}
/// Completion registers of a software client.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Irq {
    /// The vote holds.
    Status,
    /// Write 1 to clear it.
    Clear,
    /// Raise the interrupt line.
    Enable,
}

/// Where one kind of block keeps its registers. Arrays go by kind of
/// resource: level, bandwidth, pass-through bandwidth.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Distance between clients. linux: DRV_DISTANCE.
    pub client: usize,
    /// Power states there is room for.
    pub states: u8,
    /// Resources there is room for.
    pub room: [u8; 3],
    /// First vote of a hardware client. linux: PWR_ST0.
    pub hardware: [usize; 3],
    /// Distance between resources of a hardware client.
    pub resource: usize,
    /// [`Channel`] registers.
    pub channel: usize,
    /// First vote of a software client. linux: DRV_BASE + PWR_ST0.
    pub software: [usize; 3],
    /// First [`Irq`] register. linux: DRV_BASE + IRQ_STATUS.
    pub irq: [usize; 3],
    /// Applies pass-through votes. linux: CRMB_PT_TRIGGER.
    pub trigger: usize,
    /// Current level of the first clock domain. linux: CURR_PERF_OL.
    pub level: usize,
    /// Distance between clock domains there.
    pub domain: usize,
}
/// Distance between resources of a software client, by kind.
const STEP: [usize; 3] = [0x20, 0x10, 0x10];
impl Layout {
    /// linux: cam_crm_desc_v3.
    pub const CAMERA: Self = Self {
        client: 0x29c,
        states: 2,
        room: [8, 2, 1],
        hardware: [0, 0xa0, 0xc8],
        resource: 0x14,
        channel: 0xdc,
        software: [0x11c, 0x21c, 0x23c],
        irq: [0x12c, 0x24c, 0x25c],
        trigger: 0x26c,
        level: 0x6c,
        domain: 0x210,
    };
    /// linux: disp_crm_desc_v3.
    pub const DISPLAY: Self = Self {
        client: 0x1000,
        states: 2,
        room: [1, 1, 6],
        hardware: [0, 0x14, 0x28],
        resource: 0x14,
        channel: 0xa0,
        software: [0xe0, 0x100, 0x110],
        irq: [0xf0, 0x170, 0x180],
        trigger: 0x1e0,
        level: 0x18,
        domain: 0x268,
    };
    /// linux: pcie_crm_desc_v3.
    pub const PCIE: Self = Self {
        client: 0x1000,
        states: 5,
        room: [2, 2, 16],
        hardware: [0, 0x58, 0xb0],
        resource: 0x2c,
        channel: 0x370,
        software: [0x3b0, 0x3f0, 0x410],
        irq: [0x3c0, 0x510, 0x520],
        trigger: 0x620,
        level: 0x24,
        domain: 0x2b0,
    };
    /// Vote of a hardware client on channel 0 or 1.
    #[inline]
    #[must_use]
    pub const fn hardware(
        &self,
        client: u8,
        channel: usize,
        kind: usize,
        index: u8,
        state: u8,
    ) -> Reg<u32> {
        Reg::new(
            client as usize * self.client
                + self.hardware[kind]
                + index as usize * self.resource
                + (channel * self.states as usize + state as usize) * 4,
        )
    }
    /// Channel register of a hardware client.
    #[inline]
    #[must_use]
    pub const fn channel(&self, client: u8, r: Channel) -> Reg<u32> {
        Reg::new(client as usize * self.client + self.channel + r as usize * 4)
    }
    /// Vote of a software client.
    #[inline]
    #[must_use]
    pub const fn software(&self, client: u8, kind: usize, index: u8, state: u8) -> Reg<u32> {
        Reg::new(
            client as usize * self.client
                + self.software[kind]
                + index as usize * STEP[kind]
                + state as usize * 4,
        )
    }
    /// Completion register of a software client.
    #[inline]
    #[must_use]
    pub const fn irq(&self, client: u8, kind: usize, index: u8, r: Irq) -> Reg<u32> {
        Reg::new(
            client as usize * self.client
                + self.irq[kind]
                + index as usize * STEP[kind]
                + r as usize * 4,
        )
    }
    /// Pass-through trigger of a software client.
    #[inline]
    #[must_use]
    pub const fn trigger(&self, client: u8) -> Reg<u32> {
        Reg::new(client as usize * self.client + self.trigger)
    }
}
/// Ask for a completion. Bandwidth votes only. linux: BW_VOTE_RESP_REQ.
pub const RESPOND: u32 = 1 << 31;
/// Highest level. linux: PERF_OL_VALUE_BITS.
pub const LEVEL: u32 = 7;
