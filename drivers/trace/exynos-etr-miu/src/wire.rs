//! linux: f_etr_miu.c, etr_miu_configure_trb and descriptor tables.
use crate::{Invalid, Result, Unsupported};
use hw::BusAddr;
use usb::{
    Speed,
    wire::ch9::{DIR_IN, EndpointDescriptor, InterfaceDescriptor, SsEndpointCompanion},
};

/// ETR_MIU_TRANSFER_SIZE, one data TRB.
pub const TRANSFER: u32 = 64 * 1024;
/// A normal hardware-owned, chained TRB.
pub const DATA_TRB_CTRL: u32 = 0x15;
/// A hardware-owned link TRB.
pub const LINK_TRB_CTRL: u32 = 0x81;
/// USB descriptor bytes at full and high speeds.
pub const USB2_BYTES: usize = InterfaceDescriptor::SIZE * 2 + EndpointDescriptor::SIZE;
/// USB descriptor bytes including the SuperSpeed companion.
pub const USB3_BYTES: usize = USB2_BYTES + SsEndpointCompanion::SIZE;
/// MIU apertures in the USB controller's bus address space.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ports {
    /// Read port for trace data.
    pub data: BusAddr,
    /// Two 16-byte TRBs exposed by the ROM.
    pub descriptors: BusAddr,
}

impl Ports {
    /// Fixed GS101-compatible MIU ports. The ETR writes through
    /// a different bus window supplied by the platform.
    pub const GS101: Self = Self {
        data: BusAddr(0x0018_0000_0000),
        descriptors: BusAddr(0x0018_8000_0000),
    };
    /// Prepare the complete two-entry loop without touching hardware.
    pub fn words(self) -> Result<[u32; 8]> {
        let data = self.data.0;
        let rom = self.descriptors.0;
        if data & 3 != 0
            || rom & 15 != 0
            || data
                .checked_add(u64::from(TRANSFER))
                .is_none_or(|end| rom < end && rom >= data)
            || rom
                .checked_add(32)
                .is_none_or(|end| data < end && data >= rom)
        {
            return Err(Invalid::Port.into());
        }
        Ok([
            data as u32,
            (data >> 32) as u32,
            TRANSFER,
            DATA_TRB_CTRL,
            rom as u32,
            (rom >> 32) as u32,
            0,
            LINK_TRB_CTRL,
        ])
    }
}
/// Composite USB function assignment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Function {
    /// Interface number allocated by the gadget.
    pub interface: u8,
    /// Logical IN endpoint number between 1 and 15.
    pub endpoint: u8,
}

/// An externally owned DWC3 bulk IN chain with no streams or bursts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Link {
    /// Physical endpoint number.
    pub physical: u8,
    /// Bytes per packet at the negotiated speed.
    pub max_packet: u16,
    /// Descriptor ROM for StartTransfer.
    pub descriptors: BusAddr,
}

impl Function {
    pub(crate) fn validate(self) -> Result<()> {
        if !(1..=15).contains(&self.endpoint) {
            return Err(Invalid::Endpoint.into());
        }
        Ok(())
    }
    /// Select the endpoint descriptor for the current bus speed.
    pub fn endpoint(self, speed: Speed) -> Result<EndpointDescriptor> {
        self.validate()?;
        EndpointDescriptor::bulk(speed, DIR_IN | self.endpoint).ok_or(Unsupported::LowSpeed.into())
    }
    /// Construct the gadget endpoint handoff, validated before any I/O.
    pub fn link(self, speed: Speed, ports: Ports) -> Result<Link> {
        ports.words()?;
        let ep = self.endpoint(speed)?;
        Ok(Link {
            physical: ep.number() * 2 + 1,
            max_packet: ep.max_packet_size,
            descriptors: ports.descriptors,
        })
    }
    /// Encode the idle interface, active interface and its endpoint.
    /// Return the number of bytes written. A short buffer stays intact.
    pub fn descriptors(self, speed: Speed, out: &mut [u8]) -> Result<usize> {
        let ep = self.endpoint(speed)?;
        let n = if speed.is_superspeed() {
            USB3_BYTES
        } else {
            USB2_BYTES
        };
        let buf = out.get_mut(..n).ok_or(Invalid::Output)?;
        let mut interface = InterfaceDescriptor {
            interface_number: self.interface,
            alternate_setting: 0,
            num_endpoints: 0,
            class: 0xff,
            sub_class: 0x56,
            protocol: 1,
            interface: 0,
        };
        let size = InterfaceDescriptor::SIZE;
        buf[..size].copy_from_slice(&interface.to_bytes());
        interface.alternate_setting = 1;
        interface.num_endpoints = 1;
        buf[size..2 * size].copy_from_slice(&interface.to_bytes());
        buf[2 * size..USB2_BYTES].copy_from_slice(&ep.to_bytes());
        if speed.is_superspeed() {
            buf[USB2_BYTES..].copy_from_slice(&SsEndpointCompanion::default().to_bytes());
        }
        Ok(n)
    }
}
