//! Management messages and Bluetooth LE credit-based channel offload.
use super::{Item, string, text};
use binary32::Binary32;
use core::ffi::CStr;
use flatbuffers::{Builder, Error, Field, Offset, Result, Table};

/// Runtime capabilities and power estimates.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct HubInfo<'a> {
    /// Hub name.
    pub name: Option<&'a CStr>,
    /// Vendor.
    pub vendor: Option<&'a CStr>,
    /// Toolchain.
    pub toolchain: Option<&'a CStr>,
    /// Legacy platform version.
    pub platform_version: u32,
    /// Toolchain version.
    pub toolchain_version: u32,
    /// Peak execution rate.
    pub peak_mips: Binary32,
    /// Stopped power.
    pub stopped_power: Binary32,
    /// Sleep power.
    pub sleep_power: Binary32,
    /// Peak power.
    pub peak_power: Binary32,
    /// Maximum regular nanoapp payload.
    pub max_message: u32,
    /// CHRE platform ID.
    pub platform_id: u64,
    /// CHRE version.
    pub version: u32,
    /// Reliable delivery supported.
    pub reliable: bool,
}
impl<'a> Item<'a> for HubInfo<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            name: string(t, 0)?,
            vendor: string(t, 1)?,
            toolchain: string(t, 2)?,
            platform_version: t.scalar(3, 0)?,
            toolchain_version: t.scalar(4, 0)?,
            peak_mips: Binary32::from_bits(t.scalar(5, 0)?),
            stopped_power: Binary32::from_bits(t.scalar(6, 0)?),
            sleep_power: Binary32::from_bits(t.scalar(7, 0)?),
            peak_power: Binary32::from_bits(t.scalar(8, 0)?),
            max_message: t.scalar(9, 0)?,
            platform_id: t.scalar(10, 0)?,
            version: t.scalar(11, 0)?,
            reliable: t.scalar(12, false)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let name = text(b, self.name)?;
        let vendor = text(b, self.vendor)?;
        let toolchain = text(b, self.toolchain)?;
        b.table(&[
            name.into(),
            vendor.into(),
            toolchain.into(),
            Field::U32(self.platform_version).when(self.platform_version != 0),
            Field::U32(self.toolchain_version).when(self.toolchain_version != 0),
            Field::U32(self.peak_mips.to_bits()).when(self.peak_mips.to_bits() != 0),
            Field::U32(self.stopped_power.to_bits()).when(self.stopped_power.to_bits() != 0),
            Field::U32(self.sleep_power.to_bits()).when(self.sleep_power.to_bits() != 0),
            Field::U32(self.peak_power.to_bits()).when(self.peak_power.to_bits() != 0),
            Field::U32(self.max_message).when(self.max_message != 0),
            Field::U64(self.platform_id).when(self.platform_id != 0),
            Field::U32(self.version).when(self.version != 0),
            Field::Bool(self.reliable).when(self.reliable),
        ])
    }
}

/// End of a debug dump.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DumpResult {
    /// Hub completed the dump.
    pub success: bool,
    /// Number of data messages.
    pub count: u32,
}
impl<'a> Item<'a> for DumpResult {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            success: t.scalar(0, false)?,
            count: t.scalar(1, 0)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        b.table(&[
            Field::Bool(self.success).when(self.success),
            Field::U32(self.count).when(self.count != 0),
        ])
    }
}

/// Setting change selector. Unknown values retain the wire byte.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct Setting(pub u8);
impl Setting {
    /// Location availability.
    pub const LOCATION: Self = Self(0);
    /// Wi-Fi availability.
    pub const WIFI: Self = Self(1);
    /// Airplane mode.
    pub const AIRPLANE_MODE: Self = Self(2);
    /// Microphone availability.
    pub const MICROPHONE: Self = Self(3);
    /// Bluetooth LE availability.
    pub const BLE: Self = Self(4);
}

/// Host setting change.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Change {
    /// Changed setting.
    pub setting: Setting,
    /// New state.
    pub enabled: bool,
}
impl<'a> Item<'a> for Change {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            setting: Setting(t.scalar(0, 0)?),
            enabled: t.scalar(1, false)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        b.table(&[
            Field::U8(self.setting.0).when(self.setting.0 != 0),
            Field::Bool(self.enabled).when(self.enabled),
        ])
    }
}

/// Version two packed logs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Logs<'a> {
    /// Raw record stream.
    pub data: &'a [u8],
    /// Cumulative drop count.
    pub dropped: u32,
}
impl<'a> Item<'a> for Logs<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            data: t.bytes(0)?.unwrap_or_default(),
            dropped: t.scalar(1, 0)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let data = b.bytes(self.data)?;
        b.table(&[
            data.into(),
            Field::U32(self.dropped).when(self.dropped != 0),
        ])
    }
}

/// Legacy host endpoint type. Unknown values retain the wire byte.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct HostKind(pub u8);
impl HostKind {
    /// Framework.
    pub const FRAMEWORK: Self = Self(0);
    /// Host application.
    pub const APP: Self = Self(1);
    /// Native process.
    pub const NATIVE: Self = Self(2);
    /// First vendor type.
    pub const VENDOR_START: Self = Self(0x80);
}

/// Host endpoint connection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Connected<'a> {
    /// Host endpoint.
    pub endpoint: u16,
    /// Endpoint type.
    pub kind: HostKind,
    /// Optional package name.
    pub package: Option<&'a CStr>,
    /// Optional attribution tag.
    pub attribution: Option<&'a CStr>,
}
impl<'a> Item<'a> for Connected<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            endpoint: t.scalar(0, 0)?,
            kind: HostKind(t.scalar(1, 0)?),
            package: string(t, 2)?,
            attribution: string(t, 3)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let package = text(b, self.package)?;
        let attribution = text(b, self.attribution)?;
        b.table(&[
            Field::U16(self.endpoint).when(self.endpoint != 0),
            Field::U8(self.kind.0).when(self.kind.0 != 0),
            package.into(),
            attribution.into(),
        ])
    }
}

/// Single encoded metric.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Metric<'a> {
    /// Metric identifier.
    pub id: u32,
    /// Encoded metric bytes.
    pub data: &'a [u8],
}
impl<'a> Item<'a> for Metric<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            id: t.scalar(0, 0)?,
            data: t.bytes(1)?.unwrap_or_default(),
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let data = b.bytes(self.data)?;
        b.table(&[Field::U32(self.id).when(self.id != 0), data.into()])
    }
}

/// Delivery error code from chre/common.h. Unknown values retain the wire byte.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct Code(pub u8);
impl Code {
    /// Delivered.
    pub const OK: Self = Self(0);
    /// Unspecified failure.
    pub const FAILURE: Self = Self(1);
    /// Malformed argument.
    pub const INVALID_ARGUMENT: Self = Self(2);
    /// Busy.
    pub const BUSY: Self = Self(3);
    /// No memory.
    pub const NO_MEMORY: Self = Self(4);
    /// Unsupported request.
    pub const UNSUPPORTED: Self = Self(5);
    /// Timed out.
    pub const TIMEOUT: Self = Self(6);
    /// Function disabled.
    pub const DISABLED: Self = Self(7);
    /// Rate limit.
    pub const RATE_LIMIT: Self = Self(8);
    /// Restricted to another client.
    pub const OTHER_CLIENT: Self = Self(9);
    /// Obsolete request.
    pub const OBSOLETE: Self = Self(10);
    /// Transient failure, eligible for redelivery.
    pub const TRANSIENT: Self = Self(11);
    /// Insufficient permissions.
    pub const PERMISSION_DENIED: Self = Self(12);
    /// Missing destination.
    pub const DESTINATION_NOT_FOUND: Self = Self(13);
}

/// MessageDeliveryStatus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Delivery {
    /// Reliable message sequence number.
    pub sequence: u32,
    /// Raw status byte.
    pub code: Code,
}
impl<'a> Item<'a> for Delivery {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            sequence: t.scalar(0, 0)?,
            code: Code(t.scalar(1, 0)?),
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        b.table(&[
            Field::U32(self.sequence).when(self.sequence != 0),
            Field::U8(self.code.0).when(self.code.0 != 0),
        ])
    }
}

/// LE L2CAP credit-based channel parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LeCoc {
    /// Local channel identifier.
    pub local_cid: i32,
    /// Peer channel identifier.
    pub remote_cid: i32,
    /// Protocol and service multiplexer.
    pub psm: i32,
    /// Local maximum transfer unit.
    pub local_mtu: i32,
    /// Remote maximum transfer unit.
    pub remote_mtu: i32,
    /// Local maximum PDU payload.
    pub local_mps: i32,
    /// Remote maximum PDU payload.
    pub remote_mps: i32,
    /// Initial receive credits.
    pub receive_credits: i32,
    /// Initial transmit credits.
    pub transmit_credits: i32,
}
impl<'a> Item<'a> for LeCoc {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            local_cid: t.scalar(0, 0)?,
            remote_cid: t.scalar(1, 0)?,
            psm: t.scalar(2, 0)?,
            local_mtu: t.scalar(3, 0)?,
            remote_mtu: t.scalar(4, 0)?,
            local_mps: t.scalar(5, 0)?,
            remote_mps: t.scalar(6, 0)?,
            receive_credits: t.scalar(7, 0)?,
            transmit_credits: t.scalar(8, 0)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        b.table(&[
            Field::I32(self.local_cid).when(self.local_cid != 0),
            Field::I32(self.remote_cid).when(self.remote_cid != 0),
            Field::I32(self.psm).when(self.psm != 0),
            Field::I32(self.local_mtu).when(self.local_mtu != 0),
            Field::I32(self.remote_mtu).when(self.remote_mtu != 0),
            Field::I32(self.local_mps).when(self.local_mps != 0),
            Field::I32(self.remote_mps).when(self.remote_mps != 0),
            Field::I32(self.receive_credits).when(self.receive_credits != 0),
            Field::I32(self.transmit_credits).when(self.transmit_credits != 0),
        ])
    }
}

/// Open a Bluetooth socket in the offload domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Socket<'a> {
    /// Host-provided socket identifier.
    pub id: i64,
    /// Socket name as transmitted by the host.
    pub name: &'a [u8],
    /// ACL connection handle.
    pub acl: i32,
    /// LE channel information.
    pub channel: LeCoc,
    /// Destination hub.
    pub hub: i64,
    /// Destination endpoint.
    pub endpoint: i64,
}
impl<'a> Item<'a> for Socket<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        if t.scalar(3, 0u8)? != 1 {
            return Err(Error::Identifier);
        }
        Ok(Self {
            id: t.scalar(0, 0)?,
            name: t.bytes(1)?.unwrap_or_default(),
            acl: t.scalar(2, 0)?,
            channel: LeCoc::read(t.required_table(4)?)?,
            hub: t.scalar(5, 0)?,
            endpoint: t.scalar(6, 0)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let name = b.bytes(self.name)?;
        let channel = self.channel.write(b)?;
        b.table(&[
            Field::I64(self.id),
            name.into(),
            Field::I32(self.acl),
            Field::U8(1),
            channel.into(),
            Field::I64(self.hub),
            Field::I64(self.endpoint),
        ])
    }
}
/// Socket open acknowledgement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SocketResult<'a> {
    /// Host socket identifier.
    pub id: i64,
    /// Zero on success.
    pub status: u8,
    /// Optional diagnostic reason.
    pub reason: Option<&'a CStr>,
}
impl<'a> Item<'a> for SocketResult<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            id: t.scalar(0, 0)?,
            status: t.scalar(1, 0)?,
            reason: string(t, 2)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let reason = text(b, self.reason)?;
        b.table(&[
            Field::I64(self.id).when(self.id != 0),
            Field::U8(self.status).when(self.status != 0),
            reason.into(),
        ])
    }
}

/// Hub request to close an offloaded socket.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CloseSocket<'a> {
    /// Host socket identifier.
    pub id: i64,
    /// Optional diagnostic reason.
    pub reason: Option<&'a CStr>,
}
impl<'a> Item<'a> for CloseSocket<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            id: t.scalar(0, 0)?,
            reason: string(t, 1)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let reason = text(b, self.reason)?;
        b.table(&[Field::I64(self.id).when(self.id != 0), reason.into()])
    }
}
