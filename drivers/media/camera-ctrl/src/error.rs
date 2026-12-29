//! Validation, scheduling, transport and response errors.
hw::errors! {
    /// Bounded polls.
    pub enum Wait{
        /// A masked register comparison.
        Value(u32)=>"camera register {:#x}",
    }
    /// Invalid input or operation.
    pub enum Invalid{
        /// Invalid bus target or clock limit.
        Target=>"invalid camera control target",
        /// Requested operation unavailable in this state.
        State=>"invalid camera control state",
        /// Transfer cannot address this offset.
        Offset(u32)=>"invalid camera register {:#x}",
        /// Word width or mask cannot encode a value.
        Value(u32)=>"invalid camera register value {:#x}",
        /// Zero or overflowing transfer length.
        Length(usize)=>"invalid camera transfer length {}",
        /// Caller storage is too small.
        Buffers{output:usize,scratch:usize}=>"camera requires {output} output bytes and {scratch} staging bytes",
        /// Zero or stale request ID.
        Frame(u64)=>"invalid camera frame {}",
        /// Unconsumed update occupies the selected request slot.
        Occupied(u64)=>"camera frame {} still pending",
        /// A poll interval is zero or a programmed pause cannot fit.
        Interval=>"invalid camera timing interval",
        /// Sensor geometry, timing, lane configuration or operating limits.
        Mode=>"invalid camera sensor mode",
        /// The integration interval would violate the sensor's frame margin.
        Exposure=>"invalid camera integration interval",
        /// An analogue or digital multiplier falls outside its specified range.
        Gain=>"invalid camera gain",
        /// This setup write could enable streaming or leave a hold active.
        Script(usize)=>"invalid camera setup entry {}",
        /// A power step lacks a release, has the wrong order or names an absent output.
        Power(usize)=>"invalid camera power entry {}",
        /// Invalid actuator encoding or step limit.
        Motor=>"invalid voice coil profile",
        /// Focus code exceeds the allowed travel.
        Position(u16)=>"invalid focus position {}",
    }
    /// Protocol restrictions.
    pub enum Unsupported{
        /// SPI range device with an unrecognized revision.
        RangeRevision(u8)=>"unsupported range sensor revision {:#x}",
        /// Unexpected ULD block identity, count or encoding at this offset.
        RangeBlock{offset:usize,header:u32}=>"unrecognized ranging block {header:#x} at byte {offset}",
        /// The selected chip does not implement this operation.
        Control=>"camera sensor control unavailable",
        /// An operation in this list cannot be issued by a hardware sequencer.
        Sequence(usize)=>"camera command {} requires software",
        /// A write was requested on a read-only client.
        ReadOnly=>"read-only camera target",
        /// The SPI framing reserves an address bit.
        SpiWidth=>"SPI address must be 8 or 16 bits",
    }
    /// Transfer and identification errors.
    pub enum Fault{
        /// Device error code in the ranging status word.
        RangeStatus(u8)=>"range sensor status {:#x}",
        /// Ranging data changed during acquisition, or no complete result.
        RangeFrame=>"inconsistent ranging frame",
        /// More reported targets than fit in the selected result format.
        RangeCount{zone:usize,count:u8}=>"range zone {zone} reports {count} targets",
        /// A power provider failed on the indicated step.
        Power{step:usize, kind:hw::Kind}=>"camera power step {step} failed with {kind:?}",
        /// I²C adapter failure.
        I2c(i2c::ErrorKind)=>"camera I²C error {:?}",
        /// SPI adapter failure.
        Spi(hw::error::Kind)=>"camera SPI error {:?}",
        /// The dimensions programmed by the setup table differ from the requested output.
        Geometry{width:u16,height:u16}=>"camera reports {width} by {height}",
        /// Sensor readback did not match the applied control or mode.
        Readback{offset:u32,expected:u32,observed:u32}=>"camera register {offset:#x} read {observed:#x}, expected {expected:#x}",
        /// The lens was no longer in active mode.
        Mode(u8)=>"camera actuator returned mode {:#x}",
        /// The stabilizer reported a failed calibration or flash write.
        Stabilizer(u16)=>"camera stabilizer error {:#x}",
        /// The application loader reported a failure.
        Update(u8)=>"camera firmware update status {:#x}",
        /// Payload integrity readback failed.
        Checksum{expected:u16,observed:u16}=>"camera checksum {observed:#x}, expected {expected:#x}",
        /// The loader reset into a different application version.
        Version{expected:u32,observed:u32}=>"camera version {observed:#x}, expected {expected:#x}",
        /// Normalized chip ID mismatch.
        Identity{expected:u32,observed:u32}=>"camera identity {observed:#x}, expected {expected:#x}",
    }
}

pub(crate) fn i2c(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Fault::I2c(k).into(),
    }
}
pub(crate) fn spi(e: impl spi::BusError) -> Error {
    match e.bus_kind() {
        hw::error::Kind::Gone => Error::Gone,
        k => Fault::Spi(k).into(),
    }
}
