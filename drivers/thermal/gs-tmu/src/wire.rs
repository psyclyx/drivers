//! exynos_acpm_tmu.h. Transport sequence and context occupy word zero.
use crate::{Error, Fault, Result, error::bus};
use hw::{Diag, Sleep};
use ipc::Rpc;
/// Thermal firmware operations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Op {
    /// Discover TMU capabilities.
    Init = 0x01,
    /// Read zone temperature.
    Read = 0x02,
    /// Application processor suspend.
    Suspend = 0x04,
    /// Modem call power state.
    Call = 0x08,
    /// Application processor resume.
    Resume = 0x10,
    /// Eight rising thresholds.
    Threshold = 0x11,
    /// Enabled trip bitmap.
    Interrupt = 0x12,
    /// Zone monitoring.
    Control = 0x13,
    /// Acknowledge zone IRQ.
    Clear = 0x14,
    /// Temperature emulation.
    Emulate = 0x15,
    /// Eight hysteresis deltas.
    Hysteresis = 0x16,
    /// Governor configuration.
    Governor = 0x17,
    /// Target frequency.
    Frequency = 0x18,
    /// Governor tracing mode.
    Trace = 0x19,
    /// Trip control.
    Trip = 0x1a,
    /// Global governor period and pressure window.
    Window = 0x20,
    /// Read a rising-edge counter.
    Counter = 0x21,
    /// Reset trip counters.
    ResetCounters = 0x22,
    /// Write a PI controller parameter.
    SetPi = 0x24,
    /// Read a PI controller parameter.
    Pi = 0x25,
    /// Write a power table entry.
    SetPower = 0x26,
    /// Read a power table entry.
    Power = 0x27,
    /// Report zone power state.
    PowerStatus = 0x28,
    /// Set control temperature step.
    Step = 0x29,
    /// Clear residency statistics.
    ResetResidency = 0x30,
    /// Set threshold count.
    SetCount = 0x31,
    /// Get threshold count.
    Count = 0x32,
    /// Set temperature bounds.
    SetBuckets = 0x33,
    /// Read temperature bounds.
    Buckets = 0x34,
    /// Read or latch residency statistics.
    Stats = 0x35,
    /// Write temperature to state LUT.
    SetLut = 0x36,
    /// Read temperature to state LUT.
    Lut = 0x37,
    /// MPMM release threshold.
    ClearLevel = 0x38,
    /// MPMM throttle threshold.
    ThrottleLevel = 0x39,
    /// MPMM enable.
    Mpmm = 0x40,
    /// Zone governor period and pressure window.
    SetWindow = 0x41,
    /// Read zone governor timing.
    GetWindow = 0x42,
    /// Read a TMU register via firmware.
    RegRead = 0xfe,
    /// Write a TMU register via firmware.
    RegWrite = 0xff,
}

/// One four-word IPC request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Command.
    pub op: Op,
    /// Parameter index or command argument.
    pub index: u8,
    /// Thermal zone.
    pub zone: u8,
    /// Statistics subcommand.
    pub sub: u8,
    /// Command payload.
    pub data: u64,
}

impl Request {
    /// A zone-scoped command with zeroed arguments.
    pub const fn new(op: Op, zone: u8) -> Self {
        Self {
            op,
            zone,
            index: 0,
            sub: 0,
            data: 0,
        }
    }
    /// Pack the message for [`ipc::Rpc`].
    pub const fn words(self) -> [u32; 4] {
        [
            0,
            u32::from_le_bytes([self.op as u8, self.index, self.zone, self.sub]),
            self.data as u32,
            (self.data >> 32) as u32,
        ]
    }
    /// Validate identity and firmware status before decoding payload fields.
    pub fn reply(self, words: [u32; 4]) -> Result<Reply> {
        let [op, status, zone, temperature] = words[1].to_le_bytes();
        if op != self.op as u8 || zone != self.zone {
            return Err(Error::Device(Fault::Reply(words[1])));
        }
        if status != 0 && (self.op != Op::Init || status & 0x80 != 0) {
            return Err(Error::Device(Fault::Status(status.cast_signed())));
        }
        Ok(Reply {
            status,
            temperature,
            data: u64::from(words[2]) | (u64::from(words[3]) << 32),
        })
    }
    pub(crate) async fn issue<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
    ) -> Result<Reply> {
        let reply = b.call(h, self.words()).await.map_err(bus)?;
        self.reply(reply)
    }
}
/// Successful reply.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reply {
    /// Capabilities for INIT or zero for normal operations.
    pub status: u8,
    /// Zone temperature in whole degrees Celsius.
    pub temperature: u8,
    /// Return value or status and seven additional bytes.
    pub data: u64,
}

impl Reply {
    /// Firmware places scalar responses following the sensor status byte.
    pub const fn scalar(self) -> u32 {
        (self.data >> 8) as u32
    }
}
