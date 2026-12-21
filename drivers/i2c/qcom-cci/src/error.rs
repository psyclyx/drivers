//! Control and transaction errors.

use i2c::{ErrorKind, FaultKind};

hw::errors! {
    /// Hardware acknowledgement expected by the driver.
    pub enum Wait{
        /// CCI_IRQ_STATUS_0_RST_DONE_ACK.
        Reset => "CCI reset",
        /// CCI_IRQ_STATUS_0_I2C_Mm_Q0Q1_HALT_ACK.
        Halt(u8) => "CCI master {} halt",
        /// Read threshold, read completion or write report.
        Transfer {master:u8,queue:u8} => "CCI master {master}, queue {queue}",
        /// Recovery after a failed transfer.
        Recovery(u8) => "CCI master {} recovery",
    }
    /// Bad parameters, rejected before starting the transfer.
    pub enum Invalid{
        /// Neither master has a timing configuration.
        NoMasters=>"no enabled CCI masters",
        /// This master has no timing configuration.
        Disabled(u8)=>"CCI master {} disabled",
        /// The counter fields cannot encode these timings.
        Timing=>"invalid CCI timing",
        /// The retry field has two bits.
        Retries(u8)=>"CCI retries {} exceed three",
        /// Another transfer still owns the master.
        Busy(u8)=>"CCI master {} busy",
        /// Call start or recover before using the controller.
        State=>"invalid CCI state",
        /// Zero length or invalid FIFO request.
        Length(usize)=>"bad CCI byte count {}",
        /// The operation does not fit one command queue.
        Full{need:usize,have:usize}=>"CCI needs {need} words, queue holds {have}",
        /// An unsupported repeated START prefix.
        Prefix(usize)=>"CCI address prefix {} exceeds three bytes",
        /// Device-side WAIT field overflow.
        Delay(u32)=>"CCI delay {} us out of range",
        /// A sync channel does not exist.
        Sync(u8)=>"CCI sync timer {} out of range",
        /// Missing transfer or an incorrect read buffer.
        Buffer{need:usize,have:usize}=>"CCI expected {need} destination bytes, got {have}",
    }
    /// Unsupported transactions.
    pub enum Unsupported{
        /// Invalid revision or version register layout.
        Revision(u32)=>"unsupported CCI version {:#010x}",
        /// Only 7-bit I²C targets.
        Address(u16)=>"unsupported CCI address {:#x}",
        /// Protocol mangling and variable-length reads.
        Flags(u16)=>"unsupported CCI message flags {:#x}",
        /// A transaction must be write, read or a register-addressed read.
        Combined=>"unsupported combined CCI transaction",
    }
    /// Hardware-reported errors.
    pub enum Fault{
        /// The target did not acknowledge an address or data byte.
        Nack{master:u8,queue:u8}=>"CCI NACK on master {master}, queue {queue}",
        /// Queue or read-side failure in IRQ_STATUS_0.
        Bus(u32)=>"CCI bus fault {:#010x}",
        /// Word count in command RAM differs from the expected count.
        Queue{expected:u32,actual:u32}=>"CCI expected {expected} queue words, got {actual}",
        /// Invalid number of buffered response words.
        Fifo{remaining:u32,level:u32}=>"CCI read FIFO level {level}, remaining {remaining}",
        /// CCI did not retain the programmed timing.
        Timing(u8)=>"CCI timing rejected on master {}",
    }
}

impl FaultKind for Fault {
    fn bus_kind(&self) -> ErrorKind {
        match self {
            Self::Nack { .. } => ErrorKind::NoAck,
            Self::Fifo { .. } => ErrorKind::Overflow,
            Self::Bus(_) | Self::Queue { .. } | Self::Timing(_) => ErrorKind::Io,
        }
    }
}
