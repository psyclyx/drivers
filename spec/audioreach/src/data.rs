//! Buffers of a shared memory endpoint. linux: q6apm_write_async,
//! q6apm_read, graph_callback, audioreach_shared_memory_send_eos.
use crate::{
    Command, Encoded, Error, Reply, Result,
    apm::Handle,
    media::Format,
    wire::{Writer, wide, word},
};
/// Set the media format in the data path.
pub const DATA_CMD_WR_SH_MEM_EP_MEDIA_FORMAT: u32 = 0x0400_1001;
/// End of stream.
pub const DATA_CMD_WR_SH_MEM_EP_EOS: u32 = 0x0400_1002;
/// Queue a playback buffer.
pub const DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2: u32 = 0x0400_100a;
/// Queue a capture buffer.
pub const DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2: u32 = 0x0400_100b;
/// End of stream was rendered.
pub const DATA_CMD_RSP_WR_SH_MEM_EP_EOS_RENDERED: u32 = 0x0500_1001;
/// Playback buffer returned.
pub const DATA_CMD_RSP_WR_SH_MEM_EP_DATA_BUFFER_DONE_V2: u32 = 0x0500_1004;
/// Capture buffer filled.
pub const DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_V2: u32 = 0x0500_1005;
hw::flags! {
    /// Properties of a data buffer.
    pub struct Flags(u32) {
        /// End of file.
        EOF = 4, "EOF";
        /// Continue the last timestamp.
        CONTINUE = 29, "TS_CONTINUE";
        /// Last buffer of the stream.
        LAST = 30, "LAST_BUFFER";
        /// The timestamp is valid.
        TIMESTAMP = 31, "TIMESTAMP_VALID";
    }
}
/// Part of a mapped region.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Buffer {
    /// Address as the DSP sees it.
    pub address: u64,
    /// Mapping that covers it.
    pub map: Handle,
    /// Length in bytes.
    pub bytes: u32,
}
impl Buffer {
    fn write(self, w: &mut Writer<'_>) -> Result<()> {
        if self.bytes == 0
            || self
                .address
                .checked_add(u64::from(self.bytes) - 1)
                .is_none()
        {
            return Err(Error::Range);
        }
        w.address(self.address)?;
        w.words(&[self.map.get(), self.bytes])
    }
}
/// Queue playback data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Write {
    /// Endpoint instance.
    pub instance: u32,
    /// Samples.
    pub buffer: Buffer,
    /// Presentation time in microseconds.
    pub timestamp: u64,
    /// Buffer properties.
    pub flags: Flags,
}
const fn instance(i: u32) -> Result<u32> {
    if i == 0 {
        Err(Error::Identifier)
    } else {
        Ok(i)
    }
}
impl Command for Write {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(out);
        self.buffer.write(&mut w)?;
        w.address(self.timestamp)?;
        w.word(self.flags.0)?;
        // No metadata buffer, as in Linux.
        w.words(&[0; 4])?;
        Ok(Encoded {
            destination: instance(self.instance)?,
            opcode: DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2,
            len: w.len(),
            reply: Reply::Data,
        })
    }
}
/// Queue space for captured data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Read {
    /// Endpoint instance.
    pub instance: u32,
    /// Destination.
    pub buffer: Buffer,
}
impl Command for Read {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(out);
        self.buffer.write(&mut w)?;
        w.words(&[0; 4])?;
        Ok(Encoded {
            destination: instance(self.instance)?,
            opcode: DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2,
            len: w.len(),
            reply: Reply::Data,
        })
    }
}
/// Mark the end of the queued data. Linux puts an empty command header in
/// front of the policy word and always asks for the last buffer only.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct End(pub u32);
impl Command for End {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(out);
        let cmd = w.command()?;
        w.word(1)?;
        w.finish(cmd)?;
        Ok(Encoded {
            destination: instance(self.0)?,
            opcode: DATA_CMD_WR_SH_MEM_EP_EOS,
            len: w.len(),
            reply: Reply::Data,
        })
    }
}
/// Change the compressed format between two buffers.
/// linux: audioreach_compr_set_param.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reformat {
    /// Endpoint instance.
    pub instance: u32,
    /// Codec, not PCM.
    pub format: Format,
}
impl Command for Reformat {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(out);
        self.format.compressed(&mut w)?;
        w.align(4)?;
        Ok(Encoded {
            destination: instance(self.instance)?,
            opcode: DATA_CMD_WR_SH_MEM_EP_MEDIA_FORMAT,
            len: w.len(),
            reply: Reply::Basic,
        })
    }
}
/// Capture metadata.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Captured {
    /// Valid bytes.
    pub bytes: u32,
    /// Start of the valid bytes in the buffer.
    pub offset: u32,
    /// Capture time in microseconds, valid if [`Flags::TIMESTAMP`] is set.
    pub timestamp: u64,
    /// Buffer properties.
    pub flags: Flags,
    /// Encoder frames.
    pub frames: u32,
}
/// Notice of a shared memory endpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Notice {
    /// A playback buffer came back.
    Written {
        /// Address of the buffer.
        address: u64,
        /// Mapping handle.
        map: u32,
        /// DSP status, zero on success.
        status: u32,
    },
    /// A capture buffer is complete.
    Read {
        /// Address of the buffer.
        address: u64,
        /// Mapping handle.
        map: u32,
        /// DSP status, zero on success.
        status: u32,
        /// Contents.
        data: Captured,
    },
    /// Playback reached the end of the stream.
    Rendered {
        /// Module that reports the end.
        instance: u32,
        /// Zero if all data was rendered.
        status: u32,
    },
}
impl Notice {
    /// Decode a data response. None for another opcode.
    pub fn parse(opcode: u32, b: &[u8]) -> Result<Option<Self>> {
        Ok(Some(match opcode {
            DATA_CMD_RSP_WR_SH_MEM_EP_DATA_BUFFER_DONE_V2 => {
                if b.len() < 32 {
                    return Err(Error::Short);
                }
                Self::Written {
                    address: wide(b, 0)?,
                    map: word(b, 8)?,
                    status: word(b, 12)?,
                }
            }
            DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_V2 => {
                if b.len() < 60 {
                    return Err(Error::Short);
                }
                Self::Read {
                    status: word(b, 0)?,
                    address: wide(b, 4)?,
                    map: word(b, 12)?,
                    data: Captured {
                        bytes: word(b, 16)?,
                        offset: word(b, 20)?,
                        timestamp: wide(b, 24)?,
                        flags: Flags(word(b, 32)?),
                        frames: word(b, 36)?,
                    },
                }
            }
            DATA_CMD_RSP_WR_SH_MEM_EP_EOS_RENDERED => Self::Rendered {
                instance: word(b, 0)?,
                status: word(b, 4)?,
            },
            _ => return Ok(None),
        }))
    }
}
/// Bytes of the position buffer of a pull or push mode endpoint.
pub const POSITION_BYTES: usize = 16;
/// One consistent look at the position buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Position {
    /// Ring index in bytes.
    pub index: u32,
    /// DSP time in microseconds.
    pub timestamp: u64,
}
impl Position {
    /// Decode the four words read between two looks at the frame counter,
    /// which is the first word. None if the DSP updated them meanwhile.
    /// linux: struct sh_mem_pull_push_mode_position_buffer.
    pub const fn new(before: u32, words: [u32; 3], after: u32) -> Option<Self> {
        if before != after {
            return None;
        }
        Some(Self {
            index: words[0],
            timestamp: words[1] as u64 | (words[2] as u64) << 32,
        })
    }
}
