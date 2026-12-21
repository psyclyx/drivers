//! Processing graph selectors and out-of-band parameter buffers.
//! linux: aoc-interface-zuma.h GET_BLOCKS, GET_MODULES,
//! SET_PARAMETER_BULK, GET_PARAMETER_BULK and SET_GET_PARAM_BULK.
use crate::{
    Client, Command, Error, Fault, Invalid, Result, Service, Wait,
    command::{input as i, output as o},
    error::{LENGTH, STATE},
    event::Component,
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, Segment, Sleep};
use ipc::Packet;
const BAD: Error = Error::Invalid(Invalid::Buffer);

/// Block discovery and tap selection commands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Block {
    /// Get a module descriptor.
    Module(u32),
    /// Query a tap.
    Tap(u32),
    /// Program a tap.
    SetTap(u32),
}

impl<P: Packet + ?Sized> Client<'_, P> {
    /// Query a processing block, or set its tap point.
    pub async fn block<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        source: Component,
        action: Block,
    ) -> Result<u32> {
        let (id, value) = match action {
            Block::Module(v) => (1, v),
            Block::Tap(v) => (2, v),
            Block::SetTap(v) => (3, v),
        };
        let cmd = match self.service() {
            Service::Input => i::GET_BLOCKS,
            Service::Output => o::GET_BLOCKS,
        };
        let mut fields = [0; 7];
        fields[..2].copy_from_slice(&source.bytes());
        fields[2] = id;
        fields[3..].copy_from_slice(&value.to_le_bytes());
        let reply = self.query(h, cmd, fields).await?;
        let (key, data) = reply.split_last_chunk::<4>().ok_or(LENGTH)?;
        if key != &fields[..3] {
            return Err(Error::Device(Fault::Identity));
        }
        Ok(u32::from_le_bytes(*data))
    }
    /// Query a module within an audio block using the firmware's
    /// AUDIO_BLOCK_ID and ASP_MODULE_ID values.
    pub async fn module<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        source: Component,
        block: u8,
        module: u8,
    ) -> Result<u32> {
        if !(14..=23).contains(&block) || module > 43 {
            return Err(Error::Invalid(Invalid::Control));
        }
        let cmd = match self.service() {
            Service::Input => i::GET_MODULES,
            Service::Output => o::GET_MODULES,
        };
        let mut fields = [0; 8];
        fields[..2].copy_from_slice(&source.bytes());
        fields[2] = block;
        fields[3] = module;
        let reply = self.query(h, cmd, fields).await?;
        let (key, data) = reply.split_last_chunk::<4>().ok_or(LENGTH)?;
        if key != &fields[..4] {
            return Err(Error::Device(Fault::Identity));
        }
        Ok(u32::from_le_bytes(*data))
    }
    /// Set low, mid and high equalizer bands in firmware units.
    pub async fn equalizer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        sink: u8,
        levels: [i8; 3],
    ) -> Result<()> {
        if sink >= 5 {
            return Err(Error::Invalid(Invalid::Port));
        }
        let [low, mid, high] = levels.map(i8::cast_unsigned);
        self.set(h, o::FX_EQ, &[sink, low, mid, high]).await
    }
}

/// Range of a component parameter store and a DMA window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Span {
    /// Starting offset in the parameter store.
    pub offset: u32,
    /// Byte offset in the DMA window.
    pub start: u32,
    /// Transfer length.
    pub bytes: u32,
}

impl Span {
    fn address(self, region: Segment) -> Result<u32> {
        let base = u32::try_from(region.addr.0).map_err(|_| BAD)?;
        let address = base.checked_add(self.start).ok_or(BAD)?;
        let last = self.bytes.checked_sub(1).ok_or(BAD)?;
        self.offset.checked_add(last).ok_or(BAD)?;
        address.checked_add(last).ok_or(BAD)?;
        if self
            .start
            .checked_add(self.bytes)
            .is_none_or(|end| end > region.len)
        {
            return Err(BAD);
        }
        Ok(address)
    }
    fn short(self, region: Segment) -> Result<u32> {
        if self.bytes > u32::from(u16::MAX) || self.offset > u32::from(u16::MAX) {
            return Err(BAD);
        }
        self.address(region)
    }
}

/// A single command using caller-mapped shared memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Transfer {
    /// Write a component parameter range.
    Set(Span),
    /// Read a component parameter range.
    Get(Span),
    /// Write and then read with one firmware transaction. Shared-memory
    /// ranges must be disjoint. Parameter offsets and sizes are 16-bit.
    Exchange {
        /// Outbound parameter data.
        send: Span,
        /// Inbound parameter data.
        receive: Span,
    },
}
impl Transfer {
    fn request(
        self,
        service: Service,
        component: Component,
        region: Segment,
    ) -> Result<(Command, [u8; 18])> {
        let [set, get, both] = match service {
            Service::Input => [
                i::SET_PARAMETER_BULK,
                i::GET_PARAMETER_BULK,
                i::SET_GET_PARAM_BULK,
            ],
            Service::Output => [
                o::SET_PARAMETER_BULK,
                o::GET_PARAMETER_BULK,
                o::SET_GET_PARAM_BULK,
            ],
        };
        let mut fields = [0; 18];
        fields[..2].copy_from_slice(&component.bytes());
        let command = match self {
            Self::Set(s) | Self::Get(s) => {
                let address = s.address(region)?;
                fields[2..6].copy_from_slice(&s.offset.to_le_bytes());
                fields[6..10].copy_from_slice(&address.to_le_bytes());
                fields[10..14].copy_from_slice(&s.bytes.to_le_bytes());
                if matches!(self, Self::Set(_)) {
                    set
                } else {
                    get
                }
            }
            Self::Exchange { send, receive } => {
                let tx = send.short(region)?;
                let rx = receive.short(region)?;
                if send.start < receive.start + receive.bytes
                    && receive.start < send.start + send.bytes
                {
                    return Err(BAD);
                }
                fields[2..4].copy_from_slice(&(send.offset as u16).to_le_bytes());
                fields[4..6].copy_from_slice(&(receive.offset as u16).to_le_bytes());
                fields[6..10].copy_from_slice(&tx.to_le_bytes());
                fields[10..14].copy_from_slice(&rx.to_le_bytes());
                fields[14..16].copy_from_slice(&(send.bytes as u16).to_le_bytes());
                fields[16..18].copy_from_slice(&(receive.bytes as u16).to_le_bytes());
                both
            }
        };
        Ok((command, fields))
    }
}

/// Owned DMA workspace. Supply a stable AoC-visible bus address. Keep
/// the entire mapping pinned while [`Window::pending`] is true.
#[must_use]
pub struct Window<D> {
    buffer: D,
    pending: bool,
}
impl<D: DmaBuffer> Window<D> {
    /// Attach a mapped buffer. The transfer checks all accessed addresses
    /// against the firmware's 32-bit address fields before publishing.
    pub const fn new(buffer: D) -> Self {
        Self {
            buffer,
            pending: false,
        }
    }
    /// An in-flight or unacknowledged command may still access the buffer.
    pub const fn pending(&self) -> bool {
        self.pending
    }
    /// Access the locally owned workspace.
    pub fn local(&mut self) -> Result<&mut D> {
        if self.pending {
            return Err(STATE);
        }
        Ok(&mut self.buffer)
    }
    /// Release an idle workspace.
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if self.pending {
            Err(self)
        } else {
            Ok(self.buffer)
        }
    }
    /// After confirmed firmware reset or an external DMA fence, reclaim
    /// a workspace retained by a cancelled command or lost reply.
    pub fn after_reset(&mut self, h: &(impl Barrier + ?Sized)) {
        if self.pending {
            h.fence(Fence::DmaRead);
            self.buffer.sync_for_cpu(0, self.buffer.len());
            self.pending = false;
        }
    }
    /// Send one checked bulk request. Caller-selected offsets refer to
    /// the processing component's parameter store. A confirmed rejection
    /// releases the workspace. An ambiguous failure retains it.
    pub async fn transfer<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
        component: Component,
        op: Transfer,
    ) -> Result<()> {
        if self.pending {
            return Err(STATE);
        }
        let region = Segment::new(
            self.buffer.bus_addr(),
            u32::try_from(self.buffer.len()).map_err(|_| BAD)?,
        );
        let (cmd, fields) = op.request(c.service(), component, region)?;
        self.buffer.sync_for_device(0, self.buffer.len());
        h.fence(Fence::DmaWrite);
        self.pending = true;
        let result = c.set(h, cmd, &fields[..usize::from(cmd.size)]).await;
        if matches!(
            result,
            Ok(())
                | Err(Error::Invalid(_)
                    | Error::Timeout {
                        waiting_for: Wait::Send,
                        ..
                    }
                    | Error::Device(Fault::Status(_) | Fault::Short(_)))
        ) {
            self.after_reset(h);
        }
        result
    }
}
#[cfg(kani)]
#[kani::proof]
fn span_address() {
    let span = Span {
        offset: kani::any(),
        start: kani::any(),
        bytes: kani::any(),
    };
    let region = Segment::new(hw::BusAddr(kani::any()), kani::any());
    if let Ok(address) = span.address(region) {
        assert!(span.bytes > 0 && span.start + span.bytes <= region.len);
        assert!(u64::from(address) == region.addr.0 + u64::from(span.start));
        assert!(u64::from(address) + u64::from(span.bytes) <= 1 << 32);
        assert!(u64::from(span.offset) + u64::from(span.bytes) <= 1 << 32);
    }
}
