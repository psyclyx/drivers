//! Bayer image WDMA. Linux `zumapro-ispfe.c`,
//! ispfe_start_streaming, ispfe_loch_up, ispfe_arm, ispfe_ch_irq,
//! ispfe_loch_down and ispfe_fill_pix.
//!
//! This path programs primary RAW10 images only. The caller owns
//! the PHY, link setup, clocks and any combination of receiver slices.
//! Use the actual link dimensions, including any transmitted margins.
//! Never size the destination from the cropped viewfinder image.
use super::{Capture, Channel, Layout, Pointer, Port, State, Surface, regs as r, status::Process};
use crate::{Check, Entry, Fault, Invalid, Register, Response, Result, regs::block, zuma::isp_fe};
use core::time::Duration;
use csi2::{Raw, frame};
use hw::{Barrier, Clock, Diag, DmaBuffer, Fence, Hal, Mmio, Reg};

/// Destination layout for a primary RAW10 stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Packing {
    /// Four samples in five bytes, preserving CSI-2 packing.
    Packed,
    /// Ten low bits of each little-endian 16-bit word.
    Lsb16,
}

impl Packing {
    const fn code(self) -> u32 {
        match self {
            Self::Packed => 4,
            Self::Lsb16 => 2,
        }
    }
}

/// A checked primary Bayer stream. The physical receiver link and the
/// destination logical channel may have different indices.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Raw10 {
    link: u8,
    width: u16,
    height: u16,
    packing: Packing,
    row: u32,
}
impl Raw10 {
    /// Program storage per channel. Each entry costs two units of
    /// [crate::Config::event_budget].
    pub const ENTRIES: usize = Self::SETUP + 2;
    const SETUP: usize = 33;
    /// Full input geometry in pixels and lines. One CSI-2 packet per
    /// line, containing a whole number of four-pixel groups.
    pub fn new(link: u8, width: u16, height: u16, packing: Packing) -> Result<Self> {
        if link >= isp_fe::CSIS_INT0.count() || height == 0 {
            return Err(Invalid::Paths.into());
        }
        let wire = Raw::Bits10.word_count(width.into()).ok_or(Invalid::Paths)?;
        let row = match packing {
            Packing::Packed => u32::from(wire),
            Packing::Lsb16 => u32::from(width) * 2,
        };
        Ok(Self {
            link,
            width,
            height,
            packing,
            row,
        })
    }
    /// Match an uncompressed primary stream with one RAW10 packet per
    /// line. Use the layout at the receiver output, after any pairing.
    pub fn from_packets(link: u8, image: frame::Layout, packing: Packing) -> Result<Self> {
        image.encoded_bytes().map_err(|_| Invalid::Paths)?;
        if image.id.dt() != Raw::Bits10.dt() || image.id.vc() != 0 {
            return Err(Invalid::Paths.into());
        }
        let width = Raw::Bits10
            .pixels(image.word_count)
            .and_then(|w| u16::try_from(w).ok())
            .ok_or(Invalid::Paths)?;
        Self::new(link, width, image.rows, packing)
    }
    /// Number of output bytes per row before stride padding.
    #[must_use]
    pub const fn row_bytes(self) -> u32 {
        self.row
    }
    /// Smallest full-stride allocation for this input. A larger pitch
    /// is valid when it retains the 32-byte alignment.
    pub fn surface(self, offset: usize) -> Result<Surface> {
        let s = Surface {
            offset,
            pitch: self.row.next_multiple_of(32),
            rows: u32::from(self.height),
        };
        s.bytes()?;
        Ok(s)
    }
    fn resolution(self) -> u32 {
        u32::from(self.height) << 16 | u32::from(self.width)
    }
    fn control(self) -> u32 {
        u32::from(self.link) << 24 | 2 << 8
    }
    fn fits(self, surface: Surface) -> bool {
        surface.pitch.is_multiple_of(32)
            && surface.pitch >= self.row
            && surface.rows >= u32::from(self.height)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Writer {
    External,
    Ready,
    Armed,
}

impl Layout {
    fn reg(self, r: Reg<u32>) -> Register {
        Register::dword(self.block, self.origin + r.offset)
    }
    fn image(self, port: Port, r: Reg<u32>) -> Register {
        self.reg(r.at(usize::from(port.index()), 0x400))
    }
    /// Split byte address for a native image writer enrolled in this
    /// layout. Use with [Channel::new] for [Capture::submit_raw10].
    pub fn image_pointer(self, port: Port) -> Result<Pointer> {
        if self.mask() & port.bit() == 0 || Port::image(port.index()).is_none() {
            return Err(Invalid::Paths.into());
        }
        Ok(Pointer {
            low: self.image(port, r::LOCH_WDMA_BASE_LSB),
            high: Some(self.image(port, r::LOCH_WDMA_BASE_MSB)),
            shift: 0,
        })
    }
}

fn check(reg: Register, value: u32) -> Entry<'static> {
    Entry::Assert(Check::new(reg, reg.mask(), value.into()))
}

impl<D> Channel<D> {
    pub(super) fn image_binding(&self, layout: Layout) -> Result<()> {
        if self.pointer != layout.image_pointer(self.port)? {
            return Err(Invalid::Paths.into());
        }
        if !self.span.address().0.is_multiple_of(32) {
            return Err(Invalid::Span.into());
        }
        Ok(())
    }

    fn raw10_program(
        &self,
        layout: Layout,
        image: Raw10,
        setup: &mut [Entry<'_>; Raw10::SETUP],
        commit: &mut [Entry<'_>; 2],
    ) -> Result<()> {
        self.image_binding(layout)?;
        if !image.fits(self.surface) {
            return Err(Invalid::Span.into());
        }
        let at = |r| layout.image(self.port, r);
        let bit = u64::from(self.port.bit());
        // Verify stopped gates before changing any addresses. The
        // session has drained the interrupt banks and owns their masks.
        setup[0] = check(at(r::LOCH_WDMA_CTX_EN), 0);
        setup[1] = check(at(r::LOCH_WDMA_CFG_EN), 0);
        setup[2] = check(at(r::LOCH_WDMA_EN), 0);
        setup[3] = Entry::Write(layout.reg(r::CORE_FRAME_ID_CLR), bit);
        let events = Process::SOF | Process::EOF | Process::SHADOW | Process::DMA_DONE;
        let fields = [
            (r::LOCH_ISP_RESOL, image.resolution()),
            (r::LOCH_BATCH_CTL, 0),
            (r::LOCH_BATCH_MSK_SOF, 1),
            (r::LOCH_BATCH_MSK_EOF, 1),
            (r::LOCH_BATCH_MSK_DMA, 1),
            (r::LOCH_BATCH_MSK_FRAME, 1),
            (r::LOCH_PROC_IER, u32::from(events.0)),
            (r::LOCH_WDMA_STRIDE, self.surface.pitch),
            (r::LOCH_WDMA_MEM_FORMAT, image.packing.code()),
            (r::LOCH_WDMA_CROP_EN, 0),
            (r::LOCH_CTL, image.control()),
            (r::LOCH_WDMA_CTX_EN, 1),
        ];
        for (pair, (reg, v)) in setup[4..28].as_chunks_mut::<2>().0.iter_mut().zip(fields) {
            *pair = [Entry::Write(at(reg), v.into()), check(at(reg), v)];
        }
        setup[28] = Entry::Write(layout.reg(r::CORE_LOCH_EN_SET), bit);
        let arm = self.arm(layout)?;
        setup[29..].copy_from_slice(&arm[..4]);
        commit.copy_from_slice(&arm[4..]);
        Ok(())
    }

    // Linux ispfe_arm. Check both address halves before the commit.
    pub(super) fn arm(&self, layout: Layout) -> Result<[Entry<'static>; 6]> {
        let [lo, hi] = self.pointer.encode(self.span)?;
        let at = |r| layout.image(self.port, r);
        let high = at(r::LOCH_WDMA_BASE_MSB);
        Ok([
            Entry::Write(self.pointer.low, lo.into()),
            Entry::Write(high, hi.into()),
            check(self.pointer.low, lo),
            check(high, hi),
            Entry::Write(at(r::LOCH_WDMA_EN), 1),
            Entry::Write(at(r::LOCH_WDMA_CFG_EN), 1),
        ])
    }
}

impl<M: Mmio, D: DmaBuffer, const P: usize, const N: usize> Capture<'_, M, D, P, N> {
    /// Select the shared front-end mode after PHY preparation and
    /// before link enable. Own the whole front end and keep every
    /// source quiescent. Supply the mode settling interval required by
    /// this revision. Linux waits 1–2 ms. An interrupted wait requires
    /// [Self::cancel_setup] before repeating preparation.
    pub async fn prepare_raw10(&mut self, h: &(impl Hal + ?Sized), settle: Duration) -> Result<()> {
        self.session.expect(State::Ready)?;
        for c in &self.channels {
            c.image_binding(self.layout)?;
        }
        if settle.is_zero() {
            return Err(Invalid::Interval.into());
        }
        // The retirement path must be writable before we can publish.
        self.session.io.preflight(
            &[Entry::Write(
                self.layout.reg(r::CORE_LOCH_EN_CLR),
                self.layout.mask().into(),
            )],
            &Response::empty(),
            &(),
            true,
        )?;
        let a = self.layout.reg(r::FE_HW_MODE_CFG0);
        let b = self.layout.reg(r::FE_HW_MODE_CFG2);
        let setup = [
            Entry::Write(a, 15),
            check(a, 15),
            Entry::Write(b, 1),
            check(b, 1),
            Entry::Wait(settle),
        ];
        self.configure(h, &setup, &mut Response::empty()).await?;
        self.writer = Writer::Ready;
        Ok(())
    }

    /// Arm one full RAW10 frame per image channel in registration order.
    /// Call [Self::prepare_raw10] once and establish the matching receiver
    /// links before submitting. A generic configure or submit invalidates
    /// this preparation. Keep producers stopped until this call succeeds.
    /// Reserve [Raw10::ENTRIES] entries per channel for setup and launch.
    ///
    /// Each writer generates DMA_DONE. The interrupt worker disables
    /// and verifies the WDMA gates before giving up the DMA mappings.
    /// Recover a failed submission by abort and acknowledgement or by
    /// physical reset and [Self::after_reset].
    pub fn submit_raw10(
        &mut self,
        h: &(impl Clock + Barrier + Diag + ?Sized),
        images: [Raw10; P],
        scratch: &mut [Entry<'_>],
    ) -> Result<()> {
        self.session.expect(State::Ready)?;
        if self.writer != Writer::Ready {
            return Err(Invalid::State.into());
        }
        let n = P * Raw10::SETUP;
        let program = scratch
            .get_mut(..P * Raw10::ENTRIES)
            .ok_or(Invalid::Storage)?;
        let (setup, commit) = program.split_at_mut(n);
        let setup = setup.as_chunks_mut::<{ Raw10::SETUP }>().0;
        let commit = commit.as_chunks_mut::<2>().0;
        for (i, (c, image)) in self.channels.iter().zip(images).enumerate() {
            c.raw10_program(self.layout, image, &mut setup[i], &mut commit[i])?;
        }
        self.publish(h, program, n, Writer::Armed)
    }

    pub(super) fn disarm_raw10(&self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        let io = &self.session.io;
        let b = block(&io.blocks, self.layout.block)?;
        let clear = self.layout.reg(r::CORE_LOCH_EN_CLR);
        h.fence(Fence::DmaWrite);
        b.write(clear, clear.mask(), self.layout.mask().into())?;
        let gates = [r::LOCH_WDMA_CTX_EN, r::LOCH_WDMA_CFG_EN, r::LOCH_WDMA_EN];
        for c in &self.channels {
            for gate in gates {
                let reg = self.layout.image(c.port, gate);
                b.write(reg, reg.mask(), 0)?;
            }
        }
        h.fence(Fence::DmaRead);
        for c in &self.channels {
            for gate in gates {
                let reg = self.layout.image(c.port, gate);
                let value = b.read(reg)?;
                if value != 0 {
                    return Err(Fault::CaptureGate {
                        offset: reg.offset,
                        value,
                    }
                    .into());
                }
            }
        }
        io.probe()
    }
}
