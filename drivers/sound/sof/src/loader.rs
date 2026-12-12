//! The code loader: an HD Audio host output stream that feeds the
//! firmware image to the ROM (`hda-loader.c` `hda_cl_prepare()`,
//! `hda_cl_trigger()`, `hda_cl_copy_fw()`, `hda_cl_cleanup()`, over
//! `hda-stream.c` `hda_dsp_stream_hw_params()`, `hda_dsp_stream_reset()`,
//! `hda_dsp_stream_trigger()`, `hda_dsp_stream_spib_config()`,
//! `hda_data_stream_cleanup()`), and the ICCMAX capture stream ICL and
//! TGL run beside it (`hda_dsp_cl_boot_firmware_iccmax()`).
//!
//! [`CodeLoader`] owns the DMA memory (the BDL and the image buffer; the
//! caller's, given back by [`CodeLoader::into_buffers`]); the stream
//! programming is free functions over BAR 0, the stream's place in it
//! ([`HostStream`]) and the capability offsets the probe found.

use hw::wait::{self, Bound};
use hw::{Diag, DmaBuffer, Mmio, Reg, Sleep, Window};

use crate::ctrl::Timeouts;
use crate::dsp::{delay, update32};
use crate::error::{Error, Invalid, Result, Wait};
use crate::quirks::Quirks;
use crate::regs::{
    self, HDA_VS_INTEL_LTRP, SD_INT_MASK, SOF_HDA_INTCTL, SdCtl, pp, sd, sd_base, spib,
};
use crate::wire::bdl::{self, ClPlan};

/// `HDA_CL_STREAM_FORMAT`.
pub const CL_STREAM_FORMAT: u16 = 0x40;
/// `HDA_LTRP_GB_VALUE_US`: the guard band during an ICCMAX boot.
pub const LTRP_GB_VALUE_US: u8 = 95;
/// `HDA_VS_INTEL_LTRP_GB_MASK`.
pub const LTRP_GB_MASK: u8 = 0x3f;
/// The ICCMAX capture buffer (`PAGE_SIZE`).
pub const ICCMAX_BYTES: usize = 4096;

/// A host DMA stream's place: its descriptor index and its tag
/// (`hda_dsp_stream_init()`: capture streams first, tags from 1 per
/// direction).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HostStream {
    /// The descriptor index (`hstream->index`).
    pub index: u8,
    /// The stream tag (`hstream->stream_tag`).
    pub tag: u8,
    /// Playback (host output) or capture.
    pub playback: bool,
}

impl HostStream {
    /// `hda_dsp_stream_get(.., SNDRV_PCM_STREAM_PLAYBACK, ..)` on an idle
    /// controller: the first playback stream.
    #[must_use]
    pub const fn first_playback(num_capture: u8) -> Self {
        Self {
            index: num_capture,
            tag: 1,
            playback: true,
        }
    }
    /// The first capture stream.
    #[must_use]
    pub const fn first_capture() -> Self {
        Self {
            index: 0,
            tag: 1,
            playback: false,
        }
    }
    /// The stream's descriptor window base.
    #[must_use]
    pub const fn sd(&self) -> usize {
        sd_base(self.index)
    }
    /// Its bit in `INTCTL`, `PPCTL` and `SPBFCCTL`.
    #[must_use]
    pub const fn bit(&self) -> u32 {
        1 << self.index
    }
}

/// The capability offsets in BAR 0 the stream code needs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct StreamCaps {
    /// The processing pipe capability (`sdev->bar[HDA_DSP_PP_BAR]`).
    pub pp: Option<u16>,
    /// The SPIB capability (`sdev->bar[HDA_DSP_SPIB_BAR]`).
    pub spib: Option<u16>,
}

/// The ICCMAX capture stream's memory: its BDL and a [`ICCMAX_BYTES`]
/// buffer nobody reads.
#[derive(Debug)]
pub struct Iccmax<D> {
    bdl: D,
    buf: D,
}

/// The code loader's DMA memory: a BDL (at least three entries) and the
/// buffer the firmware payload is copied into, plus the ICCMAX pair on
/// chips that need it. Linux keeps both across boots
/// (`persistent_cl_buffer`); so does the caller, by keeping this value.
#[derive(Debug)]
pub struct CodeLoader<D> {
    bdl: D,
    data: D,
    iccmax: Option<Iccmax<D>>,
    loaded: usize,
}

impl<D: DmaBuffer> CodeLoader<D> {
    /// Take the BDL and image buffers. The BDL needs room for three
    /// entries; the image buffer for the largest payload to load.
    pub fn new(bdl: D, data: D) -> Result<Self> {
        let need = 3 * bdl::ENTRY_SIZE;
        if bdl.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: bdl.len(),
            }
            .into());
        }
        Ok(Self {
            bdl,
            data,
            iccmax: None,
            loaded: 0,
        })
    }

    /// Add the ICCMAX capture stream's BDL and buffer (ICL, TGL:
    /// [`ChipInfo::iccmax`](crate::ChipInfo::iccmax)).
    pub fn with_iccmax(mut self, bdl: D, buf: D) -> Result<Self> {
        let need = 3 * bdl::ENTRY_SIZE;
        if bdl.len() < need || buf.len() < ICCMAX_BYTES {
            return Err(Invalid::BufferTooSmall {
                need: ICCMAX_BYTES,
                have: buf.len(),
            }
            .into());
        }
        self.iccmax = Some(Iccmax { bdl, buf });
        Ok(self)
    }

    /// Does it carry the ICCMAX buffers?
    #[must_use]
    pub const fn has_iccmax(&self) -> bool {
        self.iccmax.is_some()
    }

    /// The bytes of the payload currently in the image buffer.
    #[must_use]
    pub const fn loaded(&self) -> usize {
        self.loaded
    }

    /// Give the buffers back: BDL, image, and the ICCMAX pair.
    pub fn into_buffers(self) -> (D, D, Option<(D, D)>) {
        (self.bdl, self.data, self.iccmax.map(|i| (i.bdl, i.buf)))
    }

    /// `memcpy(hda->cl_dmab.area, stripped_firmware.data, size)`: copy the
    /// payload into the image buffer and hand it to the device.
    pub fn load(&mut self, payload: &[u8]) -> Result<()> {
        if payload.len() < 2 {
            return Err(Invalid::EmptyPayload.into());
        }
        if payload.len() > self.data.len() || payload.len() > u32::MAX as usize {
            return Err(Invalid::BufferTooSmall {
                need: payload.len(),
                have: self.data.len(),
            }
            .into());
        }
        self.data.write_bytes(0, payload);
        self.data.sync_for_device(0, payload.len());
        self.loaded = payload.len();
        Ok(())
    }

    /// `hda_dsp_stream_setup_bdl()` for the image: write the entries and
    /// hand them to the device. The caller fences before the doorbell.
    pub fn write_bdl(&mut self) -> Result<ClPlan> {
        write_plan(&mut self.bdl, self.data.bus_addr().0, self.loaded)
    }

    /// Skylake (`cl_skl_cldma_setup_bdle()`): one entry with IOC over the
    /// code-loader buffer, the first [`bdl::skl_buffer`] bytes of the image
    /// buffer; returns that size. Both buffers must be 128-byte aligned
    /// (`HDA_CL_SD_BDLPLBA` drops the low seven bits).
    pub fn write_skl_bdl(&mut self) -> Result<u32> {
        let size = bdl::skl_buffer(self.data.len()).ok_or(Invalid::BufferTooSmall {
            need: bdl::ENTRY_ALIGN as usize,
            have: self.data.len(),
        })?;
        let base = self.data.bus_addr().0;
        for addr in [base, self.bdl.bus_addr().0] {
            if addr % bdl::ENTRY_ALIGN != 0 {
                return Err(Invalid::Unaligned { addr }.into());
            }
        }
        let e = bdl::Entry {
            addr: base,
            len: size,
            ioc: true,
        };
        self.bdl.write_bytes(0, &e.to_bytes());
        self.bdl.sync_for_device(0, bdl::ENTRY_SIZE);
        Ok(size)
    }

    /// Skylake (`cl_skl_cldma_fill_buffer()`'s `memcpy`): copy one chunk to
    /// the start of the buffer and hand it to the device. The caller
    /// fences before handing it to the DMA.
    pub fn fill(&mut self, chunk: &[u8]) -> Result<()> {
        if chunk.len() > self.data.len() {
            return Err(Invalid::BufferTooSmall {
                need: chunk.len(),
                have: self.data.len(),
            }
            .into());
        }
        self.data.write_bytes(0, chunk);
        self.data.sync_for_device(0, chunk.len());
        self.loaded = chunk.len();
        Ok(())
    }

    /// The same for the ICCMAX buffer (`None` without one).
    pub fn write_iccmax_bdl(&mut self) -> Option<Result<ClPlan>> {
        self.iccmax
            .as_mut()
            .map(|i| write_plan(&mut i.bdl, i.buf.bus_addr().0, ICCMAX_BYTES))
    }

    /// The BDL's bus address.
    #[must_use]
    pub fn bdl_addr(&self) -> u64 {
        self.bdl.bus_addr().0
    }

    /// The ICCMAX BDL's bus address.
    #[must_use]
    pub fn iccmax_bdl_addr(&self) -> Option<u64> {
        self.iccmax.as_ref().map(|i| i.bdl.bus_addr().0)
    }
}

fn write_plan<D: DmaBuffer>(bdl: &mut D, base: u64, len: usize) -> Result<ClPlan> {
    let plan = bdl::cl_plan(base, len as u32).ok_or(Error::Invalid(Invalid::EmptyPayload))?;
    if let Some(e) = plan.used().iter().find(|e| e.addr % bdl::ENTRY_ALIGN != 0) {
        return Err(Invalid::Unaligned { addr: e.addr }.into());
    }
    for (i, e) in plan.used().iter().enumerate() {
        bdl.write_bytes(i * bdl::ENTRY_SIZE, &e.to_bytes());
    }
    bdl.sync_for_device(0, plan.len * bdl::ENTRY_SIZE);
    Ok(plan)
}

fn sd_ctl<M: Mmio>(hda: &M, s: HostStream) -> Reg<u32> {
    let _ = hda;
    Reg::new(s.sd() + sd::CTL.offset)
}

/// `snd_sof_dsp_update_bits()` on a stream's `SD_CTL`.
fn update_ctl<M: Mmio>(hda: &M, s: HostStream, mask: u32, value: u32) -> Result<u32> {
    update32(hda, sd_ctl(hda, s), mask, value)
}

/// Wait for `SD_CTL.RUN` to read `on`.
async fn wait_run<H, M>(hal: &H, hda: &M, s: HostStream, on: bool, bound: Bound) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    let w = Window::new(hda, s.sd());
    wait::bit(hal, Wait::StreamRun, &w, sd::CTL, SdCtl::RUN, on, bound).await?;
    Ok(())
}

const INT_RUN: u32 = (SD_INT_MASK as u32) | (1 << 1);

/// `hda_dsp_stream_reset()`: `SRST` in, wait, out, wait.
async fn reset<H, M>(hal: &H, hda: &M, s: HostStream, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    let w = Window::new(hda, s.sd());
    let srst = SdCtl::SRST.mask();
    update_ctl(hda, s, srst, srst)?;
    wait::bit(
        hal,
        Wait::StreamReset,
        &w,
        sd::CTL,
        SdCtl::SRST,
        true,
        t.stream_reset,
    )
    .await?;
    update_ctl(hda, s, srst, 0)?;
    // "wait for hardware to report that stream is out of reset"
    delay(hal, t.stream_reset_exit).await;
    wait::bit(
        hal,
        Wait::StreamReset,
        &w,
        sd::CTL,
        SdCtl::SRST,
        false,
        t.stream_reset,
    )
    .await?;
    Ok(())
}

fn update_pp<M: Mmio>(hda: &M, caps: StreamCaps, mask: u32, value: u32) -> Result<()> {
    if let Some(pp) = caps.pp {
        update32(hda, Reg::new(pp as usize + pp::PPCTL.offset), mask, value)?;
    }
    Ok(())
}

/// What [`hw_params`] programmed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Prepared {
    /// `hstream->frags`.
    pub frags: usize,
    /// `fifo_size` (`SD_FIFOSIZE + 1`, playback only).
    pub fifo_size: u16,
}

/// `hda_dsp_stream_hw_params()` for a code-loader stream of `size` bytes
/// with its BDL (already written) at `bdl_addr`.
#[allow(clippy::too_many_arguments)]
pub async fn hw_params<H, M>(
    hal: &H,
    hda: &M,
    caps: StreamCaps,
    s: HostStream,
    plan: &ClPlan,
    bdl_addr: u64,
    size: u32,
    quirks: Quirks,
    t: &Timeouts,
) -> Result<Prepared>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    let w = Window::new(hda, s.sd());
    // "decouple host and link DMA if the DSP is used"
    update_pp(hda, caps, s.bit(), s.bit())?;
    // "clear stream status"
    update_ctl(hda, s, INT_RUN, 0)?;
    wait_run(hal, hda, s, false, t.stream_run).await?;
    w.write(sd::STS, SD_INT_MASK);
    reset(hal, hda, s, t).await?;
    w.write(sd::BDLPL, 0);
    w.write(sd::BDLPU, 0);
    update_ctl(hda, s, INT_RUN, 0)?;
    wait_run(hal, hda, s, false, t.stream_run).await?;
    w.write(sd::STS, SD_INT_MASK);
    // "program stream tag to set up stream descriptor for DMA"
    update_ctl(hda, s, SdCtl::STRM.mask(), (s.tag as u32) << 20)?;
    w.write(sd::CBL, size);
    let procen_fmt = quirks.contains(Quirks::PROCEN_FMT);
    if procen_fmt {
        update_pp(hda, caps, s.bit(), 0)?;
    }
    w.write(sd::FORMAT, CL_STREAM_FORMAT);
    if procen_fmt {
        update_pp(hda, caps, s.bit(), s.bit())?;
    }
    w.write(sd::LVI, plan.lvi());
    w.write(sd::BDLPL, bdl_addr as u32);
    w.write(sd::BDLPU, (bdl_addr >> 32) as u32);
    // "set interrupt enable bits"
    update_ctl(hda, s, SD_INT_MASK as u32, SD_INT_MASK as u32)?;
    let fifo_size = if s.playback {
        w.read(sd::FIFOSIZE).wrapping_add(1)
    } else {
        0
    };
    Ok(Prepared {
        frags: plan.len,
        fifo_size,
    })
}

/// `hda_dsp_stream_spib_config()`: enable (with the buffer size) or
/// disable the software position in buffer for `s`.
pub fn spib_config<M: Mmio>(
    hda: &M,
    caps: StreamCaps,
    s: HostStream,
    size: Option<u32>,
) -> Result<()> {
    let Some(base) = caps.spib else {
        return Ok(());
    };
    let w = Window::new(hda, base as usize);
    let pos = Reg::<u32>::new(spib::SPIB.offset + spib::STRIDE * s.index as usize);
    if size.is_none() {
        w.write(pos, 0);
    }
    update32(
        &w,
        spib::SPBFCCTL,
        s.bit(),
        if size.is_some() { s.bit() } else { 0 },
    )?;
    if let Some(n) = size {
        w.write(pos, n);
    }
    Ok(())
}

/// `hda_cl_trigger(.., SNDRV_PCM_TRIGGER_START)`: the stream's interrupt,
/// then `RUN` with the interrupt enables. The caller fenced the payload.
pub fn start<M: Mmio>(hda: &M, s: HostStream) -> Result<()> {
    update32(hda, Reg::new(SOF_HDA_INTCTL.offset), s.bit(), s.bit())?;
    update_ctl(hda, s, INT_RUN, INT_RUN)?;
    Ok(())
}

/// `hda_dsp_stream_trigger(.., SNDRV_PCM_TRIGGER_STOP)`.
pub async fn stop<H, M>(hal: &H, hda: &M, s: HostStream, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    update_ctl(hda, s, INT_RUN, 0)?;
    wait_run(hal, hda, s, false, t.stream_run).await?;
    Window::new(hda, s.sd()).write(sd::STS, SD_INT_MASK);
    update32(hda, Reg::new(SOF_HDA_INTCTL.offset), s.bit(), 0)?;
    Ok(())
}

/// `hda_data_stream_cleanup()`: SPIB off (not for ICCMAX), a capture
/// stream's `RUN` off, the BDL pointer and `SD_CTL` cleared.
pub fn cleanup<M: Mmio>(hda: &M, caps: StreamCaps, s: HostStream, iccmax: bool) -> Result<()> {
    if !iccmax {
        spib_config(hda, caps, s, None)?;
    }
    if !s.playback {
        update_ctl(hda, s, SdCtl::RUN.mask(), 0)?;
    }
    let w = Window::new(hda, s.sd());
    w.write(sd::BDLPL, 0);
    w.write(sd::BDLPU, 0);
    w.write(sd::CTL, SdCtl(0));
    Ok(())
}

/// `hda_dsp_iccmax_stream_hw_params()`: program the capture stream and
/// start it, with the LTR guard band at [`LTRP_GB_VALUE_US`]. Returns the
/// original guard band (restored by [`iccmax_restore`]).
pub fn iccmax_start<M: Mmio>(
    hda: &M,
    caps: StreamCaps,
    s: HostStream,
    plan: &ClPlan,
    bdl_addr: u64,
) -> Result<u8> {
    let original = hda.read(HDA_VS_INTEL_LTRP);
    if original == u8::MAX {
        return Err(Error::Gone);
    }
    let w = Window::new(hda, s.sd());
    w.write(sd::BDLPL, 0);
    w.write(sd::BDLPU, 0);
    w.write(sd::BDLPL, bdl_addr as u32);
    w.write(sd::BDLPU, (bdl_addr >> 32) as u32);
    w.write(sd::CBL, ICCMAX_BYTES as u32);
    w.write(sd::LVI, plan.lvi());
    update_pp(hda, caps, s.bit(), s.bit())?;
    // `snd_sof_dsp_update8(.., HDA_VS_INTEL_LTRP_GB_MASK, HDA_LTRP_GB_VALUE_US)`:
    // the value is masked to the field, so 95 lands as 31.
    let gb = (original & !LTRP_GB_MASK) | (LTRP_GB_VALUE_US & LTRP_GB_MASK);
    if gb != original {
        hda.write(HDA_VS_INTEL_LTRP, gb);
    }
    update_ctl(hda, s, SdCtl::RUN.mask(), SdCtl::RUN.mask())?;
    Ok(original & LTRP_GB_MASK)
}

/// Restore the guard band `hda_dsp_cl_boot_firmware_iccmax()` saved.
pub fn iccmax_restore<M: Mmio>(hda: &M, gb: u8) {
    let v = hda.read(HDA_VS_INTEL_LTRP);
    let new = (v & !LTRP_GB_MASK) | (gb & LTRP_GB_MASK);
    if new != v {
        hda.write(HDA_VS_INTEL_LTRP, new);
    }
}

/// `_hda_dsp_stream_get()`'s DMI L1 workaround before ACE: forbid L1
/// (`EM2.L1SEN`) for a stream that is not L1-compatible.
pub fn forbid_l1<M: Mmio>(hda: &M) -> Result<()> {
    let r = Reg::<u32>::new(regs::HDA_VS_INTEL_EM2.offset);
    update32(hda, r, regs::Em2::L1SEN.mask(), 0).map(|_| ())
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;
    use hw::dma::HostDma;
    use std::vec;

    #[test]
    fn loader_writes_payload_and_bdl() {
        let bdl = HostDma::new(vec![0u8; 4096], BusAddr(0x10_0000));
        let data = HostDma::new(vec![0u8; 0x2000], BusAddr(0x20_0000));
        let mut cl = CodeLoader::new(bdl, data).unwrap();
        cl.load(&[0xa5; 0x1000]).unwrap();
        let plan = cl.write_bdl().unwrap();
        assert_eq!(plan.len, 2);
        let (bdl, data, ic) = cl.into_buffers();
        assert!(ic.is_none());
        assert_eq!(data.bytes()[0xfff], 0xa5);
        let e1 = bdl::Entry::from_bytes(bdl.bytes()[16..32].try_into().unwrap());
        assert_eq!(
            e1,
            bdl::Entry {
                addr: 0x20_0800,
                len: 0x800,
                ioc: true
            }
        );
    }

    #[test]
    fn loader_rejects_what_does_not_fit() {
        let mk = |n| HostDma::new(vec![0u8; n], BusAddr(0x1000));
        assert!(CodeLoader::new(mk(16), mk(64)).is_err());
        let mut cl = CodeLoader::new(mk(64), mk(64)).unwrap();
        assert!(cl.load(&[0; 65]).is_err());
        assert!(cl.load(&[0; 1]).is_err());
        cl.load(&[0; 6]).unwrap();
        // 3-byte halves are not 128-byte aligned.
        assert!(matches!(
            cl.write_bdl(),
            Err(Error::Invalid(Invalid::Unaligned { .. }))
        ));
        assert!(cl.with_iccmax(mk(64), mk(100)).is_err());
    }

    #[test]
    fn skl_bdl_is_one_entry_over_the_buffer() {
        let bdl = HostDma::new(vec![0u8; 4096], BusAddr(0x10_0000));
        let data = HostDma::new(vec![0u8; 0x3_0000], BusAddr(0x20_0000));
        let mut cl = CodeLoader::new(bdl, data).unwrap();
        assert_eq!(cl.write_skl_bdl().unwrap(), bdl::SKL_CLDMA_MAX_BUFFER);
        cl.fill(&[7; 0x100]).unwrap();
        assert_eq!(cl.loaded(), 0x100);
        let (bdl, data, _) = cl.into_buffers();
        let e = bdl::Entry::from_bytes(bdl.bytes()[..16].try_into().unwrap());
        assert_eq!(
            e,
            bdl::Entry {
                addr: 0x20_0000,
                len: 0x2_0000,
                ioc: true
            }
        );
        assert_eq!(data.bytes()[0xff], 7);
        let mk = |n, at| HostDma::new(vec![0u8; n], BusAddr(at));
        let mut cl = CodeLoader::new(mk(64, 0x1000), mk(100, 0x2000)).unwrap();
        assert!(cl.write_skl_bdl().is_err(), "below one aligned unit");
        let mut cl = CodeLoader::new(mk(64, 0x1000), mk(0x1000, 0x2040)).unwrap();
        assert!(matches!(
            cl.write_skl_bdl(),
            Err(Error::Invalid(Invalid::Unaligned { addr: 0x2040 }))
        ));
        assert!(cl.fill(&[0; 0x1001]).is_err());
    }

    #[test]
    fn stream_places() {
        let s = HostStream::first_playback(7);
        assert_eq!(
            (s.index, s.tag, s.sd(), s.bit()),
            (7, 1, 0x80 + 7 * 0x20, 1 << 7)
        );
        assert_eq!(HostStream::first_capture().sd(), 0x80);
    }
}
