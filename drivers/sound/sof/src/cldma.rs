//! Skylake and Kabylake's code-loader DMA (`hda-loader-skl.c`): an HD
//! Audio-shaped stream descriptor inside the DSP BAR
//! ([`CL_SD_BASE`](crate::regs::CL_SD_BASE)) with its own software
//! position in buffer, fed one buffer at a time. Later chips load through
//! a host stream of BAR 0 instead ([`crate::loader`]).
//!
//! Like [`crate::loader`], these are free functions over the register
//! handle (BAR 4); the memory is the caller's [`CodeLoader`](crate::CodeLoader)
//! (one BDL entry over its image buffer,
//! [`CodeLoader::write_skl_bdl`](crate::CodeLoader::write_skl_bdl)). The
//! controller sequences them ([`Controller::boot`](crate::Controller::boot)
//! on a [`Boot::SklClDma`](crate::Boot::SklClDma) chip).
//!
//! Linux waits for each buffer's completion on the `ADSPIS.CL_DMA`
//! interrupt (`hda->code_loading`, cleared by `hda_dsp_check_ipc_irq()`).
//! Here the wait polls `ADSPIS.CL_DMA`; as a polled level would still read
//! the previous buffer's completion, [`setup`] and [`wait_buffer`]
//! acknowledge `SD_STS` (write one to clear), which Linux never needs to.

use hw::wait::{self, Bound};
use hw::{Diag, Mmio, Reg, Sleep};

use crate::ctrl::Timeouts;
use crate::dsp::update32;
use crate::error::{Error, Fault, Result, Wait};
use crate::regs::{
    Adspi, CL_SPBFCCTL_SPIBE, HDA_CL_SD_BDLPL, HDA_CL_SD_BDLPU, HDA_CL_SD_CBL, HDA_CL_SD_CTL,
    HDA_CL_SD_LVI, HDA_CL_SD_STS, HDA_DSP_REG_ADSPIC, HDA_DSP_REG_ADSPIS, SD_INT_COMPLETE,
    SD_INT_MASK, SOF_HDA_ADSP_REG_CL_SPBFIFO_SPBFCCTL, SOF_HDA_ADSP_REG_CL_SPBFIFO_SPIB, SdCtl,
};

/// `HDA_CL_SD_CTL_STRM(1)`: the stream number the ROM listens on.
pub const CL_STREAM: u32 = 1;

const fn raw<T>(r: Reg<T>) -> Reg<u32> {
    Reg::new(r.offset)
}

/// `SD_CTL`'s interrupt enables (`HDA_CL_SD_CTL_INT_MASK`).
const INT: u32 = SD_INT_MASK as u32;

/// `cl_skl_cldma_stream_run()`: set or clear `RUN` and wait for it to
/// follow (Linux polls 300 times 3 µs apart and only logs a failure; the
/// caller decides whether to ignore it).
pub async fn stream_run<H, M>(hal: &H, dsp: &M, on: bool, bound: Bound) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    let run = SdCtl::RUN.mask();
    update32(dsp, raw(HDA_CL_SD_CTL), run, if on { run } else { 0 })?;
    wait::bit(
        hal,
        Wait::StreamRun,
        dsp,
        HDA_CL_SD_CTL,
        SdCtl::RUN,
        on,
        bound,
    )
    .await?;
    Ok(())
}

/// [`stream_run`] whose failure Linux only logs (`dev_err` "failed to set
/// Run bit"): ignored, except that a departed device is reported.
async fn stream_run_logged<H, M>(hal: &H, dsp: &M, on: bool, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    match stream_run(hal, dsp, on, t.cl_dma_run).await {
        Err(Error::Gone) => Err(Error::Gone),
        r => {
            hw::ignore(hal, Wait::StreamRun, r);
            Ok(())
        }
    }
}

/// `cl_skl_cldma_stream_clear()`: `RUN` off, the interrupt enables and
/// stream number cleared, the BDL pointer, `CBL` and `LVI` zeroed.
pub async fn clear<H, M>(hal: &H, dsp: &M, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    stream_run_logged(hal, dsp, false, t).await?;
    update32(dsp, raw(HDA_CL_SD_CTL), INT, 0)?;
    update32(dsp, raw(HDA_CL_SD_CTL), SdCtl::STRM.mask(), 0)?;
    dsp.write(HDA_CL_SD_BDLPL, 0);
    dsp.write(HDA_CL_SD_BDLPU, 0);
    dsp.write(HDA_CL_SD_CBL, 0);
    dsp.write32(HDA_CL_SD_LVI.offset, 0);
    Ok(())
}

/// `cl_skl_cldma_setup_controller()`: [`clear`], then the BDL pointer
/// (`HDA_CL_SD_BDLPLBA`: 128-byte aligned), `CBL` = the buffer, `LVI` =
/// `frags - 1`, the interrupt enables and stream number 1. A completion
/// left from an earlier boot is acknowledged first (see the module docs).
pub async fn setup<H, M>(
    hal: &H,
    dsp: &M,
    bdl_addr: u64,
    bufsize: u32,
    frags: u16,
    t: &Timeouts,
) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    clear(hal, dsp, t).await?;
    dsp.write(HDA_CL_SD_STS, SD_INT_MASK);
    dsp.write(HDA_CL_SD_BDLPL, (bdl_addr as u32) & !0x7f);
    dsp.write(HDA_CL_SD_BDLPU, (bdl_addr >> 32) as u32);
    dsp.write(HDA_CL_SD_CBL, bufsize);
    dsp.write32(HDA_CL_SD_LVI.offset, u32::from(frags.saturating_sub(1)));
    update32(dsp, raw(HDA_CL_SD_CTL), INT, INT)?;
    update32(
        dsp,
        raw(HDA_CL_SD_CTL),
        SdCtl::STRM.mask(),
        CL_STREAM << SdCtl::STRM.shift,
    )?;
    Ok(())
}

/// `cl_skl_cldma_set_intr()`: `ADSPIC.CL_DMA`.
pub fn set_intr<M: Mmio>(dsp: &M, on: bool) -> Result<()> {
    let m = Adspi::CL_DMA.mask();
    update32(dsp, raw(HDA_DSP_REG_ADSPIC), m, if on { m } else { 0 }).map(|_| ())
}

/// `cl_skl_cldma_setup_spb()`: `SPIBE` on and `SPIB` = `size`, the bytes
/// of the buffer the DMA may take.
pub fn setup_spb<M: Mmio>(dsp: &M, size: u32) -> Result<()> {
    update32(
        dsp,
        SOF_HDA_ADSP_REG_CL_SPBFIFO_SPBFCCTL,
        CL_SPBFCCTL_SPIBE,
        CL_SPBFCCTL_SPIBE,
    )?;
    dsp.write(SOF_HDA_ADSP_REG_CL_SPBFIFO_SPIB, size);
    Ok(())
}

/// `cl_skl_cldma_cleanup_spb()`.
pub fn cleanup_spb<M: Mmio>(dsp: &M) -> Result<()> {
    update32(
        dsp,
        SOF_HDA_ADSP_REG_CL_SPBFIFO_SPBFCCTL,
        CL_SPBFCCTL_SPIBE,
        0,
    )?;
    dsp.write(SOF_HDA_ADSP_REG_CL_SPBFIFO_SPIB, 0);
    Ok(())
}

/// `cl_cleanup_skl()`'s register half: SPIB off, the stream cleared.
pub async fn cleanup<H, M>(hal: &H, dsp: &M, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    cleanup_spb(dsp)?;
    clear(hal, dsp, t).await
}

/// `cl_skl_cldma_fill_buffer()`'s register half, after the caller copied
/// `size` bytes into the buffer and fenced: the completion interrupt (for
/// every fill but the last), `SPIB`, and `RUN`.
pub async fn hand_over<H, M>(hal: &H, dsp: &M, size: u32, last: bool, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    // The last fill disables the interrupt before the copy in Linux; the
    // copy touches no register, so here it is the first write either way.
    set_intr(dsp, !last)?;
    setup_spb(dsp, size)?;
    stream_run_logged(hal, dsp, true, t).await
}

/// `cl_skl_cldma_wait_interruptible()`: wait for `ADSPIS.CL_DMA`, then
/// require `SD_STS` to say the buffer completed ("cldma copy failed"
/// otherwise), and acknowledge it.
pub async fn wait_buffer<H, M>(hal: &H, dsp: &M, bound: Bound) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    let cl = Adspi::CL_DMA.mask();
    wait::until(hal, Wait::ClDma, bound, || {
        match dsp.read(HDA_DSP_REG_ADSPIS).0 {
            u32::MAX => Some(Err(Error::Gone)),
            v if v & cl != 0 => Some(Ok(())),
            _ => None,
        }
    })
    .await??;
    let sts = dsp.read(HDA_CL_SD_STS);
    if sts == u8::MAX {
        return Err(Error::Gone);
    }
    dsp.write(HDA_CL_SD_STS, sts & SD_INT_MASK);
    if sts & SD_INT_COMPLETE == 0 {
        return Err(Fault::ClDma { sts }.into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regs;

    #[test]
    fn registers_sit_where_linux_puts_them() {
        // SOF_HDA_ADSP_LOADER_BASE + SOF_HDA_ADSP_REG_SD_*.
        assert_eq!(HDA_CL_SD_CTL.offset, 0x80);
        assert_eq!(HDA_CL_SD_STS.offset, 0x83);
        assert_eq!(HDA_CL_SD_CBL.offset, 0x88);
        assert_eq!(HDA_CL_SD_LVI.offset, 0x8c);
        assert_eq!(HDA_CL_SD_BDLPL.offset, 0x98);
        assert_eq!(HDA_CL_SD_BDLPU.offset, 0x9c);
        // SOF_DSP_REG_CL_SPBFIFO + SOF_HDA_ADSP_REG_CL_SPBFIFO_*.
        assert_eq!(SOF_HDA_ADSP_REG_CL_SPBFIFO_SPBFCCTL.offset, 0xa4);
        assert_eq!(SOF_HDA_ADSP_REG_CL_SPBFIFO_SPIB.offset, 0xa8);
        // HDA_CL_SD_CTL_STRM(1), HDA_CL_SD_CTL_INT_MASK.
        assert_eq!(CL_STREAM << SdCtl::STRM.shift, 1 << 20);
        assert_eq!(INT, 0x1c);
        assert_eq!(Adspi::CL_DMA.mask(), 2);
        assert_eq!(
            hw::regmap::lookup(regs::DSP, 0x83).unwrap().reg.name,
            "HDA_CL_SD_STS"
        );
        assert_eq!(
            hw::regmap::lookup(regs::DSP, 0x9010).unwrap().reg.name,
            "SKL_SRAM_WINDOWS"
        );
    }
}
