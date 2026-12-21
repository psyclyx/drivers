//! Preflight and program HALO memory through any register transport.
use crate::{
    Algorithm, Coefficients, Error, Firmware, Layout, Register, Space, Transport,
    memory::{END, XM},
    wire::{Control, Region},
};
use hw::{Diag, Sleep};

/// Validate the file against the selected device, including every RAM
/// destination, before changing the first register.
pub fn validate(layout: Layout, program: Firmware<'_>) -> crate::Result<()> {
    if layout == Layout::Cs40l26 && program.api != 0x0300 {
        return Err(Error::Version);
    }
    for region in program.regions() {
        if let Region::Ram {
            space,
            offset,
            bytes,
        } = region?
        {
            layout.register(space, offset, 0, bytes.len())?;
        }
    }
    Ok(())
}
/// Program all RAM blocks. The host must keep the DSP halted.
/// linux: wm_adsp_load, cl_dsp_firmware_parse.
pub async fn download<T: Transport + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    layout: Layout,
    program: Firmware<'_>,
) -> Result<(), T::Error> {
    validate(layout, program).map_err(T::image_error)?;
    for region in program.regions() {
        if let Region::Ram {
            space,
            offset,
            bytes,
        } = region.map_err(T::image_error)?
        {
            let reg = layout
                .register(space, offset, 0, bytes.len())
                .map_err(T::image_error)?;
            io.write_block(h, reg, bytes).await?;
        }
    }
    Ok(())
}

/// Resolved symbol, suitable for caching until the next DSP reset.
#[derive(Clone, Copy, Debug)]
pub struct Symbol<'a> {
    /// First register.
    pub register: Register,
    /// Metadata, borrowing the file.
    pub control: Control<'a>,
}
/// Running image's algorithm list. The first entry is the firmware.
#[derive(Clone, Copy, Debug)]
pub struct Directory<'a> {
    layout: Layout,
    algorithms: &'a [Algorithm],
}
impl<'a> Directory<'a> {
    /// Identified hardware layout.
    pub const fn layout(self) -> Layout {
        self.layout
    }
    /// Firmware ID, version and global data regions.
    pub fn firmware(self) -> Algorithm {
        self.algorithms[0]
    }
    /// All directory entries, including the firmware.
    pub const fn entries(self) -> &'a [Algorithm] {
        self.algorithms
    }
    /// Resolve an algorithm by its chip-specific identifier.
    pub fn algorithm(self, id: u32) -> crate::Result<Algorithm> {
        self.algorithms
            .iter()
            .copied()
            .find(|a| (a.id ^ id) & self.layout.id_mask() == 0)
            .ok_or(Error::Algorithm(id))
    }
    /// Resolve a control from the corresponding WMFW image. The
    /// control's full extent must fit both its algorithm and the RAM.
    pub fn symbol<'b>(
        self,
        image: Firmware<'b>,
        id: u32,
        space: Space,
        name: &[u8],
    ) -> crate::Result<Symbol<'b>> {
        let control = image.control(id, self.layout.id_mask(), space, name)?;
        let register = self.algorithm(id)?.control(self.layout, control)?;
        Ok(Symbol { register, control })
    }
    /// Validate all coefficient destinations and algorithm versions.
    pub fn validate(self, file: Coefficients<'_>) -> crate::Result<()> {
        if self.layout == Layout::Cs40l26
            && (!matches!(file.api, 0x03_0000 | 0x500) || !matches!(file.core, 2 | 4))
        {
            return Err(Error::Version);
        }
        for entry in file.blocks() {
            let block = entry?;
            self.algorithm(block.id)?.block(self.layout, block)?;
        }
        Ok(())
    }
    /// Apply a preflighted tuning file in block order.
    /// linux: wm_adsp_load_coeff, cl_dsp_coeff_file_parse.
    pub async fn apply<T: Transport + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        io: &mut T,
        h: &H,
        file: Coefficients<'_>,
    ) -> Result<(), T::Error> {
        self.validate(file).map_err(T::image_error)?;
        for entry in file.blocks() {
            let block = entry.map_err(T::image_error)?;
            let alg = self.algorithm(block.id).map_err(T::image_error)?;
            let reg = alg.block(self.layout, block).map_err(T::image_error)?;
            io.write_block(h, reg, block.bytes).await?;
        }
        Ok(())
    }
}

/// Read the firmware and algorithm table and validate its final sentinel.
/// Storage includes the firmware entry. linux: wm_halo_setup_algs,
/// cl_dsp_coeff_init. A partial table is never returned as a directory.
pub async fn discover<'a, T: Transport + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    layout: Layout,
    storage: &'a mut [Algorithm],
) -> Result<Directory<'a>, T::Error> {
    let count = io.read(h, XM.at(9, 4)).await? as usize;
    let max = (layout.window(Space::X).1 as usize - 44) / 24;
    if count > max || (layout == Layout::Cs40l26 && count > 32) {
        return Err(T::image_error(Error::Directory));
    }
    let active = storage
        .get_mut(..=count)
        .ok_or_else(|| T::image_error(Error::Capacity))?;
    let mut reg = XM.at(3, 4);
    for i in 0..=count {
        let mut data = [0; 24];
        io.read_block(h, reg, &mut data).await?;
        let alg = Algorithm::decode(&data);
        if alg.id == 0
            || alg.id > 0xff_ffff
            || active[..i]
                .iter()
                .any(|a| (a.id ^ alg.id) & layout.id_mask() == 0)
        {
            return Err(T::image_error(Error::Directory));
        }
        active[i] = alg;
        reg = reg.at(if i == 0 { 7 } else { 6 }, 4);
    }
    if io.read(h, reg).await? != END {
        return Err(T::image_error(Error::Directory));
    }
    Ok(Directory {
        layout,
        algorithms: active,
    })
}
