//! Everything that can go wrong, as data.
//!
//! A firmware framebuffer has no registers: nothing to time out on and
//! nothing that can vanish from the bus, so the vocabulary has no `Wait`
//! block (its label is `hw::error::Never`) and nothing here returns
//! `Error::Gone`. Every error is a description the drivers refuse.

hw::errors! {
    /// Out-of-range fields (`drm_sysfb_get_validated_*`,
    /// `simpledrm_device_create`, `sysfb_create_simplefb`).
    pub enum Invalid {
        /// Width zero or above `U16_MAX`.
        Width(u64) => "framebuffer width {} not in 1..=65535",
        /// Height zero or above `U16_MAX`.
        Height(u64) => "framebuffer height {} not in 1..=65535",
        /// Stride zero, above `INT_MAX`, above `size / height`, or shorter
        /// than a line of pixels (`max`: the largest the memory allows).
        Stride { stride: u64, max: u64 } => "framebuffer stride {stride} not in line..={max}",
        /// No framebuffer base address ("inaccessible VRAM base").
        NoBase => "framebuffer has no base address",
        /// No framebuffer memory (size 0).
        NoMemory => "framebuffer has no memory",
        /// `height * stride` is larger than the memory ("VRAM smaller than
        /// advertised", "framebuffer size ... exceeds memory range").
        VramTooSmall { need: u64, have: u64 } => "framebuffer needs {need} bytes, memory has {have}",
        /// The page-aligned framebuffer end overflows the address space.
        TooLarge => "framebuffer's page-aligned size overflows",
    }
    /// Descriptions the drivers do not bind.
    pub enum Unsupported {
        /// `screen_info` describes neither a VESA nor an EFI linear
        /// framebuffer (text mode, nothing, a platform-specific type).
        VideoType(u8) => "video type {:#04x} has no linear framebuffer",
        /// A palette (`lfb_depth <= 8`): neither `efidrm` nor `simplefb`
        /// binds one.
        Indexed => "indexed-colour framebuffer",
        /// A direct-colour layout `efidrm` has no format for.
        Layout => "framebuffer pixel layout has no DRM format",
        /// A `simple-framebuffer` `format` string not in `SIMPLEFB_FORMATS`.
        FormatName => "unknown simple-framebuffer format",
    }
}
