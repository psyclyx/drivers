//! Dynamic audio module handles for an encoder or decoder and framing.
//! linux: q6core.h avcs_cmd_dynamic_modules and
//! q6core.c q6core_avcs_load_unload_modules.
use crate::{
    Command, Encoded, Error, Reply, Result, Service,
    wire::{Writer, get32, get64},
};

/// AVCS_CMD_LOAD_MODULES.
pub const LOAD: u32 = 0x0001_2989;
/// AVCS_CMD_UNLOAD_MODULES.
pub const UNLOAD: u32 = 0x0001_298a;
/// AVCS_CMD_RSP_LOAD_MODULES.
pub const LOADED: u32 = 0x0001_298b;
/// Earliest core API used by the downstream port setup for dynamic modules.
pub const API: u32 = 5;
/// Query::State result permitting dynamic module requests.
pub const READY: u32 = 5;

/// Module class and identifier from the DSP's database.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Module {
    /// Decoder media ID.
    Decoder(u32),
    /// Encoder media ID.
    Encoder(u32),
    /// Framing module ID.
    Packetizer(u32),
    /// Deframing module ID.
    Depacketizer(u32),
}
impl Module {
    const fn parts(self) -> (u32, u32) {
        match self {
            Self::Decoder(id) => (1, id),
            Self::Encoder(id) => (2, id),
            Self::Packetizer(id) => (4, id),
            Self::Depacketizer(id) => (5, id),
        }
    }
}
/// One codec path. For a channel carrying only feedback, omit the second module.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Load(pub Module, pub Option<Module>);
impl Load {
    fn entries(self) -> impl Iterator<Item = Module> {
        core::iter::once(self.0).chain(self.1)
    }
    /// Number of paired module descriptors.
    pub const fn count(self) -> usize {
        if self.1.is_some() { 2 } else { 1 }
    }
    fn check(self) -> Result<()> {
        if self.1 == Some(self.0) || self.entries().any(|m| m.parts().1 == 0) {
            return Err(Error::Field);
        }
        Ok(())
    }
    fn packet(self, dst: &mut [u8], handles: Option<[u64; 2]>) -> Result<Encoded> {
        self.check()?;
        let mut w = Writer::new(dst);
        w.zero(12)?;
        w.u32((4 + self.count() * 20) as u32)?;
        w.u32(self.count() as u32)?;
        for (n, module) in self.entries().enumerate() {
            let (class, id) = module.parts();
            w.u32(class)?;
            w.u32(id)?;
            w.u32(0)?;
            w.u64(handles.map_or(0, |hs| hs[n]))?;
        }
        let (opcode, reply) = if handles.is_some() {
            (UNLOAD, Reply::Basic)
        } else {
            (LOAD, Reply::Service(LOADED))
        };
        Ok(Encoded::new(Service::Core, opcode, reply, w.len()))
    }
    /// Verify count, classes, IDs and returned handles before retaining
    /// them. An invalid response may still represent live modules.
    pub fn response(self, b: &[u8]) -> Result<Loaded> {
        self.check()?;
        if b.len() != 4 + self.count() * 20 || get32(b, 0)? as usize != self.count() {
            return Err(Error::Length);
        }
        let mut handles = [0; 2];
        for (n, module) in self.entries().enumerate() {
            let at = 4 + n * 20;
            if (get32(b, at)?, get32(b, at + 4)?) != module.parts() || get32(b, at + 8)? != 0 {
                return Err(Error::Field);
            }
            handles[n] = get64(b, at + 12)?;
            if handles[n] == 0 {
                return Err(Error::Handle);
            }
        }
        Ok(Loaded {
            load: self,
            handles,
        })
    }
}
impl Command for Load {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        self.packet(dst, None)
    }
}

/// Acknowledged module handles. Keep until a successful unload or reset.
#[derive(Debug, PartialEq, Eq)]
pub struct Loaded {
    load: Load,
    handles: [u64; 2],
}
impl Loaded {
    /// Handles in request order.
    pub fn handles(&self) -> &[u64] {
        &self.handles[..self.load.count()]
    }
    /// Construct an unload command retaining the original descriptors.
    pub const fn unload(&self) -> Unload<'_> {
        Unload(self)
    }
}
/// Unload one successful batch.
pub struct Unload<'a>(&'a Loaded);
impl Command for Unload<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        self.0.load.packet(dst, Some(self.0.handles))
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(4)]
fn module_reply_cannot_substitute_a_handle() {
    let wire: [u8; 24] = kani::any();
    let id: u32 = kani::any();
    let cmd = Load(Module::Packetizer(id), None);
    if let Ok(loaded) = cmd.response(&wire) {
        assert!(id != 0 && get32(&wire, 0).unwrap() == 1 && get32(&wire, 4).unwrap() == 4);
        assert!(get32(&wire, 8).unwrap() == id && get32(&wire, 12).unwrap() == 0);
        let h = get64(&wire, 16).unwrap();
        assert!(h != 0 && loaded.handles()[0] == h);
    }
}
