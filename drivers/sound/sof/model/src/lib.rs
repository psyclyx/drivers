//! # halos-sof-model
//!
//! A software Intel audio DSP behind its two BARs, implementing
//! [`sim::Device`], for testing `halos-sof`:
//!
//! * BAR 0 (at offset 0): the HD Audio controller as SOF sees it: `GCAP`
//!   with the stream counts, `GCTL.CRST` following writes after a latency,
//!   the capability list (`LLCH` → processing pipe at `0x800` → SPIB at
//!   `0x700` → multi-link at `0xc00`), `INTCTL`/`INTSTS` (with `GIS`
//!   computed from stream status and the DSP's IPC), the stream
//!   descriptors (reset, run, status write-one-to-clear, FIFO size), the
//!   processing pipe and SPIB registers, `EM2`, `LTRP` and `D0I3C`
//!   (command in progress for a latency);
//! * BAR 4 (at [`DSP_BAR`]): the DSP: cAVS `ADSPCS` (power follows `SPA`
//!   after a latency per core; reset and stall immediate) or ACE
//!   `HFDSSCS`/`HFPWRCTL`/`DSP2CXCTL` and the interrupt IP pointer; the
//!   chip's IPC doorbell layout with its write-one-to-clear bits; the ROM
//!   status register; the SRAM windows the mailboxes live in (Skylake's
//!   at `0x8000`); Skylake's code-loader DMA (`SD_*` at `0x80`, `SPIB`):
//!   while running with `SPIBE` it moves the bytes up to `SPIB` from the
//!   one-entry BDL to the ROM, wraps at `CBL` and raises `SD_STS`
//!   completion and `ADSPIS.CL_DMA`;
//! * a ROM: a purge request in the host doorbell plus core 0 running is
//!   acknowledged (`DONE`) and the FSR goes to `INIT_DONE`; when the host
//!   runs a playback stream with the requested tag the ROM pulls the BDL
//!   and the image over DMA from the bus, checks it starts with the
//!   configured magic, and enters the firmware (`FW_ENTERED`, or a ROM
//!   error code); a Skylake ROM needs no purge request: it initialises
//!   when core 0 starts and takes the image over the code-loader DMA until
//!   the length the image declares after its magic;
//! * a minimal SOF firmware: `FW_READY` (IPC3: `sof_ipc_fw_ready` with
//!   its window list in the inbox; IPC4: the notification), then the
//!   message protocol: IPC3 replies in the host box (`PM_GATE` compact or
//!   not, `CTX_SAVE`, `CORE_ENABLE`, a test flood echo, `MEM_USAGE` with a
//!   payload, anything else `-EINVAL`), IPC4 replies through the firmware
//!   doorbell (`FW_CONFIG` tuples, `SET_DX`, `SET_D0IX`,
//!   `LOAD_LIBRARY_PREPARE` (or status 2 without
//!   [`ModelConfig::library_prepare`]), `LOAD_LIBRARY` reading the library
//!   over the host stream its DMA id names ([`SofModel::libraries`];
//!   kept across an IMR boot, whose `FW_READY` then says so), unknown
//!   types status 2), notifications and crashes
//!   ([`SofModel::notify3`], [`SofModel::notify4`], [`SofModel::panic`]);
//! * configuration space ([`pci_config`]) with the class SOF checks;
//! * faults ([`Fault`], [`SofModel::inject`]) and surprise removal
//!   ([`SofModel::vanish`]).
//!
//! The model decodes with `sof`'s register offsets and wire codecs; its
//! behaviour is written here, from the hardware and firmware side.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(
    clippy::std_instead_of_core,
    clippy::alloc_instead_of_core,
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss,
    clippy::many_single_char_names
)]

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::time::Duration;

use hda_core::regs::{CapHdr, caps};
use hda_spec::{BDL_ENTRY_SIZE, BdlEntry};
use hw::pci::{PciId, PciKey, vendor};
use hw::{BusAddr, Instant};
use sim::pci::ConfigBytes;
use sim::{Ctx, Device, Presence, Width};
use sof::quirks::{Boot, ChipInfo, IPC_BUSY, IpcLayout, IpcType};
use sof::regs;
use sof::wire::ipc3::{self, CmdHdr, FwReady, FwVersion, Region, WindowElem};
use sof::wire::ipc4::{self, Header};
use sof::wire::oops::{PanicInfo, XtensaOops};

/// Where BAR 4 sits in the model's address space.
pub const DSP_BAR: usize = 0x0100_0000;
/// BAR 0's size.
pub const HDA_BAR_SIZE: usize = 0x4000;
/// BAR 4's size.
pub const DSP_BAR_SIZE: usize = 0x0020_0000;
/// Where the processing pipe capability sits in BAR 0.
pub const PP_CAP: usize = 0x800;
/// Where the SPIB capability sits.
pub const SPIB_CAP: usize = 0x700;
/// Where the multi-link capability sits.
pub const ML_CAP: usize = 0xc00;

/// A capability header naming `id` with `next` as the following entry.
fn cap_hdr(id: u32, next: usize) -> u32 {
    CapHdr(0)
        .with(CapHdr::ID, id)
        .with(CapHdr::NXT_PTR, next as u32)
        .0
}
/// The interrupt IP pointer an ACE model reports (`HFINTIPPTR`).
pub const ACE_INT_PTR: usize = 0x1800;
/// The image magic the model's ROM checks by default (as a signed CSS
/// image would start with its manifest).
pub const IMAGE_MAGIC: &[u8; 4] = b"$CPD";

/// What the DSP is and how fast it reacts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// PCI device id (`8086:xxxx`); picks the chip row.
    pub device_id: u16,
    /// The IPC version the firmware speaks.
    pub ipc: IpcType,
    /// `GCAP.ISS`.
    pub num_capture: u8,
    /// `GCAP.OSS`.
    pub num_playback: u8,
    /// `GCTL.CRST` following a write.
    pub link_latency: Duration,
    /// `CPA` following `SPA` (cores, the ACE subsystem and domain).
    pub core_latency: Duration,
    /// The ROM acknowledging a purge request.
    pub rom_latency: Duration,
    /// The ROM entering the firmware after the download.
    pub fw_latency: Duration,
    /// `FW_READY` after `FW_ENTERED`.
    pub ready_latency: Duration,
    /// The firmware handling a message.
    pub ipc_latency: Duration,
    /// `D0I3C.CIP` set after a write.
    pub d0i3_latency: Duration,
    /// The image must start with these bytes, or the ROM reports error 44
    /// ("signature verification failed").
    pub image_magic: Vec<u8>,
    /// The IPC3 firmware's version (ABI in it).
    pub fw_version: FwVersion,
    /// IPC3 `SOF_IPC_INFO_*` flags of `FW_READY`.
    pub fw_flags: u64,
    /// The IPC4 firmware.s version.
    pub ipc4_version: [u16; 4],
    /// The IPC4 firmware knows `LOAD_LIBRARY_PREPARE` (otherwise it
    /// answers status 2, "unknown message type", and loading is one step).
    pub library_prepare: bool,
}

impl ModelConfig {
    /// A Tigerlake-LP (`0xa0c8`) speaking IPC3.
    #[must_use]
    pub fn tgl() -> Self {
        Self {
            device_id: 0xa0c8,
            ipc: IpcType::Ipc3,
            num_capture: 7,
            num_playback: 9,
            link_latency: Duration::from_micros(20),
            core_latency: Duration::from_micros(30),
            rom_latency: Duration::from_micros(200),
            fw_latency: Duration::from_micros(500),
            ready_latency: Duration::from_micros(300),
            ipc_latency: Duration::from_micros(40),
            d0i3_latency: Duration::from_micros(20),
            image_magic: IMAGE_MAGIC.to_vec(),
            fw_version: FwVersion {
                major: 2,
                minor: 2,
                micro: 6,
                build: 1,
                tag: *b"v2.2\0\0",
                abi: ipc3::Abi(ipc3::ABI_VERSION),
                src_hash: 0x5eed_cafe,
            },
            fw_flags: ipc3::info::D3_PERSISTENT,
            ipc4_version: [2, 12, 0, 1],
            library_prepare: true,
        }
    }

    /// The same chip speaking IPC4.
    #[must_use]
    pub fn tgl_ipc4() -> Self {
        Self {
            ipc: IpcType::Ipc4,
            ..Self::tgl()
        }
    }

    /// An Apollolake (`0x5a98`, cAVS 1.5 IPC layout) speaking IPC3.
    #[must_use]
    pub fn apl() -> Self {
        Self {
            device_id: 0x5a98,
            num_capture: 6,
            num_playback: 7,
            ..Self::tgl()
        }
    }

    /// A Cannonlake (`0x9dc8`) speaking IPC3.
    #[must_use]
    pub fn cnl() -> Self {
        Self {
            device_id: 0x9dc8,
            ..Self::tgl()
        }
    }

    /// An Icelake (`0x34c8`): ICCMAX download, HPRO core.
    #[must_use]
    pub fn icl() -> Self {
        Self {
            device_id: 0x34c8,
            ..Self::tgl()
        }
    }

    /// A Meteorlake (`0x7e28`), IPC4.
    #[must_use]
    pub fn mtl() -> Self {
        Self {
            device_id: 0x7e28,
            ipc: IpcType::Ipc4,
            num_capture: 5,
            num_playback: 9,
            ..Self::tgl()
        }
    }

    /// A Lunarlake (`0xa828`), IPC4.
    #[must_use]
    pub fn lnl() -> Self {
        Self {
            device_id: 0xa828,
            ..Self::mtl()
        }
    }

    /// A Pantherlake (`0xe428`), IPC4 (`HFPWRCTL2`).
    #[must_use]
    pub fn ptl() -> Self {
        Self {
            device_id: 0xe428,
            ..Self::mtl()
        }
    }

    /// A Skylake-LP (`0x9d70`): IPC4 only, the code-loader DMA in BAR 4.
    #[must_use]
    pub fn skl() -> Self {
        Self {
            device_id: 0x9d70,
            ipc: IpcType::Ipc4,
            num_capture: 7,
            num_playback: 9,
            ..Self::tgl()
        }
    }

    /// A Kabylake-LP (`0x9d71`): Skylake's row.
    #[must_use]
    pub fn kbl() -> Self {
        Self {
            device_id: 0x9d71,
            ..Self::skl()
        }
    }

    /// The chip row Linux's tables give this device.
    #[must_use]
    pub fn chip(&self) -> &'static ChipInfo {
        sof::board_for(key(self.device_id))
            .expect("model device id in the SOF tables")
            .chip
    }
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self::tgl()
    }
}

fn key(device: u16) -> PciKey {
    PciKey {
        class: 0x04_0100,
        ..PciKey::new(PciId::new(vendor::INTEL, device))
    }
}

/// A fault to inject. Faults stay until [`SofModel::clear_faults`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `GCTL.CRST` never follows a write.
    LinkStuck,
    /// No core ever reports power (`CPA`).
    CoresNeverPower,
    /// The ROM never acknowledges a purge request.
    RomNoAck,
    /// The ROM acknowledges but stays short of `INIT_DONE` for this many
    /// purge requests.
    RomInitFails(u32),
    /// The download never completes (`FW_ENTERED` never shows).
    NoFwEntered,
    /// The firmware never sends `FW_READY`.
    NoFwReady,
    /// IPC3 `FW_READY` from an incompatible ABI (4.0.0).
    BadAbi,
    /// The firmware takes messages and never answers.
    NoReply,
    /// The next IPC4 replies carry this status.
    ReplyStatus(u32),
    /// The next IPC3 replies carry this error.
    ReplyError(i32),
    /// `D0I3C.CIP` never clears.
    D0i3Stuck,
    /// Skylake's code-loader DMA never moves a byte.
    ClDmaStuck,
    /// Skylake's code-loader DMA ends a buffer with a FIFO error instead
    /// of completing it.
    ClDmaFifoError,
}

/// A message the firmware received.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Received {
    /// The doorbell value (IPC4 primary, or IPC3 compact bits).
    pub primary: u32,
    /// The extension word.
    pub extension: u32,
    /// The mailbox bytes (IPC3: the message; IPC4: the payload).
    pub payload: Vec<u8>,
}

/// One message from the firmware waiting for the doorbell.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Outgoing {
    primary: u32,
    ext: u32,
    payload: Vec<u8>,
    at: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Rom {
    /// No purge request.
    Idle,
    /// A purge request (stream tag, or `None` for an IMR boot) waiting for
    /// core 0.
    Requested(Option<u8>),
    /// Acknowledged; waiting for the code-loader stream with this tag.
    WaitingDma(u8),
    /// Initialised (Skylake); taking the image over the code-loader DMA.
    WaitingClDma,
    /// Downloaded; entering.
    Loading,
    /// The firmware runs.
    Running,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Ev {
    Link(bool),
    Cores,
    Subsystem,
    Domain,
    Primary,
    RomAck,
    FwEntered,
    FwReady,
    Message,
    D0i3,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Sd {
    ctl: u32,
    sts: u8,
    lpib: u32,
    cbl: u32,
    lvi: u16,
    fifow: u16,
    format: u16,
    bdlpl: u32,
    bdlpu: u32,
}

/// The software DSP.
#[derive(Debug)]
pub struct SofModel {
    cfg: ModelConfig,
    chip: &'static ChipInfo,
    bar0: Presence,
    bar4: Presence,
    faults: Vec<Fault>,
    events: BTreeSet<(Instant, Ev)>,
    // BAR 0
    crst: bool,
    unsol: bool,
    intctl: u32,
    sds: Vec<Sd>,
    ppctl: u32,
    spbfcctl: u32,
    spib: Vec<u32>,
    em2: u32,
    ltrp: u8,
    d0i3c: u8,
    plain0: BTreeMap<usize, u32>,
    // BAR 4
    adspcs: u32,
    adspic: u32,
    hfdsscs: u32,
    hfpwrctl: u32,
    hfpwrsts: u32,
    dsp2cxctl: u32,
    inten: u32,
    hfhipcie: u32,
    req: u32,
    req_ext: u32,
    ack: u32,
    target: u32,
    target_ext: u32,
    tda: u32,
    ipcctl: u32,
    fsr: u32,
    rom_error: u32,
    plain4: BTreeMap<usize, u32>,
    sram_base: usize,
    sram: Vec<u8>,
    // Skylake's code-loader DMA in BAR 4
    cl: Sd,
    cl_spbfcctl: u32,
    cl_spib: u32,
    cl_pos: u32,
    // ROM and firmware
    rom: Rom,
    purges: u32,
    downloaded: Vec<u8>,
    persisted: bool,
    /// Skylake: the ROM initialises the next time core 0 starts.
    rom_armed: bool,
    /// The running firmware came from IMR (libraries kept).
    imr_boot: bool,
    libraries: Vec<(u8, Vec<u8>)>,
    outbox: VecDeque<Outgoing>,
    received: Vec<Received>,
    pending_req: Option<(u32, u32)>,
    boots: u32,
    in_d0i3: bool,
    gated: Option<u32>,
}

impl SofModel {
    /// A DSP built from `cfg`, powered off, its link in reset.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let chip = cfg.chip();
        let n = (cfg.num_capture + cfg.num_playback) as usize;
        let sram_base = chip.window(0) as usize;
        Self {
            chip,
            bar0: Presence::new(HDA_BAR_SIZE),
            bar4: Presence::new(DSP_BAR_SIZE),
            faults: Vec::new(),
            events: BTreeSet::new(),
            crst: false,
            unsol: false,
            intctl: 0,
            sds: vec![Sd::default(); n],
            ppctl: 0,
            spbfcctl: 0,
            spib: vec![0; n],
            em2: regs::Em2::L1SEN.mask(),
            ltrp: 0x20,
            d0i3c: 0,
            plain0: BTreeMap::new(),
            adspcs: 0,
            adspic: 0,
            hfdsscs: 0,
            hfpwrctl: 0,
            hfpwrsts: 0,
            dsp2cxctl: 0,
            inten: 0,
            hfhipcie: 0,
            req: 0,
            req_ext: 0,
            ack: 0,
            target: 0,
            target_ext: 0,
            tda: 0,
            ipcctl: 0,
            fsr: 0,
            rom_error: 0,
            plain4: BTreeMap::new(),
            sram_base,
            sram: vec![0; 4 * (chip.window(1) - chip.window(0)) as usize],
            cl: Sd::default(),
            cl_spbfcctl: 0,
            cl_spib: 0,
            cl_pos: 0,
            rom: Rom::Idle,
            purges: 0,
            downloaded: Vec::new(),
            persisted: false,
            rom_armed: true,
            imr_boot: false,
            libraries: Vec::new(),
            outbox: VecDeque::new(),
            received: Vec::new(),
            pending_req: None,
            boots: 0,
            in_d0i3: false,
            gated: None,
            cfg,
        }
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// The chip row.
    #[must_use]
    pub const fn chip(&self) -> &'static ChipInfo {
        self.chip
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }
    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }
    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }
    /// Surprise removal: both BARs read all ones from now on.
    pub fn vanish(&mut self) {
        self.bar0.vanish();
        self.bar4.vanish();
    }
    /// The bytes the ROM pulled over the code loader.
    #[must_use]
    pub fn downloaded(&self) -> &[u8] {
        &self.downloaded
    }
    /// The libraries the firmware loaded: `(lib_id, the bytes it read)`.
    #[must_use]
    pub fn libraries(&self) -> &[(u8, Vec<u8>)] {
        &self.libraries
    }
    /// Every message the firmware received, in order.
    #[must_use]
    pub fn received(&self) -> &[Received] {
        &self.received
    }
    /// How many times the firmware sent `FW_READY`.
    #[must_use]
    pub const fn boots(&self) -> u32 {
        self.boots
    }
    /// Is the firmware running?
    #[must_use]
    pub fn running(&self) -> bool {
        self.rom == Rom::Running
    }
    /// Is the DSP in D0i3 (`D0I3C.I3` with no command in progress)?
    #[must_use]
    pub const fn in_d0i3(&self) -> bool {
        self.in_d0i3
    }
    /// `ADSPCS` (cAVS core state).
    #[must_use]
    pub const fn adspcs(&self) -> u32 {
        self.adspcs
    }
    /// `EM2` (DMI L1).
    #[must_use]
    pub const fn em2(&self) -> u32 {
        self.em2
    }
    /// The processing pipe control word.
    #[must_use]
    pub const fn ppctl(&self) -> u32 {
        self.ppctl
    }
    /// The LTR guard band byte.
    #[must_use]
    pub const fn ltrp(&self) -> u8 {
        self.ltrp
    }

    fn schedule(&mut self, at: Instant, ev: Ev) {
        self.events.insert((at, ev));
    }

    fn sram_at(&self, off: usize) -> Option<usize> {
        off.checked_sub(self.sram_base)
            .filter(|&o| o + 4 <= self.sram.len())
    }

    fn sram_write(&mut self, off: u32, bytes: &[u8]) {
        if let Some(o) = self.sram_at(off as usize) {
            let end = (o + bytes.len()).min(self.sram.len());
            self.sram[o..end].copy_from_slice(&bytes[..end - o]);
        }
    }

    fn sram_read(&self, off: u32, len: usize) -> Vec<u8> {
        let Some(o) = self.sram_at(off as usize) else {
            return vec![0; len];
        };
        let end = (o + len).min(self.sram.len());
        let mut v = self.sram[o..end].to_vec();
        v.resize(len, 0);
        v
    }

    fn fsr_write(&mut self, state: u32, module: u32) {
        let v = state | (module << 28);
        self.fsr = v;
        if !self.chip.ip.is_ace() {
            let at = self.chip.rom_status_reg.offset as u32;
            self.sram_write(at, &v.to_le_bytes());
        }
    }

    fn rom_error_write(&mut self, e: u32) {
        self.rom_error = e;
        if !self.chip.ip.is_ace() {
            let at = self.chip.rom_status_reg.offset as u32 + 4;
            self.sram_write(at, &e.to_le_bytes());
        }
    }

    // --------------------------------------------------------------
    // The firmware's side of the doorbells
    // --------------------------------------------------------------

    /// Queue an IPC3 notification (`cmd`, body after the header).
    pub fn notify3(&mut self, cmd: u32, body: &[u8]) {
        let size = (CmdHdr::SIZE + body.len()) as u32;
        let mut p = CmdHdr::new(size, cmd).to_bytes().to_vec();
        p.extend_from_slice(body);
        let at = self.chip.mailbox_uplink();
        self.outbox.push_back(Outgoing {
            primary: 0,
            ext: 0,
            payload: p,
            at,
        });
    }

    /// Queue an IPC4 message (a notification or a reply) with its inbox
    /// payload.
    pub fn notify4(&mut self, h: Header, payload: &[u8]) {
        let at = self.chip.mailbox_uplink();
        self.outbox.push_back(Outgoing {
            primary: h.primary,
            ext: h.extension,
            payload: payload.to_vec(),
            at,
        });
    }

    /// Crash: IPC3 writes an Xtensa oops, panic info and stack to the
    /// exception window and rings the panic doorbell; IPC4 sends
    /// `EXCEPTION_CAUGHT`. The firmware stops.
    pub fn panic(&mut self, code: ipc3::PanicCode) {
        match self.cfg.ipc {
            IpcType::Ipc3 => {
                let at = self.exception_offset();
                let oops = XtensaOops {
                    arch: 0x5854_454e,
                    totalsize: sof::wire::oops::XTENSA_OOPS_SIZE as u32,
                    stackptr: 0xbe0f_f000,
                    exccause: 9,
                    excvaddr: 0x0000_dead,
                    ps: 0x60020,
                    epc: [0xbe01_0234, 0, 0, 0, 0, 0, 0],
                    ..XtensaOops::default()
                };
                let mut name = [0u8; 32];
                name[..13].copy_from_slice(b"src/ipc/ipc.c");
                let info = PanicInfo {
                    code: code.value(),
                    filename: name,
                    linenum: 412,
                };
                let mut p = oops.to_bytes().to_vec();
                p.extend_from_slice(&info.to_bytes());
                for i in 0..32u32 {
                    p.extend_from_slice(&(0xbe0f_f000 + 4 * i).to_le_bytes());
                }
                self.sram_write(at, &p);
                let ext = at - regs::sram_window(0);
                self.outbox.clear();
                self.outbox.push_front(Outgoing {
                    primary: code.value(),
                    ext,
                    payload: Vec::new(),
                    at: 0,
                });
            }
            IpcType::Ipc4 => {
                self.outbox.clear();
                self.outbox.push_front(Outgoing {
                    primary: Header::notification(10, 0).primary,
                    ext: 0,
                    payload: Vec::new(),
                    at: 0,
                });
            }
        }
        self.rom_error_write(0xBEEF_0000);
        self.rom = Rom::Loading; // stops answering
        self.pending_req = None;
    }

    fn exception_offset(&self) -> u32 {
        self.chip.window(2) + 0x800
    }

    fn fw_ready(&mut self) {
        if self.has(Fault::NoFwReady) {
            return;
        }
        self.rom = Rom::Running;
        self.boots += 1;
        self.persisted = true;
        match self.cfg.ipc {
            IpcType::Ipc3 => {
                let mut version = self.cfg.fw_version;
                if self.has(Fault::BadAbi) {
                    version.abi = ipc3::Abi(ipc3::abi_ver(4, 0, 0));
                }
                let up = self.chip.mailbox_uplink();
                let ready = FwReady {
                    hdr: CmdHdr::new(FwReady::SIZE as u32, ipc3::glb::FW_READY),
                    dspbox_offset: up,
                    hostbox_offset: self.chip.window(1),
                    dspbox_size: 0x1000,
                    hostbox_size: 0x1000,
                    version,
                    flags: self.cfg.fw_flags,
                };
                let mut p = ready.to_bytes().to_vec();
                // SOF_IPC_EXT_WINDOW: header, num_windows, the elements.
                let w = |region, id, size, offset| WindowElem {
                    region,
                    id,
                    flags: 0,
                    size,
                    offset,
                };
                let windows = [
                    w(Region::Regs, 0, 0x1000, 0),
                    w(Region::Upbox, 0, 0x1000, 0x1000),
                    w(Region::Downbox, 1, 0x1000, 0),
                    w(Region::Debug, 2, 0x800, 0),
                    w(Region::Exception, 2, 0x800, 0x800),
                    w(Region::Stream, 2, 0x1000, 0x1000),
                    w(Region::Trace, 3, 0x2000, 0),
                ];
                let size = ipc3::ext::HDR_SIZE + 4 + windows.len() * WindowElem::SIZE;
                p.extend_from_slice(&CmdHdr::new(size as u32, ipc3::glb::FW_READY).to_bytes());
                p.extend_from_slice(&ipc3::ext::WINDOW.to_le_bytes());
                p.extend_from_slice(&(windows.len() as u32).to_le_bytes());
                for e in &windows {
                    p.extend_from_slice(&e.to_bytes());
                }
                // End of the extended data: a header that is not FW_READY.
                p.extend_from_slice(&[0; 8]);
                self.outbox.push_front(Outgoing {
                    primary: 0,
                    ext: 0,
                    payload: p,
                    at: up,
                });
            }
            IpcType::Ipc4 => {
                let h = Header::fw_ready(self.imr_boot && !self.libraries.is_empty());
                self.outbox.push_front(Outgoing {
                    primary: h.primary,
                    ext: 0,
                    payload: Vec::new(),
                    at: 0,
                });
            }
        }
    }

    /// Deliver the next queued message when the firmware doorbell is free.
    fn pump(&mut self) {
        if self.target & IPC_BUSY != 0 {
            return;
        }
        let Some(m) = self.outbox.pop_front() else {
            return;
        };
        if !m.payload.is_empty() {
            self.sram_write(m.at, &m.payload);
        }
        self.target_ext = m.ext;
        self.target = IPC_BUSY | (m.primary & ipc4::MSG_MASK);
        if matches!(self.chip.ipc, IpcLayout::Ace) {
            self.tda |= IPC_BUSY;
        }
    }

    fn ack_done(&mut self) {
        self.ack |= self.chip.ipc.ack_done();
        self.req &= !IPC_BUSY;
    }

    /// The firmware handles the host's message.
    fn handle_message(&mut self, cx: &mut Ctx) {
        let Some((req, ext)) = self.pending_req.take() else {
            return;
        };
        if self.rom != Rom::Running {
            return;
        }
        if self.has(Fault::NoReply) {
            // Taken, never answered.
            self.req &= !IPC_BUSY;
            return;
        }
        match self.cfg.ipc {
            IpcType::Ipc3 => self.handle3(req, ext),
            IpcType::Ipc4 => self.handle4(cx, req, ext),
        }
    }

    fn reply_error3(&self) -> i32 {
        self.faults
            .iter()
            .find_map(|f| match f {
                Fault::ReplyError(e) => Some(*e),
                _ => None,
            })
            .unwrap_or(0)
    }

    fn handle3(&mut self, req: u32, ext: u32) {
        let host = self.chip.window(1);
        if req & ipc3::compact::MSG_COMPACT != 0 {
            // A compact PM_GATE: flags in the data register.
            self.received.push(Received {
                primary: req & ipc4::MSG_MASK,
                extension: ext,
                payload: Vec::new(),
            });
            self.gate(ext);
            self.ack_done();
            return;
        }
        let hdr = CmdHdr::read(&self.sram_read(host, 8)[..], 0);
        let len = (hdr.size as usize).clamp(8, ipc3::MSG_MAX_SIZE);
        let msg = self.sram_read(host, len);
        self.received.push(Received {
            primary: req & ipc4::MSG_MASK,
            extension: ext,
            payload: msg.clone(),
        });
        let mut error = self.reply_error3();
        let mut extra: Vec<u8> = Vec::new();
        match hdr.cmd & 0xffff_0000 {
            c if c == ipc3::glb::PM_MSG | ipc3::pm::GATE => {
                self.gate(u32::from_le_bytes([msg[8], msg[9], msg[10], msg[11]]));
            }
            c if c == ipc3::glb::PM_MSG | ipc3::pm::CTX_SAVE
                || c == ipc3::glb::PM_MSG | ipc3::pm::CORE_ENABLE
                || c == ipc3::glb::TEST_MSG | ipc3::cmd::TEST_IPC_FLOOD => {}
            c if c == ipc3::glb::DEBUG | ipc3::cmd::DEBUG_MEM_USAGE => {
                // reserved[4], num_elems, two elements.
                extra.extend_from_slice(&[0; 16]);
                extra.extend_from_slice(&2u32.to_le_bytes());
                for (zone, used, free) in [(0u32, 0x1000u32, 0x7000u32), (2, 0x400, 0xc00)] {
                    for v in [zone, 0, used, free, 0] {
                        extra.extend_from_slice(&v.to_le_bytes());
                    }
                }
            }
            _ => {
                if error == 0 {
                    error = -22;
                }
            }
        }
        let mut r = ipc3::Reply {
            hdr: CmdHdr::new((ipc3::Reply::SIZE + extra.len()) as u32, ipc3::glb::REPLY),
            error,
        }
        .to_bytes()
        .to_vec();
        r.extend_from_slice(&extra);
        self.sram_write(host, &r);
        self.ack_done();
    }

    fn gate(&mut self, flags: u32) {
        self.gated = Some(flags);
    }

    /// The flags of the last `PM_GATE` / `MOD_SET_D0IX` the firmware took.
    #[must_use]
    pub const fn last_gate(&self) -> Option<u32> {
        self.gated
    }

    fn handle4(&mut self, cx: &mut Ctx, req: u32, ext: u32) {
        let h = Header::new(req, ext);
        let host = self.chip.window(1);
        let payload_len = if h.ty() == ipc4::ModuleType::SetDx as u8
            && matches!(h.target(), ipc4::Target::Module)
        {
            ipc4::DxState::SIZE
        } else if h.ty() == ipc4::ModuleType::LargeConfigSet as u8
            && matches!(h.target(), ipc4::Target::Module)
        {
            h.ext_size() as usize
        } else {
            0
        };
        let payload = self.sram_read(host, payload_len);
        self.received.push(Received {
            primary: req,
            extension: ext,
            payload,
        });
        self.ack_done();
        let forced = self.faults.iter().find_map(|f| match f {
            Fault::ReplyStatus(s) => Some(*s),
            _ => None,
        });
        let mut status = 0;
        let mut out = Vec::new();
        let mut rext = 0;
        match h.target() {
            ipc4::Target::Module => match h.ty() {
                t if t == ipc4::ModuleType::LargeConfigGet as u8 => {
                    if req.trailing_zeros() >= 16
                        && (h.extension >> 20) & 0xff == ipc4::BaseFwParam::FwConfig as u32
                    {
                        let v = self.cfg.ipc4_version;
                        let mut t = |ty: u32, val: &[u8]| {
                            out.extend_from_slice(&ty.to_le_bytes());
                            out.extend_from_slice(&(val.len() as u32).to_le_bytes());
                            out.extend_from_slice(val);
                        };
                        let mut ver = Vec::new();
                        for x in v {
                            ver.extend_from_slice(&x.to_le_bytes());
                        }
                        t(ipc4::fw_cfg::FW_VERSION, &ver);
                        t(ipc4::fw_cfg::DL_MAILBOX_BYTES, &4096u32.to_le_bytes());
                        t(ipc4::fw_cfg::UL_MAILBOX_BYTES, &4096u32.to_le_bytes());
                        t(ipc4::fw_cfg::MAX_PPL_COUNT, &16u32.to_le_bytes());
                        t(ipc4::fw_cfg::MAX_LIBS_COUNT, &4u32.to_le_bytes());
                        rext = out.len() as u32;
                    } else {
                        status = 9;
                    }
                }
                t if t == ipc4::ModuleType::SetDx as u8
                    || t == ipc4::ModuleType::SetD0ix as u8
                    || t == ipc4::ModuleType::LargeConfigSet as u8 => {}
                _ => status = 2,
            },
            ipc4::Target::FwGen => match h.ty() {
                t if t == ipc4::GlobalType::LoadLibraryPrepare as u8 => {
                    status = if self.cfg.library_prepare { 0 } else { 2 };
                }
                t if t == ipc4::GlobalType::LoadLibrary as u8 => {
                    status = self.load_library(cx, req);
                }
                _ => status = 2,
            },
        }
        let status = forced.unwrap_or(status);
        let reply = h.reply(status, rext);
        let at = self.chip.mailbox_uplink();
        self.outbox.push_back(Outgoing {
            primary: reply.primary,
            ext: reply.extension,
            payload: out,
            at,
        });
    }

    /// `LOAD_LIBRARY`: read the library over the running host stream the
    /// DMA id names (tag = id + 1). Status 0, 140 ("Initialization of DMA
    /// Gateway failed") without a running stream, 14 ("Manifest of the
    /// library being loaded is invalid") without the magic.
    fn load_library(&mut self, cx: &mut Ctx, req: u32) -> u32 {
        let dma_id = req & 0x1f;
        let lib_id = ((req >> 16) & 0xff) as u8;
        let first = self.cfg.num_capture as usize;
        let Some(i) = (first..self.sds.len()).find(|&i| {
            let s = &self.sds[i];
            s.ctl & 2 != 0 && (s.ctl >> 20) & 0xf == dma_id + 1
        }) else {
            return 140;
        };
        let sd = self.sds[i];
        let (bytes, ioc) = Self::dma_span(cx, &sd, 0, sd.cbl);
        self.sds[i].lpib = sd.cbl;
        if ioc {
            self.sds[i].sts |= regs::SD_INT_COMPLETE;
        }
        if !bytes.starts_with(&self.cfg.image_magic) {
            return 14;
        }
        self.libraries.push((lib_id, bytes));
        0
    }

    // --------------------------------------------------------------
    // Cores and the ROM
    // --------------------------------------------------------------

    fn core0_running(&self) -> bool {
        match self.chip.boot {
            Boot::Ace { .. } => {
                self.dsp2cxctl & regs::Dsp2cxctl::CPA.mask() != 0
                    && self.hfdsscs & regs::Hfdsscs::CPA.mask() != 0
            }
            _ => sof::dsp::cores_enabled(self.adspcs, 1),
        }
    }

    fn check_rom(&mut self, now: Instant) {
        if !self.core0_running() {
            self.rom_armed = true;
            if matches!(
                self.rom,
                Rom::Running | Rom::Loading | Rom::WaitingDma(_) | Rom::WaitingClDma
            ) {
                // The core went down: the firmware and its doorbells reset.
                self.rom = Rom::Idle;
                self.outbox.clear();
                self.target = 0;
                self.req = 0;
                self.ack = 0;
                self.tda = 0;
                self.pending_req = None;
            }
            return;
        }
        if let Rom::Requested(_) = self.rom
            && !self.has(Fault::RomNoAck)
            && !self.events.iter().any(|(_, e)| *e == Ev::RomAck)
        {
            self.schedule(now + self.cfg.rom_latency, Ev::RomAck);
        }
        // Skylake: no purge request; the ROM initialises when core 0 runs.
        if matches!(self.chip.boot, Boot::SklClDma)
            && self.rom == Rom::Idle
            && self.rom_armed
            && !self.has(Fault::RomNoAck)
            && !self.events.iter().any(|(_, e)| *e == Ev::RomAck)
        {
            self.rom_armed = false;
            self.schedule(now + self.cfg.rom_latency, Ev::RomAck);
        }
    }

    fn rom_ack(&mut self, now: Instant) {
        if matches!(self.chip.boot, Boot::SklClDma) {
            self.skl_rom_init();
            return;
        }
        let Rom::Requested(tag) = self.rom else {
            return;
        };
        if !self.core0_running() {
            return;
        }
        self.ack_done();
        self.purges += 1;
        let failing = self
            .faults
            .iter()
            .any(|f| matches!(f, Fault::RomInitFails(n) if self.purges <= *n));
        if failing {
            self.fsr_write(0x0, 0);
            self.rom = Rom::Idle;
            return;
        }
        match tag {
            Some(t) => {
                self.fsr_write(sof::wire::fsr::STATE_INIT_DONE, 0);
                self.libraries.clear();
                self.imr_boot = false;
                self.rom = Rom::WaitingDma(t);
            }
            None if self.persisted => {
                self.imr_boot = true;
                self.fsr_write(sof::wire::fsr::STATE_FW_ENTERED, 0);
                self.rom = Rom::Loading;
                self.schedule(now + self.cfg.ready_latency, Ev::FwReady);
            }
            None => {
                self.fsr_write(sof::wire::fsr::STATE_INIT_DONE, 0);
                self.rom = Rom::Idle;
            }
        }
    }

    /// Skylake's ROM coming up with core 0: `INIT_DONE` (unless a fault
    /// keeps it short of it), then it takes the image over the code-loader
    /// DMA.
    fn skl_rom_init(&mut self) {
        if self.rom != Rom::Idle || !self.core0_running() {
            return;
        }
        self.purges += 1;
        let failing = self
            .faults
            .iter()
            .any(|f| matches!(f, Fault::RomInitFails(n) if self.purges <= *n));
        if failing {
            self.fsr_write(0x0, 0);
            return;
        }
        self.fsr_write(sof::wire::fsr::STATE_INIT_DONE, 0);
        self.downloaded.clear();
        self.libraries.clear();
        self.imr_boot = false;
        self.rom = Rom::WaitingClDma;
    }

    /// The ROM takes bytes from the code-loader DMA. The image is complete
    /// at the length its header declares (the word after the magic, as a
    /// real ROM reads sizes from the manifest).
    fn skl_rom_take(&mut self, bytes: &[u8], now: Instant) {
        if self.rom != Rom::WaitingClDma {
            return;
        }
        self.downloaded.extend_from_slice(bytes);
        if self.downloaded.len() < 8 {
            return;
        }
        let declared = u32::from_le_bytes([
            self.downloaded[4],
            self.downloaded[5],
            self.downloaded[6],
            self.downloaded[7],
        ]) as usize;
        if self.downloaded.len() < declared.max(8) {
            return;
        }
        self.downloaded.truncate(declared.max(8));
        self.rom = Rom::Loading;
        if !self.downloaded.starts_with(&self.cfg.image_magic) {
            self.rom_error_write(44);
            return;
        }
        if !self.has(Fault::NoFwEntered) {
            self.schedule(now + self.cfg.fw_latency, Ev::FwEntered);
        }
    }

    /// The bytes a running stream's BDL describes in `[from, to)` of its
    /// cyclic buffer, and whether an IOC entry ends in that span.
    fn dma_span(cx: &mut Ctx, sd: &Sd, from: u32, to: u32) -> (Vec<u8>, bool) {
        let base = (u64::from(sd.bdlpl) & !0x7f) | (u64::from(sd.bdlpu) << 32);
        let mut out = Vec::new();
        let mut ioc = false;
        let mut at = 0u32;
        for e in 0..=sd.lvi as usize {
            let mut b = [0u8; BDL_ENTRY_SIZE];
            cx.read(BusAddr(base + (e * BDL_ENTRY_SIZE) as u64), &mut b);
            let entry = BdlEntry::from_le_bytes(b);
            let end = at.saturating_add(entry.len);
            let (lo, hi) = (at.max(from), end.min(to));
            if lo < hi {
                let mut data = vec![0u8; (hi - lo) as usize];
                cx.read(BusAddr(entry.addr + u64::from(lo - at)), &mut data);
                out.extend_from_slice(&data);
            }
            if entry.ioc && end > from && end <= to {
                ioc = true;
            }
            at = end;
        }
        (out, ioc)
    }

    /// Skylake's code-loader DMA: while running with `SPIBE`, move what lies
    /// between its position and `SPIB` to the ROM; reaching `CBL` wraps and
    /// raises the completion (`SD_STS`, hence `ADSPIS.CL_DMA`) when the
    /// entry asks for it.
    fn cl_transfer(&mut self, cx: &mut Ctx) {
        if self.cl.ctl & 2 == 0 || self.cl_spbfcctl & 1 == 0 || self.has(Fault::ClDmaStuck) {
            return;
        }
        let end = self.cl_spib.min(self.cl.cbl);
        if end <= self.cl_pos {
            return;
        }
        let (bytes, ioc) = Self::dma_span(cx, &self.cl, self.cl_pos, end);
        self.cl_pos = if end >= self.cl.cbl { 0 } else { end };
        self.cl.lpib = self.cl_pos;
        if ioc && self.has(Fault::ClDmaFifoError) {
            self.cl.sts |= 0x08;
            return;
        }
        if ioc && self.cl.ctl & 4 != 0 {
            self.cl.sts |= regs::SD_INT_COMPLETE;
        }
        self.skl_rom_take(&bytes, cx.now());
    }

    fn cl_irq(&self) -> bool {
        self.cl.sts & (self.cl.ctl as u8) & regs::SD_INT_MASK != 0
    }

    /// The host started stream `i`: the ROM takes its image if it waits
    /// for this tag.
    fn stream_started(&mut self, cx: &mut Ctx, i: usize) {
        let sd = self.sds[i];
        let tag = ((sd.ctl >> 20) & 0xf) as u8;
        let playback = i >= self.cfg.num_capture as usize;
        let Rom::WaitingDma(want) = self.rom else {
            return;
        };
        if !playback || tag != want {
            return;
        }
        let base = u64::from(sd.bdlpl) | (u64::from(sd.bdlpu) << 32);
        let mut image = Vec::new();
        for e in 0..=sd.lvi as usize {
            let mut b = [0u8; BDL_ENTRY_SIZE];
            cx.read(BusAddr(base + (e * BDL_ENTRY_SIZE) as u64), &mut b);
            let entry = BdlEntry::from_le_bytes(b);
            let mut data = vec![0u8; entry.len as usize];
            cx.read(BusAddr(entry.addr), &mut data);
            image.extend_from_slice(&data);
        }
        image.truncate(sd.cbl as usize);
        self.sds[i].lpib = sd.cbl;
        self.sds[i].sts |= regs::SD_INT_COMPLETE;
        let ok = image.starts_with(&self.cfg.image_magic);
        self.downloaded = image;
        self.rom = Rom::Loading;
        if !ok {
            self.rom_error_write(44);
            return;
        }
        if !self.has(Fault::NoFwEntered) {
            self.schedule(cx.now() + self.cfg.fw_latency, Ev::FwEntered);
        }
    }

    fn write_adspcs(&mut self, v: u32, now: Instant) {
        let old = self.adspcs;
        // SPA, CRST, CSTALL as written; CPA is the hardware's.
        self.adspcs = (v & 0x00ff_ffff) | (old & 0xff00_0000);
        if (v ^ old) & 0x00ff_0000 != 0 && !self.has(Fault::CoresNeverPower) {
            self.schedule(now + self.cfg.core_latency, Ev::Cores);
        }
        self.check_rom(now);
    }

    fn advance(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        while let Some(&(at, ev)) = self.events.iter().next() {
            if at > now {
                break;
            }
            self.events.remove(&(at, ev));
            match ev {
                Ev::Link(on) => {
                    self.crst = on;
                    if !on {
                        for s in &mut self.sds {
                            *s = Sd::default();
                        }
                    }
                }
                Ev::Cores => {
                    let spa = (self.adspcs >> 16) & 0xff;
                    self.adspcs = (self.adspcs & 0x00ff_ffff) | (spa << 24);
                    self.check_rom(at);
                }
                Ev::Subsystem => {
                    let on = self.hfdsscs & regs::Hfdsscs::SPA.mask() != 0;
                    self.hfdsscs = if on {
                        self.hfdsscs | regs::Hfdsscs::CPA.mask()
                    } else {
                        self.hfdsscs & !regs::Hfdsscs::CPA.mask()
                    };
                    self.check_rom(at);
                }
                Ev::Domain => self.hfpwrsts = self.hfpwrctl & 1,
                Ev::Primary => {
                    let on = self.dsp2cxctl & regs::Dsp2cxctl::SPA.mask() != 0;
                    self.dsp2cxctl = if on {
                        self.dsp2cxctl | regs::Dsp2cxctl::CPA.mask()
                    } else {
                        self.dsp2cxctl & !regs::Dsp2cxctl::CPA.mask()
                    };
                    self.check_rom(at);
                }
                Ev::RomAck => self.rom_ack(at),
                Ev::FwEntered => {
                    if self.rom == Rom::Loading {
                        self.fsr_write(sof::wire::fsr::STATE_FW_ENTERED, 0);
                        self.schedule(at + self.cfg.ready_latency, Ev::FwReady);
                    }
                }
                Ev::FwReady => {
                    if self.rom == Rom::Loading && self.core0_running() {
                        self.fw_ready();
                    }
                }
                Ev::Message => self.handle_message(cx),
                Ev::D0i3 => {
                    if !self.has(Fault::D0i3Stuck) {
                        self.d0i3c &= !regs::D0i3c::CIP.mask();
                        self.in_d0i3 = self.d0i3c & regs::D0i3c::I3.mask() != 0;
                    }
                }
            }
        }
        self.pump();
        self.events.iter().next().map(|&(at, _)| at)
    }

    // --------------------------------------------------------------
    // BAR 0
    // --------------------------------------------------------------

    fn ipc_pending(&self) -> bool {
        self.target & IPC_BUSY != 0 || self.ack & self.chip.ipc.ack_done() != 0
    }

    fn intsts(&self) -> u32 {
        let mut v = 0;
        for (i, s) in self.sds.iter().enumerate() {
            if s.sts & regs::SD_INT_MASK & (s.ctl as u8) != 0 {
                v |= 1 << i;
            }
        }
        let ipc = self.ipc_pending() && self.ppctl & regs::Ppctl::PIE.mask() != 0;
        if v != 0 || ipc {
            v |= regs::INT_GLOBAL_EN;
        }
        v
    }

    fn read0(&self, d: usize) -> u32 {
        let sd_end = regs::SD_BASE + regs::SD_STRIDE * self.sds.len();
        match d {
            0x00 => {
                (u32::from(self.cfg.num_playback) << 12)
                    | (u32::from(self.cfg.num_capture) << 8)
                    | 1
            }
            0x08 => u32::from(self.crst) | (u32::from(self.unsol) << 8),
            0x14 => PP_CAP as u32,
            0x20 => self.intctl,
            0x24 => self.intsts(),
            o if (regs::SD_BASE..sd_end).contains(&o) => {
                let s = &self.sds[(o - regs::SD_BASE) / regs::SD_STRIDE];
                let fifo = if (o - regs::SD_BASE) / regs::SD_STRIDE >= self.cfg.num_capture as usize
                {
                    0x3f
                } else {
                    0
                };
                match (o - regs::SD_BASE) % regs::SD_STRIDE {
                    0x00 => (s.ctl & 0x00ff_ffff) | (u32::from(s.sts) << 24),
                    0x04 => s.lpib,
                    0x08 => s.cbl,
                    0x0c => u32::from(s.lvi) | (u32::from(s.fifow) << 16),
                    0x10 => fifo | (u32::from(s.format) << 16),
                    0x18 => s.bdlpl,
                    0x1c => s.bdlpu,
                    _ => 0,
                }
            }
            o if o == PP_CAP => cap_hdr(caps::PP, SPIB_CAP),
            o if o == PP_CAP + 4 => self.ppctl,
            o if o == SPIB_CAP => cap_hdr(caps::SPB, ML_CAP),
            o if o == SPIB_CAP + 4 => self.spbfcctl,
            o if o >= SPIB_CAP + 8
                && o < SPIB_CAP + 8 + 8 * self.spib.len()
                && (o - SPIB_CAP).is_multiple_of(8) =>
            {
                self.spib[(o - SPIB_CAP - 8) / 8]
            }
            o if o == ML_CAP => cap_hdr(caps::ML, 0),
            0x1030 => self.em2,
            0x1048 => {
                let d0 = if self.chip.d0i3.is_some_and(|r| r.offset == 0x104a) {
                    self.d0i3c
                } else {
                    0
                };
                u32::from(self.ltrp) | (u32::from(d0) << 16)
            }
            0x1d48 => {
                if self.chip.d0i3.is_some_and(|r| r.offset == 0x1d4a) {
                    u32::from(self.d0i3c) << 16
                } else {
                    0
                }
            }
            o => self.plain0.get(&o).copied().unwrap_or(0),
        }
    }

    fn write0(&mut self, cx: &mut Ctx, d: usize, v: u32, mask: u32) {
        let now = cx.now();
        let old = self.read0(d);
        let m = (old & !mask) | (v & mask);
        let sd_end = regs::SD_BASE + regs::SD_STRIDE * self.sds.len();
        match d {
            0x08 => {
                let crst = m & 1 != 0;
                self.unsol = m & (1 << 8) != 0;
                if crst != self.crst && !self.has(Fault::LinkStuck) {
                    self.schedule(now + self.cfg.link_latency, Ev::Link(crst));
                }
            }
            0x0c | 0x24 => {} // WAKESTS, INTSTS: status
            0x20 => self.intctl = m,
            o if (regs::SD_BASE..sd_end).contains(&o) => {
                let i = (o - regs::SD_BASE) / regs::SD_STRIDE;
                match (o - regs::SD_BASE) % regs::SD_STRIDE {
                    0x00 => {
                        if mask & 0xff00_0000 != 0 {
                            self.sds[i].sts &= !((v >> 24) as u8);
                        }
                        if mask & 0x00ff_ffff != 0 {
                            let was = self.sds[i].ctl;
                            let ctl = m & 0x00ff_ffff;
                            if ctl & 1 != 0 && was & 1 == 0 {
                                // Stream reset: everything but SRST clears.
                                self.sds[i] = Sd {
                                    ctl: 1,
                                    ..Sd::default()
                                };
                            } else {
                                self.sds[i].ctl = ctl;
                            }
                            if ctl & 2 != 0 && was & 2 == 0 {
                                self.stream_started(cx, i);
                            }
                        }
                    }
                    0x08 => self.sds[i].cbl = m,
                    0x0c => {
                        self.sds[i].lvi = m as u16;
                        self.sds[i].fifow = (m >> 16) as u16;
                    }
                    0x10 => self.sds[i].format = (m >> 16) as u16,
                    0x18 => self.sds[i].bdlpl = m,
                    0x1c => self.sds[i].bdlpu = m,
                    _ => {}
                }
            }
            o if o == PP_CAP + 4 => self.ppctl = m,
            o if o == SPIB_CAP + 4 => self.spbfcctl = m,
            o if o >= SPIB_CAP + 8
                && o < SPIB_CAP + 8 + 8 * self.spib.len()
                && (o - SPIB_CAP).is_multiple_of(8) =>
            {
                self.spib[(o - SPIB_CAP - 8) / 8] = m;
            }
            0x1030 => self.em2 = m,
            0x1048 | 0x1d48 => {
                if d == 0x1048 {
                    self.ltrp = m as u8;
                }
                let mine = self.chip.d0i3.is_some_and(|r| r.offset == d + 2);
                if mine && mask & 0x00ff_0000 != 0 {
                    self.d0i3c =
                        ((m >> 16) as u8 & regs::D0i3c::I3.mask()) | regs::D0i3c::CIP.mask();
                    self.schedule(now + self.cfg.d0i3_latency, Ev::D0i3);
                }
            }
            o => {
                self.plain0.insert(o, m);
            }
        }
    }

    // --------------------------------------------------------------
    // BAR 4
    // --------------------------------------------------------------

    fn read4(&self, d: usize) -> u32 {
        let l = self.chip.ipc;
        if let Some(o) = self.sram_at(d) {
            return u32::from_le_bytes([
                self.sram[o],
                self.sram[o + 1],
                self.sram[o + 2],
                self.sram[o + 3],
            ]);
        }
        match d {
            o if o == regs::HDA_DSP_REG_ADSPCS.offset => self.adspcs,
            o if o == regs::HDA_DSP_REG_ADSPIC.offset => self.adspic,
            o if o == regs::HDA_DSP_REG_ADSPIS.offset => {
                u32::from(self.ipc_pending()) | (u32::from(self.cl_irq()) << 1)
            }
            o if (regs::CL_SD_BASE..regs::CL_SPBFIFO + 0x10).contains(&o) => self.read_cl(o),
            o if o == l.req().offset && o == l.ack().offset => self.req,
            o if o == l.req().offset => self.req,
            o if o == l.ack().offset => {
                if matches!(l, IpcLayout::Cavs15) {
                    self.ack | (self.req_ext & !l.ack_done())
                } else {
                    self.ack
                }
            }
            o if o == l.req_ext().offset => self.req_ext,
            o if o == l.target().offset => self.target,
            o if o == l.target_ext().offset => self.target_ext,
            o if o == l.ctl().offset => self.ipcctl,
            o if !matches!(l, IpcLayout::Cavs15) && o == l.target_ack_reg().offset => self.tda,
            o if o == self.chip.rom_status_reg.offset => self.fsr,
            o if o == self.chip.rom_status_reg.offset + 4 => self.rom_error,
            o if o == regs::MTL_HFDSSCS.offset => self.hfdsscs,
            o if o == regs::MTL_HFINTIPPTR.offset => ACE_INT_PTR as u32,
            o if o == ACE_INT_PTR => self.inten,
            o if o == ACE_INT_PTR + regs::MTL_DSP_IRQSTS => u32::from(self.ipc_pending()),
            o if o == regs::MTL_DSP_REG_HFHIPCIE.offset => self.hfhipcie,
            o if o == regs::MTL_DSP2CXCTL_PRIMARY_CORE.offset => self.dsp2cxctl,
            o => {
                if let Boot::Ace { pwrctl, pwrsts } = self.chip.boot {
                    if o == pwrctl.offset {
                        return self.hfpwrctl;
                    }
                    if o == pwrsts.offset {
                        return self.hfpwrsts;
                    }
                }
                self.plain4.get(&o).copied().unwrap_or(0)
            }
        }
    }

    fn read_cl(&self, d: usize) -> u32 {
        let s = &self.cl;
        match d - regs::CL_SD_BASE {
            0x00 => (s.ctl & 0x00ff_ffff) | (u32::from(s.sts) << 24),
            0x04 => s.lpib,
            0x08 => s.cbl,
            0x0c => u32::from(s.lvi),
            0x10 => 0x3f | (u32::from(s.format) << 16),
            0x18 => s.bdlpl,
            0x1c => s.bdlpu,
            0x24 => self.cl_spbfcctl,
            0x28 => self.cl_spib,
            _ => 0,
        }
    }

    fn write_cl(&mut self, cx: &mut Ctx, d: usize, v: u32, mask: u32, m: u32) {
        match d - regs::CL_SD_BASE {
            0x00 => {
                if mask & 0xff00_0000 != 0 {
                    self.cl.sts &= !((v >> 24) as u8);
                }
                if mask & 0x00ff_ffff != 0 {
                    let was = self.cl.ctl;
                    self.cl.ctl = m & 0x00ff_ffff;
                    if self.cl.ctl & 2 == 0 {
                        // Stopped: the next run starts at the buffer.
                        self.cl_pos = 0;
                        self.cl.lpib = 0;
                    } else if was & 2 == 0 {
                        self.cl_transfer(cx);
                    }
                }
            }
            0x08 => self.cl.cbl = m,
            0x0c => self.cl.lvi = m as u16,
            0x10 => self.cl.format = (m >> 16) as u16,
            0x18 => self.cl.bdlpl = m,
            0x1c => self.cl.bdlpu = m,
            0x24 => self.cl_spbfcctl = m,
            0x28 => {
                self.cl_spib = m;
                self.cl_transfer(cx);
            }
            _ => {}
        }
    }

    fn write4(&mut self, cx: &mut Ctx, d: usize, v: u32, mask: u32) {
        let now = cx.now();
        if let Some(o) = self.sram_at(d) {
            let old = self.read4(d);
            let m = (old & !mask) | (v & mask);
            self.sram[o..o + 4].copy_from_slice(&m.to_le_bytes());
            return;
        }
        let l = self.chip.ipc;
        let old = self.read4(d);
        let m = (old & !mask) | (v & mask);
        match d {
            o if o == regs::HDA_DSP_REG_ADSPCS.offset => self.write_adspcs(m, now),
            o if o == regs::HDA_DSP_REG_ADSPIC.offset => self.adspic = m,
            o if (regs::CL_SD_BASE..regs::CL_SPBFIFO + 0x10).contains(&o) => {
                self.write_cl(cx, o, v, mask, m);
            }
            o if o == l.req().offset => {
                if m & IPC_BUSY != 0 && self.req & IPC_BUSY == 0 {
                    self.req = m;
                    if self.rom != Rom::Running
                        && !matches!(self.chip.boot, Boot::SklClDma)
                        && m & sof::ipc::ROM_IPC_CONTROL != 0
                    {
                        let tag = (m & sof::ipc::ROM_IPC_PURGE_FW != 0)
                            .then(|| (((m >> 9) & 0x1f) + 1) as u8);
                        self.rom = Rom::Requested(tag);
                        self.check_rom(now);
                    } else {
                        let ext = if matches!(l, IpcLayout::Cavs15) {
                            self.req_ext & !l.ack_done()
                        } else {
                            self.req_ext
                        };
                        self.pending_req = Some((m & ipc4::MSG_MASK, ext));
                        self.schedule(now + self.cfg.ipc_latency, Ev::Message);
                    }
                }
            }
            o if o == l.ack().offset => {
                // DONE is write-one-to-clear; on cAVS 1.5 the rest of
                // HIPCIE is the host's extension word.
                if v & mask & l.ack_done() != 0 {
                    self.ack &= !l.ack_done();
                }
                if matches!(l, IpcLayout::Cavs15) {
                    self.req_ext = m & !l.ack_done();
                }
            }
            o if o == l.req_ext().offset => self.req_ext = m,
            o if o == l.target().offset => {
                if v & mask & IPC_BUSY != 0 {
                    self.target &= !IPC_BUSY;
                }
            }
            o if o == l.ctl().offset => self.ipcctl = m,
            o if !matches!(l, IpcLayout::Cavs15) && o == l.target_ack_reg().offset => self.tda = m,
            o if o == regs::MTL_HFDSSCS.offset => {
                self.hfdsscs =
                    (m & regs::Hfdsscs::SPA.mask()) | (self.hfdsscs & regs::Hfdsscs::CPA.mask());
                if !self.has(Fault::CoresNeverPower) {
                    self.schedule(now + self.cfg.core_latency, Ev::Subsystem);
                }
            }
            o if o == ACE_INT_PTR => self.inten = m,
            o if o == regs::MTL_DSP_REG_HFHIPCIE.offset => self.hfhipcie = m,
            o if o == regs::MTL_DSP2CXCTL_PRIMARY_CORE.offset => {
                self.dsp2cxctl = (m & !regs::Dsp2cxctl::CPA.mask())
                    | (self.dsp2cxctl & regs::Dsp2cxctl::CPA.mask());
                if !self.has(Fault::CoresNeverPower) {
                    self.schedule(now + self.cfg.core_latency, Ev::Primary);
                }
            }
            o => {
                if let Boot::Ace { pwrctl, .. } = self.chip.boot
                    && o == pwrctl.offset
                {
                    self.hfpwrctl = m;
                    if !self.has(Fault::CoresNeverPower) {
                        self.schedule(now + self.cfg.core_latency, Ev::Domain);
                    }
                    return;
                }
                self.plain4.insert(o, m);
            }
        }
    }
}

fn lanes(offset: usize, width: Width) -> (usize, u32, u32) {
    let d = offset & !3;
    let shift = ((offset & 3) * 8) as u32;
    let bytes = width.bytes() as u32;
    let mask = if bytes >= 4 {
        u32::MAX
    } else {
        ((1u32 << (bytes * 8)) - 1) << shift
    };
    (d, shift, mask)
}

impl Device for SofModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        let (bar, off) = if offset >= DSP_BAR {
            (4, offset - DSP_BAR)
        } else {
            (0, offset)
        };
        let guard = if bar == 0 {
            self.bar0.guard(off, width)
        } else {
            self.bar4.guard(off, width)
        };
        if let Some(v) = guard {
            return v;
        }
        sim::catch_up(self, cx);
        if matches!(width, Width::W64) {
            let lo = self.mmio_read(cx, offset, Width::W32);
            let hi = self.mmio_read(cx, offset + 4, Width::W32);
            return lo | (hi << 32);
        }
        let (d, shift, mask) = lanes(off, width);
        let v = if bar == 0 {
            self.read0(d)
        } else {
            self.read4(d)
        };
        u64::from((v & mask) >> shift)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        let (bar, off) = if offset >= DSP_BAR {
            (4, offset - DSP_BAR)
        } else {
            (0, offset)
        };
        let ok = if bar == 0 {
            self.bar0.accepts(off, width)
        } else {
            self.bar4.accepts(off, width)
        };
        if !ok {
            return;
        }
        sim::catch_up(self, cx);
        if matches!(width, Width::W64) {
            self.mmio_write(cx, offset, Width::W32, value & 0xffff_ffff);
            self.mmio_write(cx, offset + 4, Width::W32, value >> 32);
            return;
        }
        let (d, shift, mask) = lanes(off, width);
        let v = (value as u32) << shift;
        if bar == 0 {
            self.write0(cx, d, v, mask);
        } else {
            self.write4(cx, d, v, mask);
        }
        let now = cx.now();
        if let Some(t) = self.events.iter().next().map(|&(at, _)| at) {
            cx.wake_at(t.max(now));
        }
        self.pump();
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.advance(cx)
    }

    fn irq_asserted(&self) -> bool {
        self.intctl & regs::INT_GLOBAL_EN != 0 && self.intsts() & regs::INT_GLOBAL_EN != 0
    }
}

/// Configuration space of the audio function: `8086:device_id`, class
/// `0x040100` ("DSP is present"), `TCSEL`/`PGCTL` and `CGCTL` with their
/// reset values.
#[must_use]
pub fn pci_config(cfg: &ModelConfig) -> ConfigBytes {
    let c = ConfigBytes::new()
        .with_id(PciId::new(vendor::INTEL, cfg.device_id))
        .with_class(0x04_0100);
    c.set32(regs::cfg::PCI_TCSEL, 0x07);
    c.set32(
        regs::cfg::PCI_CGCTL,
        regs::cfg::PCI_CGCTL_MISCBDCGE | regs::cfg::PCI_CGCTL_ADSPDCGE,
    );
    c
}

/// A firmware file for `cfg` with `payload` after its manifest (the
/// payload should start with [`IMAGE_MAGIC`] for the ROM to take it). An
/// IPC4 file sends its CSE manifest area first: [`IMAGE_MAGIC`] and the
/// length of what the code loader sends (the size a Skylake ROM reads).
#[must_use]
pub fn firmware_file(cfg: &ModelConfig, payload: &[u8]) -> Vec<u8> {
    let modules: [(&[u8; 8], [u8; 16], bool); 2] = [
        (b"BRNGUP\0\0", [1; 16], false),
        (b"COPIER\0\0", [2; 16], true),
    ];
    build_file(cfg, *b"ADSPFW\0\0", &modules, payload)
}

/// An IPC4 library file for `cfg` named `LIBTEST` with one module
/// (`MYMOD`, UUID all `0x5a`, with a configuration) and `len` bytes of
/// payload after the manifest; the firmware takes it (its payload starts
/// with [`IMAGE_MAGIC`]).
#[must_use]
pub fn library_file(cfg: &ModelConfig, len: usize) -> Vec<u8> {
    let modules: [(&[u8; 8], [u8; 16], bool); 1] = [(b"MYMOD\0\0\0", [0x5a; 16], true)];
    let cfg = ModelConfig {
        ipc: IpcType::Ipc4,
        ..cfg.clone()
    };
    build_file(&cfg, *b"LIBTEST\0", &modules, &payload(len))
}

fn build_file(
    cfg: &ModelConfig,
    name: [u8; 8],
    modules: &[(&[u8; 8], [u8; 16], bool)],
    payload: &[u8],
) -> Vec<u8> {
    const EXT_LEN: u32 = 0x100;
    let hdr_offset = cfg.chip().man4_fw_hdr_offset;
    let mut body = payload.to_vec();
    if matches!(cfg.ipc, IpcType::Ipc4) {
        // Keep what the code loader sends a multiple of 256 bytes, as a
        // signed image is (the BDL halves must be 128-byte aligned).
        let fixed = hdr_offset as usize
            + sof::wire::image::FW_BINARY_HDR_SIZE
            + modules.len() * sof::wire::image::MODULE_ENTRY_SIZE
            + sof::wire::image::MODULE_CONFIG_SIZE;
        body.resize(payload.len() + (256 - fixed % 256) % 256, 0);
    }
    let mut out = vec![0u8; 0x4000 + body.len()];
    let n = match cfg.ipc {
        IpcType::Ipc3 => sof::wire::image::build::ipc3(&mut out, &cfg.fw_version, &body),
        IpcType::Ipc4 => sof::wire::image::build::ipc4(
            &mut out,
            EXT_LEN,
            hdr_offset,
            &name,
            cfg.ipc4_version,
            modules,
            &body,
        ),
    }
    .expect("firmware fits");
    out.truncate(n);
    if matches!(cfg.ipc, IpcType::Ipc4) {
        // The CSE manifest leads what the ROM is sent: its magic there.
        out[EXT_LEN as usize..EXT_LEN as usize + 4].copy_from_slice(IMAGE_MAGIC);
        let sent = (out.len() - EXT_LEN as usize) as u32;
        out[EXT_LEN as usize + 4..EXT_LEN as usize + 8].copy_from_slice(&sent.to_le_bytes());
    }
    out
}

/// A payload of `len` bytes (a multiple of 256) that the ROM accepts.
#[must_use]
pub fn payload(len: usize) -> Vec<u8> {
    let mut p: Vec<u8> = (0..len).map(|i| (i * 7 + 3) as u8).collect();
    p[..4].copy_from_slice(IMAGE_MAGIC);
    p
}
