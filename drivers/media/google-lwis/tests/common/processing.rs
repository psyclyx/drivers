//! Synthetic register regions, packet fields and transfers.
use super::fast;
use google_lwis::{
    Bank, Buffer, Config, Controller, Direction, Entry, Result,
    zuma::{
        map::{Pdma, Region},
        processing::{
            Alignment, Bayer, Binding, Front, MAX, Patch, Processor, Role, Scale, Slot, Stage,
        },
    },
};
use google_lwis_model::processing::{Model, ModelConfig, Operand, block, launch};
use hw::{BusAddr, Mmio};
use sim::{Sim, SimDma, SimMmio};

pub(crate) type Host<'a, const P: usize> = Processor<'a, SimMmio<Model>, SimDma<Model>, P>;
pub(crate) const CORE: Region = Region::block(0);
pub(crate) const PDMA: Pdma = Pdma {
    core: Region {
        block: 0,
        origin: 0x6_0000,
    },
    wrapper: Region {
        block: 0,
        origin: 0x6_6000,
    },
    context: 4,
};
pub(crate) const FRONT: Front = Front {
    core: CORE,
    context: 2,
    command: Some(PDMA),
    diagnostics: true,
    batch: true,
};
pub(crate) const BAYER: Stage = Stage::Bayer {
    front: FRONT,
    outputs: Bayer(0x0fff_fff0),
};
pub(crate) const PHASE: Stage = Stage::Phase(FRONT);
pub(crate) const GSE: Stage = Stage::Gse {
    core: CORE,
    outputs: Scale(0x3f),
    command: true,
};
pub(crate) const ALIGN: Stage = Stage::Align {
    core: CORE,
    outputs: Alignment(7),
};
pub(crate) const MERGE: Stage = Stage::Merge {
    core: CORE,
    loader: true,
};
pub(crate) const ALL: [Stage; 5] = [BAYER, PHASE, GSE, ALIGN, MERGE];

pub(crate) fn direct() -> [Operand; 2] {
    [
        Operand::direct(0, Role::Input, 32),
        Operand::direct(1, Role::Output, 32),
    ]
}
pub(crate) fn command() -> [Operand; 3] {
    [
        Operand {
            role: Role::Input,
            binding: Binding::Indirect(Patch {
                low: 0,
                high: Some(8),
                shift: 0,
            }),
            bytes: 32,
        },
        Operand {
            role: Role::Output,
            binding: Binding::Indirect(Patch {
                low: 16,
                high: None,
                shift: 4,
            }),
            bytes: 32,
        },
        Operand::direct(3, Role::Command, 64),
    ]
}
pub(crate) fn program() -> [Entry<'static>; 7] {
    let mut p = [Entry::Ignore; 7];
    p[6] = launch();
    p
}
pub(crate) fn world_with(stage: Stage, operands: &[Operand]) -> Sim<Model> {
    let cfg = ModelConfig {
        operands: operands.to_vec(),
        ..ModelConfig::new(stage)
    };
    let m = Model::new(cfg).unwrap();
    Sim::new(m, BusAddr(0x6_1000_0000))
}
pub(crate) fn world(stage: Stage) -> Sim<Model> {
    let s = if stage.command() {
        world_with(stage, &command())
    } else {
        world_with(stage, &direct())
    };
    s.with_device(|m, _| m.forward(0, 1).unwrap());
    s
}
pub(crate) fn slot(s: &Sim<Model>, operand: Operand) -> Slot<SimDma<Model>> {
    let d = s.alloc(128 + operand.bytes, 64);
    s.with_device(|m, _| m.map(&d));
    let dir = if operand.role == Role::Output {
        Direction::FromDevice
    } else {
        Direction::ToDevice
    };
    Slot::new(
        operand.role,
        operand.binding,
        Buffer::new(d, dir).unwrap(),
        64,
        operand.bytes,
    )
    .unwrap()
}

pub(crate) struct Storage {
    pub(crate) banks: [Bank<'static>; MAX],
    pub(crate) enabled: [u64; MAX],
}
impl Storage {
    pub(crate) fn new() -> Self {
        Self {
            banks: [Bank::EMPTY; MAX],
            enabled: [0; MAX],
        }
    }
    pub(crate) fn io<M: Mmio>(&mut self, m: M, stage: Stage) -> Result<Controller<'_, M, 1>> {
        let banks = stage.banks(&mut self.banks)?;
        Controller::new(
            [block(m)],
            &mut self.enabled,
            Config {
                timeouts: fast(),
                ..Config::new(21, banks)
            },
        )
    }
    pub(crate) fn attach<'a, M: Mmio, const P: usize>(
        &'a mut self,
        s: &Sim<Model>,
        m: M,
        ops: [Operand; P],
    ) -> Result<Processor<'a, M, SimDma<Model>, P>> {
        let stage = s.with_device(|m, _| m.config().stage);
        let io = self.io(m, stage)?;
        Processor::new(io, stage, ops.map(|op| slot(s, op)))
    }
}

pub(crate) fn bring_up<'a>(s: &Sim<Model>, storage: &'a mut Storage) -> Host<'a, 3> {
    let mut owner = storage.attach(s, s.mmio(), command()).unwrap();
    owner.start(s).unwrap();
    owner.input(s, 0, 0, &[0x35; 32]).unwrap();
    owner
}
