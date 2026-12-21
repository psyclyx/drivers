//! Simulated AFE, ADM and out-of-band parameter writes.
use super::{
    Answer, BUSY, Header, INVALID, Model, NOT_READY, Response, UNSUPPORTED, addr, afe, half,
    service, word, words,
};
use hw::BusAddr;
use q6::{Id, Layout, Parameter, Parameters, adm, afe::slimbus};
use sim::Ctx;
fn tdm(port: u16) -> bool {
    afe::Port::new(port).is_ok_and(|p| p.kind() == afe::Kind::Tdm)
}
// Decode the codec DMA payload as the DSP would, independently
// checking the wire header, physical port, padding and active channels.
fn codec_dma(port: u16, parameter: Parameter<'_>) -> Response<()> {
    let b = parameter.data;
    if !afe::Port::new(port).is_ok_and(|p| p.kind() == afe::Kind::CodecDma) {
        return Err(INVALID);
    }
    match parameter.id.parameter {
        afe::AFE_PARAM_ID_CODEC_DMA_CONFIG => {
            let mask = half(b, 14)?;
            if word(b, 0)? != 1
                || word(b, 4)? == 0
                || !matches!(half(b, 8)?, 16 | 24 | 32)
                || !matches!(half(b, 10)?, 0 | 6)
                || mask == 0
                || mask > 255
                || u32::from(half(b, 12)?) != mask.count_ones()
                || b[16..].iter().any(|&v| v != 0)
            {
                return Err(INVALID);
            }
        }
        afe::AFE_PARAM_ID_CODEC_DMA_DATA_ALIGN if b.len() == 4 => (),
        _ => return Err(INVALID),
    }
    Ok(())
}
impl Model {
    fn path(&mut self, port: u16, p: Parameter<'_>) -> Response<()> {
        use q6::Direction;
        let b = p.data;
        let direction = |id| {
            afe::Port::new(id)
                .map(afe::Port::direction)
                .map_err(|_| INVALID)
        };
        if p.id == afe::LOOPBACK_GAIN {
            let rx = half(b, 0)?;
            if b.len() != 4
                || direction(port)? != Direction::Capture
                || direction(rx)? != Direction::Playback
            {
                return Err(INVALID);
            }
            self.gains.insert((port, rx), half(b, 2)?);
        }
        if p.id == afe::LOOPBACK_CONFIG {
            let rx = half(b, 4)?;
            let mode = half(b, 6)?;
            if b.len() != 12
                || port == rx
                || direction(rx)? != Direction::Playback
                || word(b, 0)? != 1
                || !(1..=4).contains(&mode)
                || mode == 2 && direction(port)? != Direction::Capture
            {
                return Err(INVALID);
            }
            match word(b, 8)? {
                0 => {
                    self.paths.remove(&(port, rx));
                }
                1 => {
                    self.paths.insert((port, rx), mode);
                }
                _ => return Err(INVALID),
            }
        }
        if p.id.module == afe::SIDETONE_FILTER {
            match p.id.parameter {
                0x0001_0203 if b.len() == 4 && word(b, 0)? <= 1 => {}
                0x0001_0204 => {
                    let n = usize::from(half(b, 0)?);
                    let len = 4 + 22 * n;
                    if !(5..=10).contains(&n)
                        || b.len() != len.next_multiple_of(4)
                        || b[len..].iter().any(|&b| b != 0)
                    {
                        return Err(INVALID);
                    }
                }
                _ => return Err(INVALID),
            }
        }
        Ok(())
    }
    // Decode the transmitted slot map independently of the driver plan.
    fn tdm_map(&self, port: u16, b: &[u8]) -> Response<()> {
        if !tdm(port) {
            return Err(INVALID);
        }
        if self.running.contains(&port) {
            return Err(BUSY);
        }
        let cfg = self.configured.get(&port).ok_or(NOT_READY)?;
        let max = match word(b, 0)? {
            1 => 8,
            2 if self.config.afe_api >= 3 => 32,
            _ => return Err(UNSUPPORTED),
        };
        let count = usize::from(half(b, 4)?);
        let width = usize::from(half(cfg, 30)?);
        let slots = usize::from(half(cfg, 22)?);
        if b.len() != 12 + 2 * max
            || count == 0
            || count > max
            || count as u32 != word(cfg, 4)?
            || u32::from(half(b, 6)?) != word(cfg, 12)?
            || usize::from(half(b, 6)?) > width
            || !matches!(width, 16 | 24 | 32)
            || !(1..=32).contains(&slots)
            || word(b, 8)? > 1
        {
            return Err(INVALID);
        }
        let mut mask = 0u32;
        for i in 0..max {
            let offset = half(b, 12 + 2 * i)?;
            if i >= count {
                if offset != u16::MAX {
                    return Err(INVALID);
                }
                continue;
            }
            let bit = usize::from(offset) * 8;
            let slot = bit / width;
            if !bit.is_multiple_of(width) || slot >= slots || mask & (1 << slot) != 0 {
                return Err(INVALID);
            }
            mask |= 1 << slot;
        }
        if mask != word(cfg, 32)? {
            return Err(INVALID);
        }
        Ok(())
    }
    fn slim_control(&mut self, port: u16, p: Parameter<'_>) -> Response<()> {
        let b = p.data;
        match p.id {
            slimbus::PAGE if port == 0 => {
                if b.len() != 12 || word(b, 0)? != 1 || word(b, 4)? > 1 || word(b, 8)? > 3 {
                    return Err(INVALID);
                }
            }
            slimbus::REGISTER if port == 0 => {
                if word(b, 0)? != 1 {
                    return Err(INVALID);
                }
                if self.codec_initialized {
                    self.codec_fields.clear();
                    self.codec_initialized = false;
                }
                self.codec_fields.push(b.try_into().map_err(|_| INVALID)?);
            }
            slimbus::SLAVE if port == 0 => {
                if b.len() != 16 || word(b, 0)? != 1 || half(b, 10)? != 0 {
                    return Err(INVALID);
                }
                self.codec_initialized = false;
            }
            slimbus::INITIALIZE if port == 0 => {
                if !b.is_empty() || self.parameter(service::AFE, 0, slimbus::SLAVE).is_none() {
                    return Err(NOT_READY);
                }
                self.codec_initialized = true;
            }
            slimbus::SLAVE_PORT => {
                if b.len() != 32 || word(b, 0)? != 1 || !(1..=8).contains(&half(b, 14)?) {
                    return Err(INVALID);
                }
            }
            slimbus::MAD_CTRL => {
                if b.len() != 8 || word(b, 0)? != 1 {
                    return Err(INVALID);
                }
                let entry = (port, half(b, 4)?);
                match half(b, 6)? {
                    0 => {
                        self.detection.remove(&entry);
                    }
                    1 if self.codec_initialized
                        && !self.codec_fields.is_empty()
                        && self
                            .parameter(service::AFE, port, slimbus::SLAVE_PORT)
                            .is_some() =>
                    {
                        self.detection.insert(entry);
                    }
                    1 => return Err(NOT_READY),
                    _ => return Err(INVALID),
                }
            }
            _ => (),
        }
        Ok(())
    }

    pub(super) fn frontend(&mut self, cx: &mut Ctx, h: Header, b: &[u8]) -> Response<Answer> {
        match h.opcode {
            afe::AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST => {
                let block = word(b, 0)?;
                if !(2..=4).contains(&block) || b.len() != 12 || b[11] != 0 {
                    return Err(INVALID);
                }
                if self.votes.contains_key(&block) {
                    return Err(BUSY);
                }
                let handle = self.handle();
                self.votes.insert(block, handle);
                Ok(Answer::Reply(
                    afe::AFE_CMD_RSP_REMOTE_LPASS_CORE_HW_VOTE_REQUEST,
                    words(&[handle]),
                ))
            }
            afe::AFE_CMD_REMOTE_LPASS_CORE_HW_DEVOTE_REQUEST => {
                let block = word(b, 0)?;
                if self.votes.get(&block) != Some(&word(b, 4)?) {
                    return Err(INVALID);
                }
                self.votes.remove(&block);
                Ok(Answer::Basic)
            }
            afe::AFE_PORT_CMD_MOD_EVENT_CFG => self.register_event(h, b),
            afe::AFE_PORT_CMD_DEVICE_START | afe::AFE_PSEUDOPORT_CMD_START => {
                let port = half(b, 0)?;
                if h.opcode == afe::AFE_PORT_CMD_DEVICE_START
                    && (!self.configured.contains_key(&port)
                        || !self.digital_ready(port)
                        || (tdm(port)
                            && self.parameter(service::AFE, port, afe::TDM_SLOTS).is_none()))
                {
                    return Err(NOT_READY);
                }
                self.pcm_ready(port)?;
                if !self.running.insert(port) {
                    return Err(BUSY);
                }
                self.proxy_status(port, afe::ProxyEvent::Start);
                Ok(Answer::Basic)
            }
            afe::AFE_PORT_CMD_DEVICE_STOP | afe::AFE_PSEUDOPORT_CMD_STOP => {
                let port = half(b, 0)?;
                if !self.running.remove(&port) {
                    return Err(NOT_READY);
                }
                self.sampled.remove(&port);
                self.tones.remove(&port);
                self.paths.retain(|&(tx, rx), _| tx != port && rx != port);
                self.gains.retain(|&(tx, rx), _| tx != port && rx != port);
                self.proxy_status(port, afe::ProxyEvent::Stop);
                Ok(Answer::Basic)
            }
            afe::AFE_PORTS_CMD_DTMF_CTL => self.tone(cx, h, b),
            afe::AFE_SERVICE_CMD_REGISTER_RT_PORT_DRIVER
            | afe::AFE_SERVICE_CMD_UNREGISTER_RT_PORT_DRIVER => self.subscribe(h, b),
            afe::AFE_PORT_DATA_CMD_RT_PROXY_PORT_READ_V2
            | afe::AFE_PORT_DATA_CMD_RT_PROXY_PORT_WRITE_V2 => self.proxy_dma(cx, h, b),
            _ => Err(UNSUPPORTED),
        }
    }
    pub(super) fn device(&mut self, h: Header, b: &[u8]) -> Response<Answer> {
        match h.opcode {
            adm::ADM_CMD_DEVICE_OPEN_V5
            | adm::ADM_CMD_DEVICE_OPEN_V6
            | adm::ADM_CMD_DEVICE_OPEN_V8 => {
                let (id_at, reply, minimum) = match h.opcode {
                    adm::ADM_CMD_DEVICE_OPEN_V5 => (4, adm::ADM_CMDRSP_DEVICE_OPEN_V5, 28),
                    adm::ADM_CMD_DEVICE_OPEN_V6 => (4, adm::ADM_CMDRSP_DEVICE_OPEN_V6, 44),
                    _ => (8, adm::ADM_CMDRSP_DEVICE_OPEN_V8, 28),
                };
                let port = half(b, id_at)?;
                if port != h.source.port || port != h.destination.port || b.len() < minimum {
                    return Err(INVALID);
                }
                let id = (0..255)
                    .find(|n| !self.processors.contains_key(n))
                    .ok_or(BUSY)?;
                self.processors.insert(id, port);
                Ok(Answer::Reply(reply, words(&[0, u32::from(id)])))
            }
            adm::ADM_CMD_DEVICE_CLOSE_V5 => {
                let copp = h.destination.port;
                if self.processors.get(&copp) != Some(&h.source.port) {
                    return Err(INVALID);
                }
                self.processors.remove(&copp);
                for connected in self.routes.values_mut() {
                    connected.retain(|&id| id != copp);
                }
                Ok(Answer::Basic)
            }
            adm::ADM_CMD_MATRIX_MAP_ROUTINGS_V5 | adm::ADM_CMD_STREAM_DEVICE_MAP_ROUTINGS_V5 => {
                let matrix = word(b, 0)?;
                let mut p = 8;
                let mut updates = Vec::new();
                for _ in 0..word(b, 4)? {
                    let session = half(b, p)?;
                    let n = half(b, p + 2)?;
                    p += 4;
                    let mut copps = Vec::new();
                    for _ in 0..n {
                        let id = half(b, p)?;
                        if !self.processors.contains_key(&id) {
                            return Err(INVALID);
                        }
                        copps.push(id);
                        p += 2;
                    }
                    p = p.next_multiple_of(4);
                    updates.push(((matrix, session), copps));
                }
                if b.len() != p {
                    return Err(INVALID);
                }
                self.routes.extend(updates);
                Ok(Answer::Basic)
            }
            0x0001_032c..=0x0001_032f | 0x0001_036c | 0x0001_036d => Ok(Answer::Basic),
            _ => Err(UNSUPPORTED),
        }
    }
    pub(super) fn parameter_cmd(
        &mut self,
        cx: &Ctx,
        h: Header,
        b: &[u8],
    ) -> Option<Response<Answer>> {
        let (layout, get) = match (h.destination.service, h.opcode) {
            (service::AFE, 0x0001_00ef | 0x0001_00f3)
            | (service::ASM, 0x0001_0da1)
            | (service::ADM, 0x0001_0328) => (Layout::Legacy, None),
            (service::AFE, 0x0001_00fa | 0x0001_00fc)
            | (service::ASM, 0x0001_320d)
            | (service::ADM, 0x0001_035d) => (Layout::Instances, None),
            (service::AFE, 0x0001_00f0) => (Layout::Legacy, Some(0x0001_0106)),
            (service::AFE, 0x0001_00fb) => (Layout::Instances, Some(0x0001_0108)),
            (service::ASM, 0x0001_0da2) => (Layout::Legacy, Some(0x0001_0da4)),
            (service::ASM, 0x0001_320e) => (Layout::Instances, Some(0x0001_320f)),
            (service::ADM, 0x0001_032a) => (Layout::Legacy, Some(0x0001_032b)),
            (service::ADM, 0x0001_035e) => (Layout::Instances, Some(0x0001_035f)),
            _ => return None,
        };
        Some(self.params(cx, h, b, layout, get))
    }
    fn params(
        &mut self,
        cx: &Ctx,
        h: Header,
        b: &[u8],
        layout: Layout,
        get: Option<u32>,
    ) -> Response<Answer> {
        let svc = h.destination.service;
        let port_cmd = svc == service::AFE && !matches!(h.opcode, 0x0001_00f3 | 0x0001_00fc);
        let port = if port_cmd {
            half(b, 0)?
        } else {
            h.destination.port
        };
        match svc {
            service::ADM if self.processors.get(&port) != Some(&h.source.port) => {
                return Err(INVALID);
            }
            service::ASM if !self.streams.contains_key(&port) => return Err(INVALID),
            _ => {}
        }
        let legacy = layout == Layout::Legacy;
        let service_first = h.opcode == 0x0001_00f3;
        let memory = if port_cmd || service_first { 4 } else { 0 };
        if let Some(op) = get {
            let at = memory + 12 + if legacy && port_cmd { 8 } else { 0 };
            let end = at + layout.bytes();
            let id = Id {
                module: word(b, at)?,
                instance: if legacy { 0 } else { half(b, at + 4)? },
                parameter: word(b, end - 8)?,
            };
            let n = word(b, end - 4)? as usize;
            if svc == service::AFE && id == afe::DEVICE_TIMING && n >= 24 {
                self.sample(port, cx.now())?;
            }
            let Some(data) = self.parameter(svc, port, id) else {
                return Ok(Answer::Reply(op, words(&[3])));
            };
            if data.len() > n {
                return Ok(Answer::Reply(op, words(&[2])));
            }
            let mut response = vec![0; 4 + layout.bytes() + data.len()];
            Parameter { id, data }
                .encode(layout, &mut response[4..])
                .map_err(|_| INVALID)?;
            return Ok(Answer::Reply(op, response));
        }
        let handle = word(b, memory + 8)?;
        let (len, start) = if port_cmd && legacy {
            (u32::from(half(b, 2)?), 16)
        } else if service_first {
            (word(b, 0)?, 16)
        } else {
            (word(b, memory + 12)?, memory + 16)
        };
        let mut external;
        let bytes = if handle == 0 {
            let data = b.get(start..).ok_or(INVALID)?;
            if data.len() != len as usize {
                return Err(INVALID);
            }
            data
        } else {
            let address = addr(b, memory)?;
            self.range(svc, handle, address, len)?;
            external = vec![0; len as usize];
            cx.read(BusAddr(address), &mut external);
            &external
        };
        let records = Parameters::new(layout, bytes)
            .collect::<Result<Vec<_>, _>>()
            .map_err(|_| INVALID)?;
        for p in records {
            let id = p.id;
            if svc == service::AFE {
                self.digital(port, p)?;
                if id == Id::new(afe::AFE_MODULE_AUDIO_DEV_INTERFACE, 0x0001_0238) {
                    self.lpaif(port, p.data)?;
                }
                self.slim_control(port, p)?;
                self.bluetooth(port, p)?;
                self.path(port, p)?;
                if id.module == afe::AFE_MODULE_AUDIO_DEV_INTERFACE
                    && matches!(
                        id.parameter,
                        afe::AFE_PARAM_ID_CODEC_DMA_CONFIG | afe::AFE_PARAM_ID_CODEC_DMA_DATA_ALIGN
                    )
                {
                    if self.running.contains(&port) {
                        return Err(BUSY);
                    }
                    codec_dma(port, p)?;
                }
                if id.parameter == afe::AFE_PARAM_ID_TDM_LANE_CONFIG
                    && matches!(
                        id.module,
                        afe::AFE_MODULE_AUDIO_DEV_INTERFACE | afe::AFE_MODULE_GROUP_DEVICE
                    )
                {
                    let target = half(p.data, 0)?;
                    if p.data.len() != 4 || half(p.data, 2)? == 0 {
                        return Err(INVALID);
                    }
                    if id.module == afe::AFE_MODULE_AUDIO_DEV_INTERFACE {
                        if !port_cmd || !tdm(port) || port != target {
                            return Err(INVALID);
                        }
                        if self.running.contains(&port) {
                            return Err(BUSY);
                        }
                    } else if port_cmd || tdm(target) || matches!(target, 0 | u16::MAX) {
                        return Err(INVALID);
                    }
                }
                if id == afe::TDM_SLOTS {
                    self.tdm_map(port, p.data)?;
                }
            }
            if svc == service::AFE
                && id.module == afe::AFE_MODULE_CLOCK_SET
                && matches!(
                    id.parameter,
                    afe::AFE_PARAM_ID_CLOCK_SET | afe::AFE_PARAM_ID_CLOCK_SET_V2
                )
            {
                self.clock(p)?;
            }
            if svc == service::AFE
                && id.module == afe::AFE_MODULE_AUDIO_DEV_INTERFACE
                && matches!(
                    id.parameter,
                    0x0001_020d
                        ..=0x0001_0213
                            | 0x0001_0219
                            | 0x0001_0244
                            | 0x0001_029d
                            | 0x0001_02c5
                            | afe::AFE_PARAM_ID_CODEC_DMA_CONFIG
                            | afe::AFE_PARAM_ID_USB_AUDIO_CONFIG
                )
            {
                if self.running.contains(&port) {
                    return Err(BUSY);
                }
                if id.parameter == afe::AFE_PARAM_ID_RT_PROXY_CONFIG {
                    super::proxy::timing(port, p.data)?;
                }
                if tdm(port) {
                    let map = afe::TDM_SLOTS;
                    self.parameters
                        .remove(&(svc, port, map.module, map.instance, map.parameter));
                }
                self.configured.insert(port, p.data.to_vec());
            }
            self.parameters.insert(
                (svc, port, id.module, id.instance, id.parameter),
                p.data.to_vec(),
            );
        }
        Ok(Answer::Basic)
    }
}
