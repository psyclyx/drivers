//! RPM resource client over the GLINK/IPCC removal fixture.
use interconnect::Path as _;
use qcom_icc::{
    Bandwidth, Binding, Config, Controller, Path,
    holi::{MASTER_AMPSS_M0, MASTER_UFS_MEM, SLAVE_EBI, SLAVE_UFS_MEM_CFG},
};
use qcom_icc_model::{Clocks, Model};
use qcom_rpm::Controller as Transport;
use qcom_rpm_model::{CONFIG as SERVICE, link};
use sim::{DMA_BASE, Sim};
#[test]
fn audit_and_removal() {
    link::sweep(&async |port, s| {
        let mut bytes = [0; 320];
        let mut endpoint =
            Transport::<1>::new(SERVICE, &mut bytes, &mut []).map_err(|e| e.kind())?;
        endpoint.start(s).map_err(|e| e.kind())?;
        let mut bus = endpoint.bus(port);
        let memory = Sim::new(Model::default(), DMA_BASE);
        let system = Sim::new(Model::default(), DMA_BASE);
        let mut icc =
            Controller::<_, _, 3>::new(memory.mmio(), system.mmio(), Config::HOLI).unwrap();
        let mut cc = Clocks::default();
        let path = Path::new(MASTER_AMPSS_M0, SLAVE_EBI).unwrap();
        icc.start(&mut bus, &mut cc, s)
            .await
            .map_err(|e| e.kind())?;
        icc.port(&mut cc, 0, path, false)
            .unwrap()
            .request(&mut bus, s, Bandwidth::kbps(800_000, 1_200_000))
            .await
            .map_err(|e| e.kind())?;
        let data = Binding {
            client: 1,
            path: Path::new(MASTER_UFS_MEM, SLAVE_EBI).unwrap(),
            active_only: false,
        };
        let config = Binding {
            client: 2,
            path: Path::new(MASTER_AMPSS_M0, SLAVE_UFS_MEM_CFG).unwrap(),
            active_only: true,
        };
        let mut group = icc.ports(&mut cc, [data, config]).unwrap();
        let pair = [
            Bandwidth::kbps(200_000, 400_000),
            Bandwidth::kbps(500, 1_000),
        ];
        if let Err(error) = group.request(&mut bus, s, pair).await {
            assert_eq!(group.pending(), Some(&pair));
            assert_eq!(group.committed(), [None; 2]);
            return Err(error.kind());
        }
        assert_eq!(group.pending(), None);
        icc.stop(&mut bus, &mut cc, s).await.map_err(|e| e.kind())?;
        endpoint.stop(s).map_err(|e| e.kind())
    });
}
