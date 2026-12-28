//! Send one frame through two mixers and sample both sides of the seam.
use qcom_sde13::{Color, Config, Fill, Frame};
use qcom_sde13_model::{Display, bind};
use scanout::Rect;
use sim::{DMA_BASE, Sim};
fn main() {
    let mut link = dsi_model::LINK;
    link.traffic = dsi::Traffic::Command;
    link.compression = Some(dsc::Config {
        geometry: dsc::Geometry {
            width: link.mode.hdisplay,
            height: link.mode.vdisplay,
            slice_width: link.mode.hdisplay / 2,
            slice_height: 40,
        },
        version: dsc::Version::V1_2,
        profile: dsc::Profile::Deep,
        id: 0,
    });
    let sim = Sim::new(Display::default(), DMA_BASE);
    let mut c = bind(sim.mmio(), Config::new(link, 3)).unwrap();
    let seam = u32::from(link.mode.hdisplay) / 2;
    let fills = [Fill {
        stage: 1,
        rect: Rect::new(seam.cast_signed() - 5, 70, 10, 100),
        color: Color {
            red: 1023,
            green: 512,
            ..Color::BLACK
        },
        exterior: false,
    }];
    sim.run(async {
        c.reset(&sim).await?;
        c.configure(&sim).await?;
        c.commit(
            &sim,
            &Frame {
                fills: &fills,
                ..Frame::BLACK
            },
        )
        .await
    })
    .unwrap();
    sim.with_device(|d, cx| {
        for x in seam - 5..seam + 5 {
            assert_eq!(d.sample(cx, x, 70), Some([1023, 512, 0]));
        }
        assert_eq!(d.sample(cx, seam + 5, 70), Some([0; 3]));
    });
    sim.run(c.stop(&sim)).unwrap();
    println!("SDE 13.0 mixer pair ok");
}
