//! The TCP a robot is checked with: never robots.yaml's, always from the dressed URDF.
//!
//! In order: the dressed URDF's own `tcp` frame or its tool's declared TCP (see
//! [`crate::services::tcp::planner_tcp`]); else an estimate from the tool's meshes (`estimated`).

use std::path::Path;

use factoryos_protocol::fitter::ToolTcp;

use super::kinematics;
use crate::services::tcp::{PlannerTcp, TcpSource, ToolCatalogues, planner_tcp};

/// The TCP of the dressed robot `urdf_path` (parsed: `robot`), in its tip link.
pub fn resolve(urdf_path: &Path, robot: &urdf_rs::Robot, tools: &ToolCatalogues) -> ToolTcp {
    let tip = kinematics::tip_link(robot).unwrap_or_default().to_owned();
    let declared = planner_tcp(urdf_path, tools).ok().flatten();
    match &declared {
        Some(PlannerTcp { tip_link, offset, source: TcpSource::Frame, axis, .. }) => {
            // the frame's own working direction: a tool may work off the flange axis (a gun at 90°)
            return ToolTcp { tip_link: tip_link.clone(), offset: *offset, axis: *axis, source: "urdf:tcp".to_owned() };
        }
        Some(PlannerTcp { tip_link, offset, source: TcpSource::Tool(path), .. }) => {
            let name = path.file_stem().unwrap_or_default().to_string_lossy();
            return ToolTcp { tip_link: tip_link.clone(), offset: *offset, axis: snap_axis(*offset), source: format!("tool:{name}") };
        }
        _ => {}
    }
    match declared {
        Some(PlannerTcp { tip_link, offset, .. }) => {
            ToolTcp { tip_link, offset, axis: snap_axis(offset), source: "estimated".to_owned() }
        }
        None => ToolTcp { tip_link: tip, offset: [0.0; 3], axis: [-1.0, 0.0, 0.0], source: "flange".to_owned() },
    }
}

/// The tool axis for an offset alone: its dominant direction.
fn snap_axis(offset: [f64; 3]) -> [f64; 3] {
    let i = (0..3).max_by(|&a, &b| offset[a].abs().total_cmp(&offset[b].abs())).unwrap_or(0);
    let mut axis = [0.0; 3];
    axis[i] = if offset[i] < 0.0 { -1.0 } else { 1.0 };
    if offset.iter().all(|v| v.abs() < 1e-9) {
        return [-1.0, 0.0, 0.0];
    }
    axis
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::services::reach::kinematics::tests::kr240;

    fn fixture() -> std::path::PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/jam2/kr240r2900__WELDING_GUN/kr240r2900__WELDING_GUN.urdf")
    }

    #[test]
    fn the_dressed_welding_gun_tcp() {
        let path = fixture();
        let tcp = resolve(&path, &urdf_rs::read_file(&path).unwrap(), &ToolCatalogues::default());
        assert_eq!(tcp.source, "urdf:tcp");
        assert_eq!(tcp.tip_link, "like_kr240r2900_link_6");
        for (got, want) in tcp.offset.iter().zip([-0.4906, 0.0, -0.2973]) {
            assert!((got - want).abs() < 1e-3, "{:?}", tcp.offset);
        }
        for (got, want) in tcp.axis.iter().zip([0.0, 0.0, -1.0]) {
            assert!((got - want).abs() < 1e-6, "{:?}", tcp.axis);
        }
    }

    #[test]
    fn without_a_tcp_the_flange() {
        let robot = kr240();
        let tcp = resolve(Path::new("a/kr240r2900.urdf"), &robot, &ToolCatalogues::default());
        assert_eq!((tcp.source.as_str(), tcp.offset), ("flange", [0.0; 3]));
    }

    #[test]
    fn a_tcp_frame_in_the_urdf_wins() {
        let dir = std::env::temp_dir().join(format!("factoryos-reach-tcp-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("kr240r2900__WELDING_GUN.urdf");
        let fixture_frame = r#"<origin xyz="-0.490610491 0 -0.297314" rpy="0 -1.5707963268 -0"/>"#;
        let text = std::fs::read_to_string(fixture()).unwrap();
        assert!(text.contains(fixture_frame));
        std::fs::write(&path, text.replace(fixture_frame, r#"<origin xyz="-0.9 0.01 0.0" rpy="0 0 0"/>"#)).unwrap();
        let robot = urdf_rs::read_file(&path).unwrap();
        let tcp = resolve(&path, &robot, &ToolCatalogues::default());
        assert_eq!(tcp.source, "urdf:tcp");
        assert_eq!(tcp.offset, [-0.9, 0.01, 0.0]);
        assert_eq!(tcp.axis, [-1.0, 0.0, 0.0]);
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn a_gun_at_90_degrees_is_checked_along_its_own_axis() {
        let dir = crate::services::tcp::tests::TestDir::new();
        let path = crate::services::tcp::tests::dressed_with_frame(dir.path(), "-0.4906 0 -0.2973", "0 -1.5707963268 0");
        let robot = urdf_rs::read_file(&path).unwrap();
        let tcp = resolve(&path, &robot, &ToolCatalogues::default());
        assert_eq!(tcp.source, "urdf:tcp");
        for (got, want) in tcp.axis.iter().zip([0.0, 0.0, -1.0]) {
            assert!((got - want).abs() < 1e-6, "{:?}", tcp.axis);
        }
    }

    #[test]
    fn the_axis_snaps_to_the_dominant_direction() {
        assert_eq!(snap_axis([0.1, -0.5, 0.0]), [0.0, -1.0, 0.0]);
        assert_eq!(snap_axis([0.0; 3]), [-1.0, 0.0, 0.0]);
    }
}
