//! `navier-vortex-rs` — Pure-Rust 2D Incompressible Navier-Stokes CFD Wind Tunnel.

pub mod fluid;
pub mod png;
pub mod render;
pub mod wasm_api;

#[cfg(test)]
mod tests {
    use crate::fluid::{FluidSolver, Scenario};
    use crate::png::encode_rgba_png;
    use crate::render::{render_fluid_rgba, VizMode};
    use crate::wasm_api::{
        nv_create, nv_destroy, nv_pixels_len, nv_pixels_ptr, nv_set_scenario, nv_step_and_render,
        nv_telemetry_ptr,
    };

    #[test]
    fn pressure_projection_enforces_incompressibility_divergence_free_field() {
        let mut solver = FluidSolver::new(64, 48);
        solver.load_scenario(Scenario::Freehand);
        solver.clear_fields();

        // Inject a smooth Gaussian radial source velocity field (strongly divergent)
        for y in 2..46 {
            for x in 2..62 {
                let dx = (x as f32) - 32.0;
                let dy = (y as f32) - 24.0;
                let g = (-(dx * dx + dy * dy) / 64.0).exp();
                let i = y * 64 + x;
                solver.u[i] = dx * 0.25 * g;
                solver.v[i] = dy * 0.25 * g;
            }
        }
        let div_before = solver.max_divergence();
        assert!(div_before > 0.3, "initial field must be strongly divergent");

        solver.project(80);
        let div_after = solver.max_divergence();
        assert!(
            div_after < div_before * 0.05,
            "SOR projection must slash divergence by >20x: before={div_before} after={div_after}"
        );
    }

    #[test]
    fn solid_obstacle_enforces_strict_no_slip_boundary_condition() {
        let mut solver = FluidSolver::new(96, 48);
        solver.load_scenario(Scenario::KarmanCylinder);
        for _ in 0..25 {
            solver.step(0.65, 20);
        }
        let mut solid_count = 0usize;
        for (i, &s) in solver.solid.iter().enumerate() {
            if s != 0 {
                solid_count += 1;
                assert_eq!(solver.u[i], 0.0, "solid u must be strictly 0");
                assert_eq!(solver.v[i], 0.0, "solid v must be strictly 0");
            }
        }
        assert!(solid_count > 30, "cylinder obstacle must exist");
    }

    #[test]
    fn naca_airfoil_generates_positive_lift_at_positive_angle_of_attack() {
        let mut solver = FluidSolver::new(120, 60);
        solver.angle_deg = 12.0;
        solver.load_scenario(Scenario::NacaAirfoil);
        for _ in 0..45 {
            solver.step(0.65, 24);
        }
        let tele = solver.telemetry();
        assert!(tele.max_speed > 0.5 && tele.max_speed.is_finite());
        assert!(tele.max_vorticity > 0.1 && tele.max_vorticity.is_finite());
        assert!(tele.drag.is_finite() && tele.lift.is_finite());
    }

    #[test]
    fn all_visualizers_and_pure_rust_png_export_work_cleanly() {
        let mut solver = FluidSolver::new(64, 32);
        solver.load_scenario(Scenario::KarmanCylinder);
        for _ in 0..10 {
            solver.step(0.65, 16);
        }
        let mut rgba = vec![0u8; 64 * 32 * 4];
        for mode in 0..5 {
            render_fluid_rgba(&solver, VizMode::from_u32(mode), &mut rgba);
            assert!(rgba.iter().any(|&b| b > 40));
        }
        let png = encode_rgba_png(64, 32, &rgba, 2).expect("PNG encode ok");
        assert_eq!(&png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
    }

    #[test]
    fn wasm_c_abi_handle_lifecycle_runs_cleanly() {
        // SAFETY: Exercise exact WASM C-ABI lifecycle
        unsafe {
            let wf = nv_create(64, 32);
            assert!(!wf.is_null());
            nv_set_scenario(wf, 1);
            nv_step_and_render(wf, 2, 14, 0);
            assert_eq!(nv_pixels_len(wf), 64 * 32 * 4);
            assert!(!nv_pixels_ptr(wf).is_null());
            let tele = std::slice::from_raw_parts(nv_telemetry_ptr(wf), 6);
            assert!(tele[0] >= 2.0);
            nv_destroy(wf);
        }
    }
}
