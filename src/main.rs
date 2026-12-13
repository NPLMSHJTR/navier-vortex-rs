//! Native CLI for `navier-vortex-rs`: headless Navier-Stokes wind tunnel benchmark & PNG renderer.

use std::env;
use std::fs;
use std::process::ExitCode;
use std::time::Instant;

use navier_vortex::fluid::{FluidSolver, Scenario};
use navier_vortex::png::encode_rgba_png;
use navier_vortex::render::{render_fluid_rgba, VizMode};

fn print_help() {
    println!(
        "navier-vortex-rs v1.0.0 — Pure-Rust 2D Incompressible Navier-Stokes CFD Wind Tunnel\n\n\
         USAGE:\n  navier-vortex [OPTIONS]\n\n\
         OPTIONS:\n  \
           --scenario <karman|airfoil|kh|jets>  CFD scenario (default: karman)\n  \
           --viz <dye|vorticity|pressure|speed|schlieren>  Visualizer (default: dye)\n  \
           --width <px>       Grid width (default: 240)\n  \
           --height <px>      Grid height (default: 120)\n  \
           --steps <n>        Simulation steps (default: 240)\n  \
           --aoa <deg>        NACA 2415 Angle of Attack in degrees (default: 12)\n  \
           --output <out.png> Save rendered CFD snapshot PNG\n  \
           --scale <k>        PNG integer upscale factor (default: 3)\n  \
           --smoke-test       Fast headless CFD verification & throughput check\n  \
           --help             Print this help message"
    );
}

fn main() -> ExitCode {
    let mut scenario = Scenario::KarmanCylinder;
    let mut viz = VizMode::DualDye;
    let mut width: usize = 240;
    let mut height: usize = 120;
    let mut steps: u32 = 240;
    let mut aoa: f32 = 12.0;
    let mut scale: u32 = 3;
    let mut output: Option<String> = None;
    let mut smoke_test = false;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--help" | "-h" => {
                print_help();
                return ExitCode::SUCCESS;
            }
            "--smoke-test" => {
                smoke_test = true;
                width = 160;
                height = 80;
                steps = 40;
            }
            "--scenario" => {
                let Some(v) = args.next() else {
                    eprintln!("missing value for --scenario");
                    return ExitCode::FAILURE;
                };
                scenario = match v.as_str() {
                    "karman" => Scenario::KarmanCylinder,
                    "airfoil" => Scenario::NacaAirfoil,
                    "kh" => Scenario::KelvinHelmholtz,
                    "jets" => Scenario::DualJets,
                    _ => {
                        eprintln!("unknown scenario `{v}`");
                        return ExitCode::FAILURE;
                    }
                };
            }
            "--viz" => {
                let Some(v) = args.next() else {
                    eprintln!("missing value for --viz");
                    return ExitCode::FAILURE;
                };
                viz = match v.as_str() {
                    "dye" => VizMode::DualDye,
                    "vorticity" => VizMode::Vorticity,
                    "pressure" => VizMode::Pressure,
                    "speed" => VizMode::Speed,
                    "schlieren" => VizMode::Schlieren,
                    _ => {
                        eprintln!("unknown visualizer `{v}`");
                        return ExitCode::FAILURE;
                    }
                };
            }
            "--width" => {
                let Some(v) = args.next().and_then(|s| s.parse().ok()) else {
                    eprintln!("invalid --width");
                    return ExitCode::FAILURE;
                };
                width = v;
            }
            "--height" => {
                let Some(v) = args.next().and_then(|s| s.parse().ok()) else {
                    eprintln!("invalid --height");
                    return ExitCode::FAILURE;
                };
                height = v;
            }
            "--steps" => {
                let Some(v) = args.next().and_then(|s| s.parse().ok()) else {
                    eprintln!("invalid --steps");
                    return ExitCode::FAILURE;
                };
                steps = v;
            }
            "--aoa" => {
                let Some(v) = args.next().and_then(|s| s.parse().ok()) else {
                    eprintln!("invalid --aoa");
                    return ExitCode::FAILURE;
                };
                aoa = v;
            }
            "--scale" => {
                let Some(v) = args.next().and_then(|s| s.parse().ok()) else {
                    eprintln!("invalid --scale");
                    return ExitCode::FAILURE;
                };
                scale = v;
            }
            "--output" | "-o" => {
                output = args.next();
            }
            other => {
                eprintln!("unknown argument `{other}`");
                return ExitCode::FAILURE;
            }
        }
    }

    let mut solver = FluidSolver::new(width, height);
    solver.angle_deg = aoa;
    solver.load_scenario(scenario);

    let t0 = Instant::now();
    for _ in 0..steps {
        solver.step(0.65, 22);
    }
    let dt = t0.elapsed().as_secs_f64();
    let tele = solver.telemetry();
    let mcells_s = ((width * height) as f64 * f64::from(steps)) / (dt.max(1e-6) * 1_000_000.0);

    let mut rgba = vec![0u8; width * height * 4];
    render_fluid_rgba(&solver, viz, &mut rgba);

    if smoke_test {
        let png = match encode_rgba_png(width as u32, height as u32, &rgba, 1) {
            Ok(p) => p,
            Err(e) => {
                eprintln!("PNG encode failed: {e}");
                return ExitCode::FAILURE;
            }
        };
        println!(
            "[OK] CFD {}x{} x {} steps in {dt:.3}s ({mcells_s:.1} Mcells/s, max|div|={:.4}, max|curl|={:.3}, PNG {} bytes)",
            width, height, steps, tele.max_divergence, tele.max_vorticity, png.len()
        );
        return ExitCode::SUCCESS;
    }

    if let Some(path) = output {
        match encode_rgba_png(width as u32, height as u32, &rgba, scale)
            .map_err(String::from)
            .and_then(|bytes| fs::write(&path, bytes).map_err(|e| e.to_string()))
        {
            Ok(()) => println!("Saved CFD snapshot to {path}"),
            Err(e) => {
                eprintln!("error saving {path}: {e}");
                return ExitCode::FAILURE;
            }
        }
    }

    println!(
        "[navier-vortex] {}x{} x {} steps in {dt:.3}s ({mcells_s:.1} Mcells/s) | max|div|={:.4} drag={:.2} lift={:.2}",
        width, height, steps, tele.max_divergence, tele.drag, tele.lift
    );
    ExitCode::SUCCESS
}
