//! Real-time 5-mode Scientific CFD Visualizer rendering directly into RGBA8 linear memory.

use crate::fluid::FluidSolver;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum VizMode {
    DualDye = 0,
    Vorticity = 1,
    Pressure = 2,
    Speed = 3,
    Schlieren = 4,
}

impl VizMode {
    pub fn from_u32(v: u32) -> Self {
        match v {
            0 => Self::DualDye,
            1 => Self::Vorticity,
            2 => Self::Pressure,
            3 => Self::Speed,
            _ => Self::Schlieren,
        }
    }
}

#[inline]
fn to_u8(v: f32) -> u8 {
    (v.clamp(0.0, 1.0) * 255.0 + 0.5) as u8
}

/// Render the current CFD fields into an `RGBA8` buffer (`width * height * 4` bytes).
pub fn render_fluid_rgba(solver: &FluidSolver, mode: VizMode, out: &mut [u8]) {
    let w = solver.width;
    let h = solver.height;
    let expected = w * h * 4;
    if out.len() < expected {
        return;
    }

    for y in 0..h {
        let row = y * w;
        for x in 0..w {
            let i = row + x;
            let p = i * 4;

            // Crisp metallic-bevel obstacle shading
            if solver.solid[i] != 0 {
                let edge = x > 0
                    && x + 1 < w
                    && y > 0
                    && y + 1 < h
                    && (solver.solid[i - 1] == 0
                        || solver.solid[i + 1] == 0
                        || solver.solid[i - w] == 0
                        || solver.solid[i + w] == 0);
                if edge {
                    out[p] = 226;
                    out[p + 1] = 232;
                    out[p + 2] = 240;
                } else {
                    out[p] = 34;
                    out[p + 1] = 44;
                    out[p + 2] = 64;
                }
                out[p + 3] = 255;
                continue;
            }

            let (r, g, b) = match mode {
                VizMode::DualDye => {
                    let da = solver.dye_a[i].clamp(0.0, 1.3);
                    let db = solver.dye_b[i].clamp(0.0, 1.3);
                    let vort_glow = (solver.curl[i].abs() * 0.45).min(0.35);
                    let r = 0.025 + 0.14 * da + 0.98 * db + 0.25 * vort_glow;
                    let g = 0.04 + 0.88 * da + 0.44 * db + 0.12 * vort_glow;
                    let b = 0.09 + 0.94 * da + 0.22 * db + 0.35 * vort_glow;
                    (r, g, b)
                }
                VizMode::Vorticity => {
                    let c = (solver.curl[i] * 2.4).clamp(-1.0, 1.0);
                    if c >= 0.0 {
                        // Counter-clockwise: obsidian -> molten coral -> solar gold
                        (0.03 + 0.97 * c.powf(0.72), 0.04 + 0.65 * c * c, 0.08 + 0.18 * c)
                    } else {
                        // Clockwise: obsidian -> deep cobalt -> electric cyan
                        let a = -c;
                        (0.03 + 0.16 * a * a, 0.05 + 0.85 * a.powf(0.82), 0.10 + 0.90 * a.powf(0.65))
                    }
                }
                VizMode::Pressure => {
                    let pr = (solver.pressure[i] * 0.55).clamp(-1.0, 1.0);
                    if pr >= 0.0 {
                        // High pressure stagnation zone -> warm amber-white
                        (0.06 + 0.94 * pr.powf(0.75), 0.08 + 0.78 * pr, 0.14 + 0.30 * pr * pr)
                    } else {
                        // Low pressure vortex core -> vivid indigo-cyan
                        let a = -pr;
                        (0.06 + 0.42 * a * a, 0.08 + 0.52 * a, 0.16 + 0.84 * a.powf(0.72))
                    }
                }
                VizMode::Speed => {
                    let spd = ((solver.u[i] * solver.u[i] + solver.v[i] * solver.v[i]).sqrt() / 2.6)
                        .clamp(0.0, 1.0);
                    let r = (1.5 * spd - 0.15).clamp(0.0, 1.0);
                    let g = (1.8 * spd * spd).clamp(0.0, 1.0);
                    let b = (0.2 + 0.95 * (1.0 - (spd - 0.38).abs() * 2.1)).clamp(0.0, 1.0);
                    (r, g, b)
                }
                VizMode::Schlieren => {
                    let gx = if x > 0 && x + 1 < w {
                        (solver.pressure[i + 1] - solver.pressure[i - 1])
                            + 0.7 * (solver.dye_a[i + 1] - solver.dye_a[i - 1])
                    } else {
                        0.0
                    };
                    let gy = if y > 0 && y + 1 < h {
                        (solver.pressure[i + w] - solver.pressure[i - w])
                            + 0.7 * (solver.dye_b[i + w] - solver.dye_b[i - w])
                    } else {
                        0.0
                    };
                    let grad = (gx * gx + gy * gy).sqrt();
                    let shade = (1.0 - (-grad * 3.8).exp()).clamp(0.0, 1.0);
                    let l = 0.08 + 0.88 * shade;
                    (l * 0.88, l * 0.95, (l * 1.06).min(1.0))
                }
            };

            out[p] = to_u8(r);
            out[p + 1] = to_u8(g);
            out[p + 2] = to_u8(b);
            out[p + 3] = 255;
        }
    }
}
