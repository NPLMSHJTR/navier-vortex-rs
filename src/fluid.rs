//! 2D Incompressible Navier-Stokes CFD Solver:
//! Semi-Lagrangian Advection + Vorticity Confinement + SOR Pressure Projection + NACA Airfoil Geometry.

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Scenario {
    KarmanCylinder = 0,
    NacaAirfoil = 1,
    KelvinHelmholtz = 2,
    DualJets = 3,
    Freehand = 4,
}

impl Scenario {
    pub fn from_u32(v: u32) -> Self {
        match v {
            0 => Self::KarmanCylinder,
            1 => Self::NacaAirfoil,
            2 => Self::KelvinHelmholtz,
            3 => Self::DualJets,
            _ => Self::Freehand,
        }
    }
}

#[derive(Copy, Clone, Debug, Default)]
pub struct AeroTelemetry {
    pub steps: u32,
    pub max_divergence: f32,
    pub max_speed: f32,
    pub max_vorticity: f32,
    pub drag: f32,
    pub lift: f32,
}

pub struct FluidSolver {
    pub width: usize,
    pub height: usize,
    pub u: Vec<f32>,
    pub v: Vec<f32>,
    u_tmp: Vec<f32>,
    v_tmp: Vec<f32>,
    pub pressure: Vec<f32>,
    div: Vec<f32>,
    pub curl: Vec<f32>,
    pub dye_a: Vec<f32>,
    pub dye_b: Vec<f32>,
    dye_tmp: Vec<f32>,
    /// `1` = solid obstacle cell, `0` = open fluid cell.
    pub solid: Vec<u8>,
    pub scenario: Scenario,
    pub inflow_speed: f32,
    pub vorticity_conf: f32,
    pub viscosity: f32,
    pub angle_deg: f32,
    pub steps: u32,
}

impl FluidSolver {
    pub fn new(width: usize, height: usize) -> Self {
        let w = width.max(16);
        let h = height.max(16);
        let n = w * h;
        let mut solver = Self {
            width: w,
            height: h,
            u: vec![0.0; n],
            v: vec![0.0; n],
            u_tmp: vec![0.0; n],
            v_tmp: vec![0.0; n],
            pressure: vec![0.0; n],
            div: vec![0.0; n],
            curl: vec![0.0; n],
            dye_a: vec![0.0; n],
            dye_b: vec![0.0; n],
            dye_tmp: vec![0.0; n],
            solid: vec![0; n],
            scenario: Scenario::KarmanCylinder,
            inflow_speed: 1.55,
            vorticity_conf: 0.22,
            viscosity: 0.0004,
            angle_deg: 12.0,
            steps: 0,
        };
        solver.load_scenario(Scenario::KarmanCylinder);
        solver
    }

    #[inline]
    fn idx(&self, x: usize, y: usize) -> usize {
        y * self.width + x
    }

    pub fn clear_fields(&mut self) {
        self.u.fill(0.0);
        self.v.fill(0.0);
        self.pressure.fill(0.0);
        self.div.fill(0.0);
        self.curl.fill(0.0);
        self.dye_a.fill(0.0);
        self.dye_b.fill(0.0);
        self.steps = 0;
    }

    pub fn load_scenario(&mut self, scenario: Scenario) {
        self.scenario = scenario;
        self.clear_fields();
        self.solid.fill(0);

        match scenario {
            Scenario::KarmanCylinder => {
                let cx = (self.width as f32) * 0.24;
                let cy = (self.height as f32) * 0.5;
                let rad = (self.height as f32) * 0.095;
                self.stamp_circle_solid(cx, cy, rad, true);
                self.prefill_tunnel_velocity(self.inflow_speed);
            }
            Scenario::NacaAirfoil => {
                self.rebuild_airfoil();
                self.prefill_tunnel_velocity(self.inflow_speed);
            }
            Scenario::KelvinHelmholtz => {
                let mid = (self.height as f32) * 0.5;
                for y in 1..(self.height - 1) {
                    let dy = (y as f32) - mid;
                    let tanh_profile = (dy / 4.2).tanh();
                    for x in 1..(self.width - 1) {
                        let i = self.idx(x, y);
                        self.u[i] = 1.15 * tanh_profile;
                        // Small multi-mode vertical shear perturbation to trigger cat's-eye vortices
                        let kx = (x as f32) * std::f32::consts::TAU * 3.0 / (self.width as f32);
                        self.v[i] = 0.14 * kx.sin() * (-dy * dy / 75.0).exp();
                        if dy < 0.0 {
                            self.dye_a[i] = 0.95;
                        } else {
                            self.dye_b[i] = 0.95;
                        }
                    }
                }
            }
            Scenario::DualJets | Scenario::Freehand => {
                if scenario == Scenario::Freehand {
                    self.prefill_tunnel_velocity(self.inflow_speed * 0.8);
                }
            }
        }
    }

    fn prefill_tunnel_velocity(&mut self, speed: f32) {
        for y in 1..(self.height - 1) {
            for x in 1..(self.width - 1) {
                let i = self.idx(x, y);
                if self.solid[i] == 0 {
                    self.u[i] = speed;
                }
            }
        }
    }

    /// Rebuild analytical NACA 2415 cambered airfoil solid mask at `self.angle_deg`.
    pub fn rebuild_airfoil(&mut self) {
        self.solid.fill(0);
        let cx = (self.width as f32) * 0.30;
        let cy = (self.height as f32) * 0.50;
        let chord = (self.width as f32) * 0.28;
        let alpha = self.angle_deg.to_radians();
        let cos_a = alpha.cos();
        let sin_a = alpha.sin();

        // NACA 2415: max camber m = 0.02 at p = 0.4, thickness t = 0.15
        let m = 0.02_f32;
        let p = 0.40_f32;
        let t = 0.15_f32;

        for y in 2..(self.height - 2) {
            for x in 2..(self.width - 2) {
                let dx = (x as f32) - cx;
                let dy = (y as f32) - cy;
                // Rotate into chord-aligned frame (positive AoA tilts nose up: -y in screen coords)
                let lx = (dx * cos_a - dy * sin_a) / chord + 0.35;
                let ly = (dx * sin_a + dy * cos_a) / chord;

                if (0.0..=1.0).contains(&lx) {
                    let yt = 5.0
                        * t
                        * (0.2969 * lx.sqrt()
                            - 0.1260 * lx
                            - 0.3516 * lx * lx
                            + 0.2843 * lx * lx * lx
                            - 0.1015 * lx * lx * lx * lx);
                    let yc = if lx < p {
                        (m / (p * p)) * (2.0 * p * lx - lx * lx)
                    } else {
                        (m / ((1.0 - p) * (1.0 - p)))
                            * ((1.0 - 2.0 * p) + 2.0 * p * lx - lx * lx)
                    };
                    // Screen y increases downward, so camber shifts upward (-yc)
                    if (ly + yc).abs() <= yt {
                        let i = self.idx(x, y);
                        self.solid[i] = 1;
                        self.u[i] = 0.0;
                        self.v[i] = 0.0;
                        self.dye_a[i] = 0.0;
                        self.dye_b[i] = 0.0;
                    }
                }
            }
        }
    }

    pub fn set_angle_deg(&mut self, deg: f32) {
        self.angle_deg = deg.clamp(-30.0, 35.0);
        if self.scenario == Scenario::NacaAirfoil {
            self.rebuild_airfoil();
        }
    }

    pub fn stamp_circle_solid(&mut self, cx: f32, cy: f32, radius: f32, is_solid: bool) {
        let r2 = radius * radius;
        let x0 = ((cx - radius).floor() as isize).clamp(2, (self.width - 3) as isize) as usize;
        let x1 = ((cx + radius).ceil() as isize).clamp(2, (self.width - 3) as isize) as usize;
        let y0 = ((cy - radius).floor() as isize).clamp(2, (self.height - 3) as isize) as usize;
        let y1 = ((cy + radius).ceil() as isize).clamp(2, (self.height - 3) as isize) as usize;
        let mask = u8::from(is_solid);
        for y in y0..=y1 {
            let dy = (y as f32) - cy;
            for x in x0..=x1 {
                let dx = (x as f32) - cx;
                if dx * dx + dy * dy <= r2 {
                    let i = self.idx(x, y);
                    self.solid[i] = mask;
                    if is_solid {
                        self.u[i] = 0.0;
                        self.v[i] = 0.0;
                        self.dye_a[i] = 0.0;
                        self.dye_b[i] = 0.0;
                    }
                }
            }
        }
    }

    /// Inject interactive velocity impulse + glowing tracer dye at `(cx, cy)`.
    pub fn splat_force(&mut self, cx: f32, cy: f32, fx: f32, fy: f32, radius: f32, channel: u32) {
        let r2 = (radius * radius).max(1.0);
        let x0 = ((cx - radius * 2.0).floor() as isize).clamp(1, (self.width - 2) as isize) as usize;
        let x1 = ((cx + radius * 2.0).ceil() as isize).clamp(1, (self.width - 2) as isize) as usize;
        let y0 = ((cy - radius * 2.0).floor() as isize).clamp(1, (self.height - 2) as isize) as usize;
        let y1 = ((cy + radius * 2.0).ceil() as isize).clamp(1, (self.height - 2) as isize) as usize;
        for y in y0..=y1 {
            let dy = (y as f32) - cy;
            for x in x0..=x1 {
                let i = self.idx(x, y);
                if self.solid[i] != 0 {
                    continue;
                }
                let dx = (x as f32) - cx;
                let w = (-(dx * dx + dy * dy) / r2).exp();
                if w > 0.01 {
                    self.u[i] = (self.u[i] + fx * w).clamp(-4.5, 4.5);
                    self.v[i] = (self.v[i] + fy * w).clamp(-4.5, 4.5);
                    if channel == 0 {
                        self.dye_a[i] = (self.dye_a[i] + 0.9 * w).min(1.5);
                    } else {
                        self.dye_b[i] = (self.dye_b[i] + 0.9 * w).min(1.5);
                    }
                }
            }
        }
    }

    fn apply_sources_and_boundaries(&mut self) {
        let w = self.width;
        let h = self.height;

        match self.scenario {
            Scenario::KarmanCylinder | Scenario::NacaAirfoil | Scenario::Freehand => {
                let speed = self.inflow_speed;
                // Tiny sinusoidal wake trigger on early steps to initiate clean alternating vortex shedding
                let perturb = if self.steps < 80 {
                    0.06 * ((self.steps as f32) * 0.25).sin()
                } else {
                    0.0
                };
                let mid = h / 2;
                let band = (h / 5).max(8);
                for y in 1..(h - 1) {
                    let i0 = y * w;
                    let i1 = i0 + 1;
                    self.u[i0] = speed;
                    self.u[i1] = speed;
                    self.v[i0] = perturb;
                    self.v[i1] = perturb;

                    // Dual-color smoke streams split at wind-tunnel centerline + thin tracer streamlines
                    if y >= mid.saturating_sub(band) && y < mid {
                        self.dye_a[i1] = 1.0;
                        self.dye_b[i1] = 0.0;
                    } else if y >= mid && y <= (mid + band).min(h - 2) {
                        self.dye_a[i1] = 0.0;
                        self.dye_b[i1] = 1.0;
                    } else if (y & 7) == 0 {
                        self.dye_a[i1] = 0.55;
                    } else {
                        self.dye_a[i1] *= 0.85;
                        self.dye_b[i1] *= 0.85;
                    }

                    // Right boundary: zero-gradient open outflow
                    let r_in = y * w + (w - 2);
                    let r_out = y * w + (w - 1);
                    self.u[r_out] = self.u[r_in].max(0.0);
                    self.v[r_out] = self.v[r_in];
                    self.dye_a[r_out] = self.dye_a[r_in];
                    self.dye_b[r_out] = self.dye_b[r_in];
                }
            }
            Scenario::DualJets => {
                let mid = h / 2;
                let half_nozzle = (h / 14).max(4);
                let phase = ((self.steps as f32) * 0.07).sin() * 0.14;
                for y in mid.saturating_sub(half_nozzle)..=(mid + half_nozzle).min(h - 2) {
                    let il = y * w + 3;
                    let ir = y * w + (w - 4);
                    self.u[il] = 2.05;
                    self.v[il] = phase;
                    self.dye_a[il] = 1.15;

                    self.u[ir] = -2.05;
                    self.v[ir] = -phase;
                    self.dye_b[ir] = 1.15;
                }
                for y in 0..h {
                    self.u[y * w] = 0.0;
                    self.u[y * w + (w - 1)] = 0.0;
                }
            }
            Scenario::KelvinHelmholtz => {
                // Periodic horizontal wrap on left/right walls for continuous shear layer
                for y in 1..(h - 1) {
                    let l0 = y * w;
                    let l1 = l0 + 1;
                    let r1 = l0 + (w - 2);
                    let r0 = l0 + (w - 1);
                    self.u[l0] = self.u[r1];
                    self.v[l0] = self.v[r1];
                    self.dye_a[l0] = self.dye_a[r1];
                    self.dye_b[l0] = self.dye_b[r1];

                    self.u[r0] = self.u[l1];
                    self.v[r0] = self.v[l1];
                    self.dye_a[r0] = self.dye_a[l1];
                    self.dye_b[r0] = self.dye_b[l1];
                }
            }
        }

        // Top & bottom free-slip walls
        for x in 0..w {
            let top = x;
            let top_in = w + x;
            let bot = (h - 1) * w + x;
            let bot_in = (h - 2) * w + x;
            self.u[top] = self.u[top_in];
            self.v[top] = 0.0;
            self.u[bot] = self.u[bot_in];
            self.v[bot] = 0.0;
        }

        // Strict no-slip inside solid obstacles
        for i in 0..(w * h) {
            if self.solid[i] != 0 {
                self.u[i] = 0.0;
                self.v[i] = 0.0;
            }
        }
    }

    fn compute_vorticity_and_confine(&mut self, dt: f32) {
        let w = self.width;
        let h = self.height;
        self.curl.fill(0.0);

        for y in 1..(h - 1) {
            let row = y * w;
            for x in 1..(w - 1) {
                let i = row + x;
                if self.solid[i] != 0 {
                    continue;
                }
                let dvdx = 0.5 * (self.v[i + 1] - self.v[i - 1]);
                let dudy = 0.5 * (self.u[i + w] - self.u[i - w]);
                self.curl[i] = dvdx - dudy;
            }
        }

        let eps = self.vorticity_conf;
        if eps <= 1e-5 {
            return;
        }

        for y in 2..(h - 2) {
            let row = y * w;
            for x in 2..(w - 2) {
                let i = row + x;
                if self.solid[i] != 0 {
                    continue;
                }
                let dw_dx = 0.5 * (self.curl[i + 1].abs() - self.curl[i - 1].abs());
                let dw_dy = 0.5 * (self.curl[i + w].abs() - self.curl[i - w].abs());
                let len = (dw_dx * dw_dx + dw_dy * dw_dy).sqrt() + 1e-5;
                let nx = dw_dx / len;
                let ny = dw_dy / len;
                let omega = self.curl[i];
                // f_conf = eps * (N x omega_z) = eps * (ny * omega, -nx * omega)
                self.u[i] += dt * eps * ny * omega;
                self.v[i] -= dt * eps * nx * omega;
            }
        }
    }

    /// Compute discrete velocity divergence `max |du/dx + dv/dy|` across open interior fluid cells.
    pub fn max_divergence(&self) -> f32 {
        let w = self.width;
        let h = self.height;
        let mut max_d: f32 = 0.0;
        for y in 1..(h - 1) {
            let row = y * w;
            for x in 1..(w - 1) {
                let i = row + x;
                if self.solid[i] != 0 {
                    continue;
                }
                let d = 0.5 * ((self.u[i + 1] - self.u[i - 1]) + (self.v[i + w] - self.v[i - w]));
                max_d = max_d.max(d.abs());
            }
        }
        max_d
    }

    /// Helmholtz-Hodge divergence-free pressure projection via SOR Poisson relaxation.
    pub fn project(&mut self, iterations: u32) {
        let w = self.width;
        let h = self.height;
        self.div.fill(0.0);

        for y in 1..(h - 1) {
            let row = y * w;
            for x in 1..(w - 1) {
                let i = row + x;
                if self.solid[i] != 0 {
                    continue;
                }
                self.div[i] =
                    -0.5 * ((self.u[i + 1] - self.u[i - 1]) + (self.v[i + w] - self.v[i - w]));
            }
        }

        // Warm-started SOR Gauss-Seidel (omega = 1.65)
        let omega = 1.65_f32;
        for _ in 0..iterations {
            for y in 1..(h - 1) {
                let row = y * w;
                for x in 1..(w - 1) {
                    let i = row + x;
                    if self.solid[i] != 0 {
                        self.pressure[i] = 0.0;
                        continue;
                    }
                    let mut sum_p = 0.0_f32;
                    let mut count = 0.0_f32;
                    for nb in [i - 1, i + 1, i - w, i + w] {
                        if self.solid[nb] == 0 {
                            sum_p += self.pressure[nb];
                            count += 1.0;
                        }
                    }
                    if count > 0.0 {
                        let target = (self.div[i] + sum_p) / count;
                        self.pressure[i] += omega * (target - self.pressure[i]);
                    }
                }
            }
            // Right outflow Dirichlet p = 0 for wind tunnels (periodic wrap for Kelvin-Helmholtz)
            if self.scenario == Scenario::KelvinHelmholtz {
                for y in 1..(h - 1) {
                    let r = y * w;
                    self.pressure[r] = self.pressure[r + w - 2];
                    self.pressure[r + w - 1] = self.pressure[r + 1];
                }
            } else {
                for y in 1..(h - 1) {
                    let r = y * w;
                    self.pressure[r] = self.pressure[r + 1];
                    self.pressure[r + w - 1] = 0.0;
                }
            }
            for x in 0..w {
                self.pressure[x] = self.pressure[w + x];
                self.pressure[(h - 1) * w + x] = self.pressure[(h - 2) * w + x];
            }
        }

        // Subtract pressure gradient from velocity field
        for y in 1..(h - 1) {
            let row = y * w;
            for x in 1..(w - 1) {
                let i = row + x;
                if self.solid[i] != 0 {
                    self.u[i] = 0.0;
                    self.v[i] = 0.0;
                    continue;
                }
                let p_l = if self.solid[i - 1] == 0 { self.pressure[i - 1] } else { self.pressure[i] };
                let p_r = if self.solid[i + 1] == 0 { self.pressure[i + 1] } else { self.pressure[i] };
                let p_d = if self.solid[i - w] == 0 { self.pressure[i - w] } else { self.pressure[i] };
                let p_u = if self.solid[i + w] == 0 { self.pressure[i + w] } else { self.pressure[i] };
                self.u[i] -= 0.5 * (p_r - p_l);
                self.v[i] -= 0.5 * (p_u - p_d);
            }
        }
    }

    #[inline]
    fn sample_bilinear(field: &[f32], w: usize, h: usize, x: f32, y: f32) -> f32 {
        let cx = x.clamp(0.5, (w as f32) - 1.5);
        let cy = y.clamp(0.5, (h as f32) - 1.5);
        let x0 = cx.floor() as usize;
        let y0 = cy.floor() as usize;
        let x1 = x0 + 1;
        let y1 = y0 + 1;
        let sx = cx - (x0 as f32);
        let sy = cy - (y0 as f32);

        let r0 = y0 * w;
        let r1 = y1 * w;
        let top = field[r0 + x0] * (1.0 - sx) + field[r0 + x1] * sx;
        let bot = field[r1 + x0] * (1.0 - sx) + field[r1 + x1] * sx;
        top * (1.0 - sy) + bot * sy
    }

    fn advect(&mut self, dt: f32) {
        let w = self.width;
        let h = self.height;
        let periodic_x = self.scenario == Scenario::KelvinHelmholtz;
        let visc_damp = (1.0 - self.viscosity * dt).clamp(0.95, 1.0);
        let dye_decay = if self.scenario == Scenario::DualJets {
            0.994_f32
        } else {
            0.9985_f32
        };

        // Advect u and v
        for y in 1..(h - 1) {
            let row = y * w;
            for x in 1..(w - 1) {
                let i = row + x;
                if self.solid[i] != 0 {
                    self.u_tmp[i] = 0.0;
                    self.v_tmp[i] = 0.0;
                    continue;
                }
                let mut bx = (x as f32) - dt * self.u[i];
                let by = (y as f32) - dt * self.v[i];
                if periodic_x {
                    let span = (w - 2) as f32;
                    while bx < 1.0 {
                        bx += span;
                    }
                    while bx >= (w - 1) as f32 {
                        bx -= span;
                    }
                }
                self.u_tmp[i] = Self::sample_bilinear(&self.u, w, h, bx, by) * visc_damp;
                self.v_tmp[i] = Self::sample_bilinear(&self.v, w, h, bx, by) * visc_damp;
            }
        }
        std::mem::swap(&mut self.u, &mut self.u_tmp);
        std::mem::swap(&mut self.v, &mut self.v_tmp);

        // Advect dye A
        for y in 1..(h - 1) {
            let row = y * w;
            for x in 1..(w - 1) {
                let i = row + x;
                if self.solid[i] != 0 {
                    self.dye_tmp[i] = 0.0;
                    continue;
                }
                let mut bx = (x as f32) - dt * self.u[i];
                let by = (y as f32) - dt * self.v[i];
                if periodic_x {
                    let span = (w - 2) as f32;
                    while bx < 1.0 {
                        bx += span;
                    }
                    while bx >= (w - 1) as f32 {
                        bx -= span;
                    }
                }
                self.dye_tmp[i] = Self::sample_bilinear(&self.dye_a, w, h, bx, by) * dye_decay;
            }
        }
        std::mem::swap(&mut self.dye_a, &mut self.dye_tmp);

        // Advect dye B
        for y in 1..(h - 1) {
            let row = y * w;
            for x in 1..(w - 1) {
                let i = row + x;
                if self.solid[i] != 0 {
                    self.dye_tmp[i] = 0.0;
                    continue;
                }
                let mut bx = (x as f32) - dt * self.u[i];
                let by = (y as f32) - dt * self.v[i];
                if periodic_x {
                    let span = (w - 2) as f32;
                    while bx < 1.0 {
                        bx += span;
                    }
                    while bx >= (w - 1) as f32 {
                        bx -= span;
                    }
                }
                self.dye_tmp[i] = Self::sample_bilinear(&self.dye_b, w, h, bx, by) * dye_decay;
            }
        }
        std::mem::swap(&mut self.dye_b, &mut self.dye_tmp);
    }

    /// Advance the incompressible Navier-Stokes simulation by 1 time step.
    pub fn step(&mut self, dt: f32, pressure_iters: u32) {
        self.apply_sources_and_boundaries();
        self.compute_vorticity_and_confine(dt);
        self.project(pressure_iters);
        self.apply_sources_and_boundaries();
        self.advect(dt);
        self.apply_sources_and_boundaries();
        self.project(pressure_iters / 2 + 4);
        self.steps += 1;
    }

    /// Compute live aerodynamic Lift/Drag surface pressure integral and flow telemetry.
    pub fn telemetry(&self) -> AeroTelemetry {
        let w = self.width;
        let h = self.height;
        let mut max_speed = 0.0_f32;
        let mut max_vort = 0.0_f32;
        let mut drag = 0.0_f32;
        let mut lift = 0.0_f32;

        for y in 1..(h - 1) {
            let row = y * w;
            for x in 1..(w - 1) {
                let i = row + x;
                if self.solid[i] != 0 {
                    // Surface pressure force on solid cell boundary
                    if self.solid[i - 1] == 0 {
                        drag += self.pressure[i - 1];
                    }
                    if self.solid[i + 1] == 0 {
                        drag -= self.pressure[i + 1];
                    }
                    if self.solid[i - w] == 0 {
                        // Top surface pushes downward (-lift)
                        lift -= self.pressure[i - w];
                    }
                    if self.solid[i + w] == 0 {
                        // Bottom surface pushes upward (+lift)
                        lift += self.pressure[i + w];
                    }
                } else {
                    let spd = (self.u[i] * self.u[i] + self.v[i] * self.v[i]).sqrt();
                    max_speed = max_speed.max(spd);
                    max_vort = max_vort.max(self.curl[i].abs());
                }
            }
        }

        AeroTelemetry {
            steps: self.steps,
            max_divergence: self.max_divergence(),
            max_speed,
            max_vorticity: max_vort,
            drag,
            lift,
        }
    }
}
