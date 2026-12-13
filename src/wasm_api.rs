//! WebAssembly C-ABI Exports for `navier-vortex-rs` using explicit heap handles (`Box::into_raw`).

use std::ptr;

use crate::fluid::{FluidSolver, Scenario};
use crate::render::{render_fluid_rgba, VizMode};

pub struct WasmFluid {
    solver: FluidSolver,
    rgba: Vec<u8>,
    telemetry_buf: [f32; 6],
}

#[no_mangle]
pub extern "C" fn nv_create(width: u32, height: u32) -> *mut WasmFluid {
    let solver = FluidSolver::new(width as usize, height as usize);
    let len = solver.width * solver.height * 4;
    Box::into_raw(Box::new(WasmFluid {
        solver,
        rgba: vec![0; len],
        telemetry_buf: [0.0; 6],
    }))
}

/// Switch wind-tunnel scenario (`0`=Karman, `1`=NACA Airfoil, `2`=Kelvin-Helmholtz, `3`=Dual Jets, `4`=Freehand).
///
/// # Safety
/// `ptr` must be null or a valid pointer returned by `nv_create`.
#[no_mangle]
pub unsafe extern "C" fn nv_set_scenario(ptr: *mut WasmFluid, scenario_id: u32) {
    if let Some(wf) = ptr.as_mut() {
        wf.solver.load_scenario(Scenario::from_u32(scenario_id));
    }
}

/// Configure live physical wind-tunnel parameters.
///
/// # Safety
/// `ptr` must be null or a valid pointer returned by `nv_create`.
#[no_mangle]
pub unsafe extern "C" fn nv_set_params(
    ptr: *mut WasmFluid,
    inflow_speed: f32,
    vorticity_conf: f32,
    viscosity: f32,
    angle_deg: f32,
) {
    if let Some(wf) = ptr.as_mut() {
        wf.solver.inflow_speed = inflow_speed.clamp(0.1, 3.2);
        wf.solver.vorticity_conf = vorticity_conf.clamp(0.0, 0.8);
        wf.solver.viscosity = viscosity.clamp(0.0, 0.02);
        if (wf.solver.angle_deg - angle_deg).abs() > 1e-3 {
            wf.solver.set_angle_deg(angle_deg);
        }
    }
}

/// Advance the CFD simulation by `substeps` steps and render RGBA8 visualization into linear memory.
///
/// # Safety
/// `ptr` must be null or a valid pointer returned by `nv_create`.
#[no_mangle]
pub unsafe extern "C" fn nv_step_and_render(
    ptr: *mut WasmFluid,
    substeps: u32,
    pressure_iters: u32,
    viz_mode: u32,
) {
    let Some(wf) = ptr.as_mut() else {
        return;
    };
    let n = substeps.clamp(1, 6);
    let iters = pressure_iters.clamp(8, 48);
    for _ in 0..n {
        wf.solver.step(0.65, iters);
    }
    render_fluid_rgba(&wf.solver, VizMode::from_u32(viz_mode), &mut wf.rgba);

    let tele = wf.solver.telemetry();
    wf.telemetry_buf = [
        tele.steps as f32,
        tele.max_divergence,
        tele.max_speed,
        tele.max_vorticity,
        tele.drag,
        tele.lift,
    ];
}

/// Re-render RGBA8 buffer immediately (when changing visualization mode while paused).
///
/// # Safety
/// `ptr` must be null or a valid pointer returned by `nv_create`.
#[no_mangle]
pub unsafe extern "C" fn nv_render_only(ptr: *mut WasmFluid, viz_mode: u32) {
    if let Some(wf) = ptr.as_mut() {
        render_fluid_rgba(&wf.solver, VizMode::from_u32(viz_mode), &mut wf.rgba);
    }
}

/// Paint or erase a circular solid obstacle cell cluster at `(cx, cy)`.
///
/// # Safety
/// `ptr` must be null or a valid pointer returned by `nv_create`.
#[no_mangle]
pub unsafe extern "C" fn nv_paint_solid(
    ptr: *mut WasmFluid,
    cx: f32,
    cy: f32,
    radius: f32,
    is_solid: u32,
) {
    if let Some(wf) = ptr.as_mut() {
        wf.solver
            .stamp_circle_solid(cx, cy, radius.clamp(1.5, 24.0), is_solid != 0);
    }
}

/// Inject interactive velocity stir & glowing dye splat at `(cx, cy)`.
///
/// # Safety
/// `ptr` must be null or a valid pointer returned by `nv_create`.
#[allow(clippy::too_many_arguments)]
#[no_mangle]
pub unsafe extern "C" fn nv_splat_force(
    ptr: *mut WasmFluid,
    cx: f32,
    cy: f32,
    fx: f32,
    fy: f32,
    radius: f32,
    channel: u32,
) {
    if let Some(wf) = ptr.as_mut() {
        wf.solver
            .splat_force(cx, cy, fx, fy, radius.clamp(2.0, 20.0), channel);
    }
}

/// Pointer to `width * height * 4` RGBA8 framebuffer in WASM linear memory.
///
/// # Safety
/// `ptr` must be null or a valid pointer returned by `nv_create`.
#[no_mangle]
pub unsafe extern "C" fn nv_pixels_ptr(ptr: *const WasmFluid) -> *const u8 {
    match ptr.as_ref() {
        Some(wf) => wf.rgba.as_ptr(),
        None => ptr::null(),
    }
}

/// Byte length of RGBA8 framebuffer.
///
/// # Safety
/// `ptr` must be null or a valid pointer returned by `nv_create`.
#[no_mangle]
pub unsafe extern "C" fn nv_pixels_len(ptr: *const WasmFluid) -> usize {
    ptr.as_ref().map_or(0, |wf| wf.rgba.len())
}

/// Pointer to `[steps, max_div, max_speed, max_vort, drag, lift]` f32 telemetry array.
///
/// # Safety
/// `ptr` must be null or a valid pointer returned by `nv_create`.
#[no_mangle]
pub unsafe extern "C" fn nv_telemetry_ptr(ptr: *const WasmFluid) -> *const f32 {
    match ptr.as_ref() {
        Some(wf) => wf.telemetry_buf.as_ptr(),
        None => ptr::null(),
    }
}

/// Free a WASM fluid handle previously allocated with `nv_create`.
///
/// # Safety
/// `ptr` must be null or a valid pointer returned by `nv_create` that has not already been freed.
#[no_mangle]
pub unsafe extern "C" fn nv_destroy(ptr: *mut WasmFluid) {
    if !ptr.is_null() {
        drop(Box::from_raw(ptr));
    }
}
