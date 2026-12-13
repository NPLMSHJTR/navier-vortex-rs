# navier-vortex-rs

**Zero-Dependency Pure-Rust 2D Incompressible Navier–Stokes CFD Wind Tunnel** — featuring Kármán Vortex Streets, Analytical **NACA 2415 Airfoil Lift & Stall**, Kelvin–Helmholtz Shear Instability, Vorticity Confinement, and SOR Divergence-Free Pressure Projection, compiled to **WebAssembly** and **3-OS Native CLI Binaries**.

[![CI](https://github.com/NPLMSHJTR/navier-vortex-rs/actions/workflows/ci.yml/badge.svg)](https://github.com/NPLMSHJTR/navier-vortex-rs/actions/workflows/ci.yml)
[![Pages](https://github.com/NPLMSHJTR/navier-vortex-rs/actions/workflows/pages.yml/badge.svg)](https://nplmshjtr.github.io/navier-vortex-rs/)

**Live Interactive CFD Wind Tunnel (Rust WASM):** https://nplmshjtr.github.io/navier-vortex-rs/

## Computational Fluid Dynamics Core

- **Helmholtz–Hodge Divergence-Free Projection**: Solves the discrete pressure Poisson equation $\nabla^2 p = -\nabla\cdot\vec{u}$ via Successive Over-Relaxation (`ω = 1.65`) with automatic Neumann boundary conditions ($\partial p / \partial n = 0$) on arbitrary solid obstacle shapes.
- **Vorticity Confinement**: Computes curl $\omega = \nabla \times \vec{u}$ and injects restoring rotational force $\varepsilon (\vec{N} \times \vec{\omega})\Delta t$ to preserve razor-sharp shedding vortices.
- **Real-Time Aerodynamics**: Integrates surface pressure $\oint p\vec{n}\,dS$ around the NACA 2415 airfoil (interactive Angle of Attack `-25°..+32°`) to stream live **Lift** and **Drag** telemetry.
- **5 Scientific Visualizers in Rust WASM**: Dual-Dye Smoke, Vorticity Curl $\omega$, Pressure Field $p$, Speed Magnitude $|\vec{u}|$, and Optical Schlieren Gradient, plus interactive obstacle drawing and PNG export.

## Native CLI Usage

```bash
cargo build --release --bin navier-vortex
./target/release/navier-vortex --scenario airfoil --aoa 14 --viz vorticity --steps 300 --output airfoil.png
./target/release/navier-vortex --scenario karman --viz dye --output karman.png
./target/release/navier-vortex --smoke-test
```

## License

MIT — see [LICENSE](LICENSE).
