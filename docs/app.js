/**
 * navier-vortex-rs WebAssembly Bridge & Interactive CFD Wind Tunnel
 */

const GRID_W = 240;
const GRID_H = 120;

const SCENARIOS = [
  { id: 0, title: "🌀 卡门涡街风洞", subtitle: "圆柱绕流周期性交替涡脱落" },
  { id: 1, title: "✈️ NACA 2415 机翼", subtitle: "实时调迎角观察升力与失速" },
  { id: 2, title: "⚡ 开尔文–亥姆霍兹", subtitle: "剪切层猫眼涡卷起不稳定性" },
  { id: 3, title: "💥 双喷流涡环对撞", subtitle: "青红对冲喷嘴与自由湍流" },
  { id: 4, title: "🎨 手绘障碍物风洞", subtitle: "自由绘制挡板/导流罩测试流场" },
];

const cfdCanvas = document.getElementById("cfd-canvas");
const cfdCtx = cfdCanvas.getContext("2d");
const aeroChart = document.getElementById("aero-chart");
const aeroCtx = aeroChart.getContext("2d");

const scenarioBar = document.getElementById("scenario-bar");
const teleDiv = document.getElementById("tele-div");
const teleAero = document.getElementById("tele-aero");
const telePerf = document.getElementById("tele-perf");

const pauseBtn = document.getElementById("pause-btn");
const resetBtn = document.getElementById("reset-btn");
const snapBtn = document.getElementById("snap-btn");

const ctrlAoa = document.getElementById("ctrl-aoa");
const ctrlSpeed = document.getElementById("ctrl-speed");
const ctrlVort = document.getElementById("ctrl-vort");
const ctrlIters = document.getElementById("ctrl-iters");
const ctrlBrush = document.getElementById("ctrl-brush");

const valAoa = document.getElementById("val-aoa");
const valSpeed = document.getElementById("val-speed");
const valVort = document.getElementById("val-vort");
const valIters = document.getElementById("val-iters");
const valBrush = document.getElementById("val-brush");

const toolBtns = {
  stir: document.getElementById("tool-stir"),
  solid: document.getElementById("tool-solid"),
  erase: document.getElementById("tool-erase"),
};

const state = {
  wasm: null,
  wf: 0,
  scenario: 0,
  viz: 0,
  tool: "stir",
  paused: false,
  pointerDown: false,
  pointerButton: 0,
  lastCell: null,
  liftHistory: [],
  dragHistory: [],
};

function syncParams() {
  if (!state.wasm || !state.wf) return;
  const speed = Number(ctrlSpeed.value);
  const vort = Number(ctrlVort.value);
  const aoa = Number(ctrlAoa.value);
  valSpeed.textContent = speed.toFixed(2);
  valVort.textContent = vort.toFixed(2);
  valAoa.textContent = `${aoa}°`;
  valIters.textContent = `${ctrlIters.value} 次`;
  valBrush.textContent = `${ctrlBrush.value} px`;
  state.wasm.nv_set_params(state.wf, speed, vort, 0.0004, aoa);
}

function setTool(tool) {
  state.tool = tool;
  for (const [key, btn] of Object.entries(toolBtns)) {
    btn.classList.toggle("active", key === tool);
  }
}

function selectScenario(id) {
  state.scenario = id;
  state.liftHistory = [];
  state.dragHistory = [];
  document.querySelectorAll(".sc-card").forEach((el) => {
    el.classList.toggle("active", Number(el.dataset.id) === id);
  });
  if (id === 4) setTool("solid");
  if (state.wasm && state.wf) {
    syncParams();
    state.wasm.nv_set_scenario(state.wf, id);
    // Pre-warm 18 steps so flow ribbons appear immediately
    state.wasm.nv_step_and_render(state.wf, 6, Number(ctrlIters.value), state.viz);
    blitFramebuffer();
  }
}

function blitFramebuffer() {
  const ptr = state.wasm.nv_pixels_ptr(state.wf);
  const len = state.wasm.nv_pixels_len(state.wf);
  const bytes = new Uint8ClampedArray(state.wasm.memory.buffer, ptr, len);
  const img = cfdCtx.createImageData(GRID_W, GRID_H);
  img.data.set(bytes);
  cfdCtx.putImageData(img, 0, 0);
}

function drawAeroChart() {
  const w = aeroChart.width;
  const h = aeroChart.height;
  aeroCtx.fillStyle = "#050914";
  aeroCtx.fillRect(0, 0, w, h);

  const mid = h * 0.5;
  aeroCtx.strokeStyle = "rgba(148, 163, 184, 0.22)";
  aeroCtx.beginPath();
  aeroCtx.moveTo(0, mid);
  aeroCtx.lineTo(w, mid);
  aeroCtx.stroke();

  const drawSeries = (arr, color) => {
    if (arr.length < 2) return;
    let peak = 2.0;
    for (const v of arr) peak = Math.max(peak, Math.abs(v));
    aeroCtx.strokeStyle = color;
    aeroCtx.lineWidth = 1.8;
    aeroCtx.beginPath();
    for (let i = 0; i < arr.length; i++) {
      const x = (i / (arr.length - 1)) * w;
      const y = mid - (arr[i] / peak) * (h * 0.42);
      if (i === 0) aeroCtx.moveTo(x, y);
      else aeroCtx.lineTo(x, y);
    }
    aeroCtx.stroke();
  };

  drawSeries(state.dragHistory, "#fb7185");
  drawSeries(state.liftHistory, "#38bdf8");

  aeroCtx.font = "10px Consolas, monospace";
  aeroCtx.fillStyle = "#38bdf8";
  aeroCtx.fillText("— Lift (升力)", 8, 14);
  aeroCtx.fillStyle = "#fb7185";
  aeroCtx.fillText("— Drag (阻力)", 100, 14);
}

function eventToCell(ev) {
  const rect = cfdCanvas.getBoundingClientRect();
  return {
    x: ((ev.clientX - rect.left) / rect.width) * GRID_W,
    y: ((ev.clientY - rect.top) / rect.height) * GRID_H,
  };
}

function handlePointer(ev) {
  if (!state.wasm || !state.wf) return;
  const cur = eventToCell(ev);
  const rad = Number(ctrlBrush.value);
  if (state.pointerButton === 2 || state.tool === "erase") {
    state.wasm.nv_paint_solid(state.wf, cur.x, cur.y, rad, 0);
  } else if (state.tool === "solid") {
    state.wasm.nv_paint_solid(state.wf, cur.x, cur.y, rad, 1);
  } else {
    const dx = state.lastCell ? (cur.x - state.lastCell.x) * 0.65 : 1.0;
    const dy = state.lastCell ? (cur.y - state.lastCell.y) * 0.65 : 0.0;
    const ch = cur.y < GRID_H * 0.5 ? 0 : 1;
    state.wasm.nv_splat_force(state.wf, cur.x, cur.y, dx, dy, rad, ch);
  }
  state.lastCell = cur;
}

cfdCanvas.addEventListener("contextmenu", (ev) => ev.preventDefault());
cfdCanvas.addEventListener("pointerdown", (ev) => {
  cfdCanvas.setPointerCapture(ev.pointerId);
  state.pointerDown = true;
  state.pointerButton = ev.button;
  state.lastCell = eventToCell(ev);
  handlePointer(ev);
});
cfdCanvas.addEventListener("pointermove", (ev) => {
  if (state.pointerDown) handlePointer(ev);
});
cfdCanvas.addEventListener("pointerup", () => {
  state.pointerDown = false;
  state.lastCell = null;
});

for (const s of SCENARIOS) {
  const btn = document.createElement("button");
  btn.type = "button";
  btn.className = "sc-card";
  btn.dataset.id = String(s.id);
  btn.innerHTML = `<strong>${s.title}</strong><span>${s.subtitle}</span>`;
  btn.addEventListener("click", () => selectScenario(s.id));
  scenarioBar.appendChild(btn);
}

document.querySelectorAll("#viz-bar .pill-btn").forEach((btn) => {
  btn.addEventListener("click", () => {
    state.viz = Number(btn.dataset.viz);
    document.querySelectorAll("#viz-bar .pill-btn").forEach((b) => b.classList.toggle("active", b === btn));
    if (state.wasm && state.wf && state.paused) {
      state.wasm.nv_render_only(state.wf, state.viz);
      blitFramebuffer();
    }
  });
});

for (const [k, btn] of Object.entries(toolBtns)) {
  btn.addEventListener("click", () => setTool(k));
}

for (const el of [ctrlAoa, ctrlSpeed, ctrlVort, ctrlIters, ctrlBrush]) {
  el.addEventListener("input", syncParams);
}

pauseBtn.addEventListener("click", () => {
  state.paused = !state.paused;
  pauseBtn.textContent = state.paused ? "▶ 继续" : "⏸ 暂停";
});

resetBtn.addEventListener("click", () => selectScenario(state.scenario));

snapBtn.addEventListener("click", () => {
  const out = document.createElement("canvas");
  out.width = GRID_W * 4;
  out.height = GRID_H * 4;
  const octx = out.getContext("2d");
  octx.imageSmoothingEnabled = true;
  octx.drawImage(cfdCanvas, 0, 0, out.width, out.height);
  const a = document.createElement("a");
  a.download = `navier-vortex-sc${state.scenario}.png`;
  a.href = out.toDataURL("image/png");
  a.click();
});

let frameIdx = 0;
function tick() {
  if (state.wasm && state.wf && !state.paused) {
    const t0 = performance.now();
    state.wasm.nv_step_and_render(state.wf, 2, Number(ctrlIters.value), state.viz);
    const ms = performance.now() - t0;
    blitFramebuffer();

    frameIdx += 1;
    if (frameIdx % 3 === 0) {
      const ptr = state.wasm.nv_telemetry_ptr(state.wf);
      const tele = new Float32Array(state.wasm.memory.buffer, ptr, 6);
      teleDiv.textContent = tele[1].toExponential(2);
      teleAero.textContent = `${tele[5].toFixed(2)} / ${tele[4].toFixed(2)}`;
      telePerf.textContent = `${tele[3].toFixed(2)} · ${ms.toFixed(1)} ms`;
      state.dragHistory.push(tele[4]);
      state.liftHistory.push(tele[5]);
      if (state.liftHistory.length > 140) {
        state.liftHistory.shift();
        state.dragHistory.shift();
      }
      drawAeroChart();
    }
  }
  requestAnimationFrame(tick);
}

async function init() {
  const resp = await fetch("./navier_vortex.wasm");
  if (!resp.ok) throw new Error(`HTTP ${resp.status} loading navier_vortex.wasm`);
  let inst;
  if (WebAssembly.instantiateStreaming) {
    try {
      inst = await WebAssembly.instantiateStreaming(resp.clone(), {});
    } catch {
      inst = await WebAssembly.instantiate(await resp.arrayBuffer(), {});
    }
  } else {
    inst = await WebAssembly.instantiate(await resp.arrayBuffer(), {});
  }
  state.wasm = inst.instance.exports;
  state.wf = state.wasm.nv_create(GRID_W, GRID_H);
  selectScenario(0);
  requestAnimationFrame(tick);
}

init().catch((err) => {
  telePerf.textContent = `WASM Error: ${err.message}`;
});
