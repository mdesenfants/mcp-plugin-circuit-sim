// ============================================================================
// mcp-plugin-circuit-sim (v1.1.0)
// Standalone 1-click Cloudflare Worker MCP plugin & interactive DC breadboard
// simulator. Auto-registers with mcp-core when CORE_ROUTER_URL and
// PLUGIN_REGISTER_TOKEN are configured.
// ============================================================================

import { MOSFET_MODELS, DIODE_MODELS, LED_MODELS, RELAY_SPECS, solveLinearSystem, solveCircuitMNA } from "./solver.js";

const BOOT_TIME = new Date().toISOString();
let autoRegisteredThisIsolate = false;

const CIRCUIT_TOOL_DEF = {
  name: "circuit_simulate",
  description: "Simulate a low-voltage DC breadboard circuit using iterative damped Newton-Raphson MNA. Supports N-channel MOSFETs (AO3400, 2N7000), 3.3V/5V SPDT relays with flyback diode checks, potentiometers, LEDs, switches, and a 3.3V GPIO toggle.",
  annotations: { title: "DC Breadboard MNA Simulator", readOnlyHint: true, destructiveHint: false, idempotentHint: true, openWorldHint: false },
  inputSchema: {
    type: "object",
    properties: {
      rails: {
        type: "object",
        properties: {
          vcc_v: { type: "number", default: 5 },
          gpio_high: { type: "boolean", default: false },
          gpio_v: { type: "number", default: 3.3 },
        },
      },
      components: { type: "array", description: "Array of component netlist objects (wire, resistor, switch, potentiometer, led, diode, nmos, relay_spdt)." },
    },
    required: ["components"],
  },
};

const PRESETS = {
  mosfet_relay: {
    name: "3.3V GPIO -> AO3400 -> 5V Relay + Flyback",
    description: "Safe low-side MOSFET relay driver with 10k gate pull-down, 1N5819 Schottky flyback, and LED load on NO.",
    rails: { vcc_v: 5.0, gpio_high: true },
    components: [
      { id: "r_gate", type: "resistor", a: "gpio", b: "n_gate", ohms: 220, colA: 4 },
      { id: "r_pd", type: "resistor", a: "n_gate", b: "gnd", ohms: 10000, colA: 7 },
      { id: "q1", type: "nmos", model: "AO3400", g: "n_gate", d: "n_coil_low", s: "gnd", colG: 9 },
      { id: "k1", type: "relay_spdt", rated_v: 5, coil_p: "vcc", coil_n: "n_coil_low", com: "vcc", nc: "n_nc", no: "n_no", col: 15 },
      { id: "d_fly", type: "diode", model: "1N5819", anode: "n_coil_low", cathode: "vcc", colA: 13 },
      { id: "r_led", type: "resistor", a: "n_no", b: "n_led_a", ohms: 220, colA: 20 },
      { id: "led1", type: "led", color: "green", anode: "n_led_a", cathode: "gnd", colA: 23 },
    ],
  },
  missing_flyback: {
    name: "Missing Flyback Warning Demo",
    description: "Same 5V relay driver without the 1N5819 flyback diode — triggers the inductive kickback diagnostic.",
    rails: { vcc_v: 5.0, gpio_high: true },
    components: [
      { id: "r_gate", type: "resistor", a: "gpio", b: "n_gate", ohms: 220, colA: 4 },
      { id: "r_pd", type: "resistor", a: "n_gate", b: "gnd", ohms: 10000, colA: 7 },
      { id: "q1", type: "nmos", model: "AO3400", g: "n_gate", d: "n_coil_low", s: "gnd", colG: 9 },
      { id: "k1", type: "relay_spdt", rated_v: 5, coil_p: "vcc", coil_n: "n_coil_low", com: "vcc", nc: "n_nc", no: "n_no", col: 15 },
      { id: "r_led", type: "resistor", a: "n_no", b: "n_led_a", ohms: 220, colA: 20 },
      { id: "led1", type: "led", color: "red", anode: "n_led_a", cathode: "gnd", colA: 23 },
    ],
  },
  pot_dimmer: {
    name: "10k Potentiometer -> AO3400 LED Dimmer",
    description: "Sweep the 10k potentiometer wiper to cross the AO3400 1.1V gate threshold and drive a blue LED.",
    rails: { vcc_v: 5.0, gpio_high: false },
    components: [
      { id: "pot1", type: "potentiometer", a: "vcc", w: "n_gate", b: "gnd", ohms: 10000, wiper: 0.45, col: 6 },
      { id: "q1", type: "nmos", model: "AO3400", g: "n_gate", d: "n_drain", s: "gnd", colG: 12 },
      { id: "r1", type: "resistor", a: "vcc", b: "n_led_a", ohms: 150, colA: 18 },
      { id: "led1", type: "led", color: "blue", anode: "n_led_a", cathode: "n_drain", colA: 22 },
    ],
  },
  thermal_trap_2n7000: {
    name: "2N7000 Thermal Trap (3.3V Gate -> 3.3V Relay)",
    description: "Driving a 30-ohm 3.3V relay coil with a 2N7000 (Vth=2.1V) at 3.3V causes partial turn-on and coil brownout.",
    rails: { vcc_v: 3.3, gpio_high: true },
    components: [
      { id: "r_pd", type: "resistor", a: "gpio", b: "gnd", ohms: 10000, colA: 6 },
      { id: "q1", type: "nmos", model: "2N7000", g: "gpio", d: "n_coil_low", s: "gnd", colG: 9 },
      { id: "k1", type: "relay_spdt", rated_v: 3.3, coil_p: "vcc", coil_n: "n_coil_low", com: "vcc", nc: "n_nc", no: "n_no", col: 16 },
      { id: "d_fly", type: "diode", model: "1N4148", anode: "n_coil_low", cathode: "vcc", colA: 14 },
      { id: "r_led", type: "resistor", a: "n_no", b: "n_led_a", ohms: 68, colA: 20 },
      { id: "led1", type: "led", color: "yellow", anode: "n_led_a", cathode: "gnd", colA: 23 },
    ],
  },
};

async function buildManifest(env, baseUrl) {
  const version = env?.PLUGIN_VERSION || "1.1.0";
  const deployedAt = env?.PLUGIN_DEPLOYED_AT || BOOT_TIME;
  const base = {
    plugin_id: "circuit-sim",
    name: "DC Breadboard Simulator",
    version,
    deployed_at: deployedAt,
    min_core_version: "3.0.0",
    http_prefixes: ["/circuit"],
    tool_prefixes: ["circuit_"],
    mcp_endpoint: "/mcp",
    health_endpoint: "/circuit/health",
    tools: [CIRCUIT_TOOL_DEF],
    ...(baseUrl ? { base_url: baseUrl } : {}),
  };
  const canon = JSON.stringify({
    plugin_id: base.plugin_id,
    version: base.version,
    http_prefixes: base.http_prefixes,
    tools: base.tools,
    health_endpoint: base.health_endpoint,
  });
  const buf = await crypto.subtle.digest("SHA-256", new TextEncoder().encode(canon));
  base.schema_hash = "sha256:" + [...new Uint8Array(buf)].map((b) => b.toString(16).padStart(2, "0")).join("");
  return base;
}

function withPluginHeaders(resp, manifest) {
  const h = new Headers(resp.headers);
  h.set("X-Plugin-Id", manifest.plugin_id);
  h.set("X-Plugin-Version", manifest.version);
  h.set("X-Plugin-Deployed-At", manifest.deployed_at);
  h.set("X-Plugin-Schema-Hash", manifest.schema_hash);
  return new Response(resp.body, { status: resp.status, statusText: resp.statusText, headers: h });
}

const jsonResp = (obj, status = 200) => new Response(JSON.stringify(obj, null, 2), {
  status,
  headers: { "Content-Type": "application/json", "Cache-Control": "no-store" },
});

async function registerWithCore(env, selfOrigin) {
  const coreUrl = String(env?.CORE_ROUTER_URL || "").replace(/\/+$/, "");
  const token = String(env?.PLUGIN_REGISTER_TOKEN || "");
  if (!coreUrl || !token || token.startsWith("same-secret-")) {
    return { skipped: true, reason: "CORE_ROUTER_URL or PLUGIN_REGISTER_TOKEN not configured." };
  }
  const manifest = await buildManifest(env, selfOrigin);
  const resp = await fetch(coreUrl + "/registry/register", {
    method: "POST",
    headers: { "Content-Type": "application/json", Authorization: "Bearer " + token },
    body: JSON.stringify({ ...manifest, transport: "https", base_url: selfOrigin }),
  });
  const body = await resp.json().catch(() => ({}));
  return { ok: resp.ok, status: resp.status, core_response: body };
}

function renderSimHtml() {
  const presetsJson = JSON.stringify(PRESETS).replace(/<\//g, "<\\/");
  const solverEmbed = [
    "const MOSFET_MODELS = " + JSON.stringify(MOSFET_MODELS) + ";",
    "const DIODE_MODELS = " + JSON.stringify(DIODE_MODELS) + ";",
    "const LED_MODELS = " + JSON.stringify(LED_MODELS) + ";",
    "const RELAY_SPECS = " + JSON.stringify(RELAY_SPECS) + ";",
    solveLinearSystem.toString(),
    solveCircuitMNA.toString(),
  ].join("\n").replace(/<\//g, "<\\/");

  return `<!doctype html>
<html lang="en"><head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>DC Breadboard Simulator</title>
<style>
  :root{--bg:#0f172a;--panel:#1e293b;--border:#334155;--text:#f8fafc;--muted:#94a3b8;--accent:#38bdf8;--ok:#34d399;--warn:#fbbf24;--err:#f87171;}
  *{box-sizing:border-box;}
  body{margin:0;padding:16px;font-family:system-ui,-apple-system,sans-serif;background:var(--bg);color:var(--text);max-width:1200px;margin-inline:auto;}
  header{display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:10px;margin-bottom:14px;border-bottom:1px solid var(--border);padding-bottom:10px;}
  h1{margin:0;font-size:1.25rem;} .sub{color:var(--muted);font-size:.85rem;}
  .bar{display:flex;flex-wrap:wrap;gap:8px;align-items:center;background:var(--panel);border:1px solid var(--border);border-radius:10px;padding:10px 12px;margin-bottom:12px;}
  select,button,input{background:#0b1220;color:var(--text);border:1px solid var(--border);border-radius:6px;padding:6px 10px;font-size:.85rem;}
  button{cursor:pointer;font-weight:600;} button:hover{border-color:var(--accent);}
  button.on{background:#065f46;border-color:var(--ok);color:#ecfdf5;}
  button.off{background:#1e293b;border-color:var(--border);color:var(--muted);}
  .grid{display:grid;grid-template-columns:1.55fr 1fr;gap:12px;}
  @media(max-width:900px){.grid{grid-template-columns:1fr;}}
  .card{background:var(--panel);border:1px solid var(--border);border-radius:10px;padding:12px;}
  canvas{width:100%;height:auto;display:block;border-radius:8px;background:#f1f5f9;border:1px solid #cbd5e1;}
  h2{margin:0 0 8px;font-size:.98rem;color:var(--accent);}
  table{width:100%;border-collapse:collapse;font-size:.8rem;margin-top:6px;}
  th,td{padding:5px 7px;border-bottom:1px solid var(--border);text-align:left;} th{color:var(--muted);font-weight:600;}
  .badge{display:inline-block;padding:2px 7px;border-radius:99px;font-size:.74rem;font-weight:700;}
  .b-ok{background:#064e3b;color:var(--ok);}.b-warn{background:#78350f;color:var(--warn);}.b-err{background:#7f1d1d;color:var(--err);}
  .diag{padding:7px 9px;border-radius:7px;margin-bottom:6px;font-size:.82rem;border-left:4px solid var(--warn);background:#0b1220;}
  .diag.error{border-left-color:var(--err);}
  .ctrl-row{display:flex;align-items:center;gap:8px;margin:6px 0;font-size:.84rem;flex-wrap:wrap;}
  textarea{width:100%;min-height:145px;background:#0b1220;color:#e2e8f0;border:1px solid var(--border);border-radius:8px;padding:8px;font-family:ui-monospace,monospace;font-size:.76rem;}
</style>
</head><body>
<header>
  <div><h1>Low-Voltage DC Breadboard Simulator</h1><div class="sub">Iterative Newton-Raphson MNA · N-MOSFETs · 3.3V/5V SPDT Relays · Flyback &amp; Thermal Diagnostics</div></div>
  <div id="statusBadge" class="badge b-ok">Converged</div>
</header>
<div class="bar">
  <label>Preset: <select id="presetSel"></select></label>
  <label>VCC Rail: <select id="vccSel"><option value="3.3">3.3V</option><option value="5" selected>5.0V</option><option value="12">12.0V</option></select></label>
  <button id="gpioBtn" class="on">3.3V GPIO: HIGH (3.3V)</button>
  <button id="copyUrlBtn">Copy Share Link</button>
  <span id="presetDesc" class="sub"></span>
</div>
<div class="grid">
  <div>
    <div class="card">
      <h2>Breadboard View</h2>
      <canvas id="board" width="760" height="390"></canvas>
      <div id="liveControls" class="ctrl-row" style="margin-top:10px;"></div>
    </div>
    <div class="card" style="margin-top:12px;">
      <h2>Netlist JSON</h2>
      <textarea id="netlistBox"></textarea>
      <div class="ctrl-row"><button id="applyJsonBtn">Apply Netlist</button><span id="jsonErr" style="color:var(--err);font-size:.8rem;"></span></div>
    </div>
  </div>
  <div>
    <div class="card"><h2>Safety Diagnostics</h2><div id="diagBox"></div></div>
    <div class="card" style="margin-top:12px;"><h2>Component Readouts</h2><table><thead><tr><th>Part</th><th>State / V</th><th>Current</th><th>Power</th></tr></thead><tbody id="compRows"></tbody></table></div>
    <div class="card" style="margin-top:12px;"><h2>Node Voltages</h2><table><thead><tr><th>Node</th><th>Voltage (V)</th></tr></thead><tbody id="nodeRows"></tbody></table></div>
  </div>
</div>
<script>
${solverEmbed}
const PRESETS = ${presetsJson};
let stateSpec = null;
const clone = (o) => JSON.parse(JSON.stringify(o));
const presetSel = document.getElementById("presetSel");
const vccSel = document.getElementById("vccSel");
const gpioBtn = document.getElementById("gpioBtn");
const presetDesc = document.getElementById("presetDesc");
const netlistBox = document.getElementById("netlistBox");
const jsonErr = document.getElementById("jsonErr");
const canvas = document.getElementById("board");
const ctx = canvas.getContext("2d");

for (const [k, p] of Object.entries(PRESETS)) {
  const opt = document.createElement("option");
  opt.value = k; opt.textContent = p.name;
  presetSel.appendChild(opt);
}
function loadPreset(key) {
  const p = PRESETS[key] || PRESETS.mosfet_relay;
  stateSpec = { rails: clone(p.rails), components: clone(p.components) };
  presetDesc.textContent = p.description;
  syncControls(); solveAndRender();
}
function syncControls() {
  vccSel.value = String(stateSpec.rails.vcc_v ?? 5);
  const hi = Boolean(stateSpec.rails.gpio_high);
  gpioBtn.textContent = hi ? "3.3V GPIO: HIGH (3.3V)" : "3.3V GPIO: LOW (0.0V)";
  gpioBtn.className = hi ? "on" : "off";
  netlistBox.value = JSON.stringify(stateSpec, null, 2);
  const box = document.getElementById("liveControls");
  box.innerHTML = "";
  for (const c of stateSpec.components) {
    if (c.type === "potentiometer") {
      const wrap = document.createElement("label");
      wrap.textContent = c.id + " wiper (" + Math.round((c.wiper ?? 0.5) * 100) + "%): ";
      const inp = document.createElement("input");
      inp.type = "range"; inp.min = "1"; inp.max = "99"; inp.value = String(Math.round((c.wiper ?? 0.5) * 100));
      inp.oninput = () => { c.wiper = Number(inp.value) / 100; wrap.firstChild.textContent = c.id + " wiper (" + inp.value + "%): "; netlistBox.value = JSON.stringify(stateSpec, null, 2); solveAndRender(); };
      wrap.appendChild(inp); box.appendChild(wrap);
    } else if (c.type === "nmos") {
      const btn = document.createElement("button");
      btn.textContent = c.id + ": " + (c.model || "AO3400") + " (swap)";
      btn.onclick = () => { c.model = (c.model === "2N7000") ? "AO3400" : "2N7000"; syncControls(); solveAndRender(); };
      box.appendChild(btn);
    } else if (c.type === "switch") {
      const btn = document.createElement("button");
      btn.className = c.closed ? "on" : "off";
      btn.textContent = c.id + ": " + (c.closed ? "CLOSED" : "OPEN");
      btn.onclick = () => { c.closed = !c.closed; syncControls(); solveAndRender(); };
      box.appendChild(btn);
    }
  }
}
function drawBoard(res) {
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.fillStyle = "#f8fafc"; ctx.fillRect(10, 10, 740, 370);
  ctx.strokeStyle = "#cbd5e1"; ctx.lineWidth = 2; ctx.strokeRect(10, 10, 740, 370);
  for (const r of [{ y: 34, c: "#ef4444", l: "+VCC (" + res.rails.vcc_v + "V)" }, { y: 58, c: "#2563eb", l: "GND (0V)" }, { y: 332, c: "#ef4444", l: "+VCC" }, { y: 356, c: "#2563eb", l: "GND" }]) {
    ctx.strokeStyle = r.c; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(30, r.y); ctx.lineTo(730, r.y); ctx.stroke();
    ctx.fillStyle = r.c; ctx.font = "bold 10px monospace"; ctx.fillText(r.l, 34, r.y - 4);
  }
  ctx.fillStyle = "#e2e8f0"; ctx.fillRect(30, 185, 700, 20);
  const colX = (c) => 40 + (c - 1) * 26;
  ctx.fillStyle = "#94a3b8";
  for (let c = 1; c <= 26; c++) {
    for (const y of [92, 112, 132, 152, 172, 220, 240, 260, 280, 300]) { ctx.beginPath(); ctx.arc(colX(c), y, 2.6, 0, Math.PI * 2); ctx.fill(); }
  }
  ctx.fillStyle = res.rails.gpio_high ? "#16a34a" : "#475569";
  ctx.fillRect(24, 198, 92, 22);
  ctx.fillStyle = "#fff"; ctx.font = "bold 10px monospace"; ctx.fillText("GPIO " + res.rails.gpio_v.toFixed(1) + "V", 30, 213);
  const compMap = new Map(res.components.map((x) => [x.id, x]));
  let slotX = 130;
  for (const c of stateSpec.components) {
    const cr = compMap.get(c.id) || {};
    const x = c.col ? colX(c.col) : (c.colG ? colX(c.colG) : (c.colA ? colX(c.colA) : slotX));
    slotX += 70;
    if (c.type === "relay_spdt") {
      ctx.fillStyle = cr.energized ? "#0ea5e9" : "#334155"; ctx.fillRect(x - 10, 145, 96, 98);
      ctx.fillStyle = "#fff"; ctx.font = "bold 10px monospace";
      ctx.fillText(c.id + " " + (cr.energized ? "ON" : "OFF"), x - 2, 166);
      ctx.fillText(cr.active_contact || "COM->NC", x - 2, 184);
      ctx.fillText("Coil " + (cr.coil_ma ?? 0) + "mA", x - 2, 202);
    } else if (c.type === "nmos") {
      ctx.fillStyle = res.warnings.some((w) => w.component === c.id && w.code === "mosfet_overheat") ? "#dc2626" : "#1e293b";
      ctx.fillRect(x - 8, 128, 76, 52); ctx.fillStyle = "#fff"; ctx.font = "bold 10px monospace";
      ctx.fillText(c.id + " " + (c.model || "AO3400"), x - 4, 144);
      ctx.fillText("Id=" + (cr.id_ma ?? 0) + "mA", x - 4, 164);
    } else if (c.type === "potentiometer") {
      ctx.fillStyle = "#1d4ed8"; ctx.fillRect(x - 8, 118, 68, 56); ctx.fillStyle = "#fff"; ctx.font = "bold 10px monospace";
      ctx.fillText(c.id + " " + Math.round((c.wiper ?? 0.5)*100) + "%", x - 4, 142);
      ctx.fillText("Vw=" + (cr.v_wiper ?? 0).toFixed(2) + "V", x - 4, 160);
    } else if (c.type === "led") {
      const lm = LED_MODELS[String(c.color || "red").toLowerCase()] || LED_MODELS.red;
      ctx.beginPath(); ctx.arc(x + 12, 260, 15, 0, Math.PI * 2);
      ctx.fillStyle = (cr.status === "lit" || cr.status === "overcurrent") ? lm.hex : "#64748b"; ctx.fill();
      ctx.fillStyle = "#0f172a"; ctx.font = "bold 10px monospace"; ctx.fillText(c.id + " " + (cr.current_ma ?? 0) + "mA", x - 14, 290);
    } else if (c.type === "diode") {
      ctx.fillStyle = "#0f172a"; ctx.fillRect(x - 10, 96, 54, 24); ctx.fillStyle = "#e2e8f0"; ctx.fillRect(x + 34, 96, 6, 24);
      ctx.fillStyle = "#fff"; ctx.font = "bold 9px monospace"; ctx.fillText(c.id, x - 6, 112);
    } else if (c.type === "resistor") {
      ctx.fillStyle = "#d97706"; ctx.fillRect(x - 8, 96, 56, 20); ctx.fillStyle = "#fff"; ctx.font = "bold 9px monospace";
      ctx.fillText(c.id, x - 4, 109);
    }
  }
}
function solveAndRender() {
  const res = solveCircuitMNA(stateSpec);
  drawBoard(res);
  const badge = document.getElementById("statusBadge");
  if (!res.converged) { badge.textContent = "Did Not Converge"; badge.className = "badge b-err"; }
  else if (res.warnings.some((w) => w.severity === "error")) { badge.textContent = "Circuit Error"; badge.className = "badge b-err"; }
  else if (res.warnings.length) { badge.textContent = res.warnings.length + " Warning(s)"; badge.className = "badge b-warn"; }
  else { badge.textContent = "Healthy · " + res.iterations.inner_newton + " iters"; badge.className = "badge b-ok"; }
  document.getElementById("diagBox").innerHTML = res.warnings.length
    ? res.warnings.map((w) => '<div class="diag ' + w.severity + '"><strong>' + w.code + '</strong>: ' + w.message + '</div>').join("")
    : '<div class="badge b-ok">All safety checks passed.</div>';
  document.getElementById("compRows").innerHTML = res.components.map((c) => {
    let info = c.type, curr = (c.current_ma ?? c.id_ma ?? c.coil_ma ?? c.i_aw_ma ?? 0) + " mA", pwr = (c.power_mw ?? 0) + " mW";
    if (c.type === "relay_spdt") info = (c.energized ? "ON " : "OFF ") + c.active_contact;
    else if (c.type === "nmos") info = c.model + " · " + c.region;
    else if (c.type === "led") info = c.color + " · " + c.status;
    return "<tr><td><code>" + c.id + "</code></td><td>" + info + "</td><td>" + curr + "</td><td>" + pwr + "</td></tr>";
  }).join("");
  document.getElementById("nodeRows").innerHTML = Object.entries(res.node_voltages).map(([k, v]) => "<tr><td><code>" + k + "</code></td><td>" + Number(v).toFixed(3) + " V</td></tr>").join("");
}
presetSel.onchange = () => loadPreset(presetSel.value);
vccSel.onchange = () => { stateSpec.rails.vcc_v = Number(vccSel.value); netlistBox.value = JSON.stringify(stateSpec, null, 2); solveAndRender(); };
gpioBtn.onclick = () => { stateSpec.rails.gpio_high = !stateSpec.rails.gpio_high; syncControls(); solveAndRender(); };
document.getElementById("applyJsonBtn").onclick = () => { try { stateSpec = JSON.parse(netlistBox.value); jsonErr.textContent = ""; syncControls(); solveAndRender(); } catch (e) { jsonErr.textContent = e.message; } };
document.getElementById("copyUrlBtn").onclick = async () => {
  const b64 = btoa(unescape(encodeURIComponent(JSON.stringify(stateSpec)))).replace(/\\+/g,"-").replace(/\\//g,"_").replace(/=+$/,"");
  history.replaceState(null, "", "#spec=" + b64);
  try { await navigator.clipboard.writeText(location.href); } catch {}
};
if (location.hash.startsWith("#spec=")) {
  try { stateSpec = JSON.parse(decodeURIComponent(escape(atob(location.hash.slice(6).replace(/-/g,"+").replace(/_/g,"/"))))); syncControls(); solveAndRender(); }
  catch { loadPreset("mosfet_relay"); }
} else loadPreset("mosfet_relay");
</script></body></html>`;
}

export default {
  async fetch(request, env, ctx) {
    const url = new URL(request.url);
    const { pathname } = url;
    const publicOrigin = request.headers.get("X-Forwarded-Origin") || url.origin;
    const manifest = await buildManifest(env, url.origin);

    if (!autoRegisteredThisIsolate && env?.CORE_ROUTER_URL && env?.PLUGIN_REGISTER_TOKEN) {
      autoRegisteredThisIsolate = true;
      if (ctx?.waitUntil) ctx.waitUntil(registerWithCore(env, url.origin).catch(() => {}));
    }

    if (pathname === "/.well-known/mcp-plugin.json" || pathname === "/circuit/.well-known/mcp-plugin.json") {
      return withPluginHeaders(jsonResp({ ...manifest, sim_url: publicOrigin + "/circuit/sim" }), manifest);
    }

    if (pathname === "/register" && request.method === "POST") {
      const res = await registerWithCore(env, url.origin);
      return withPluginHeaders(jsonResp(res, res.ok === false ? 502 : 200), manifest);
    }

    if (pathname === "/health" || pathname === "/circuit/health") {
      return withPluginHeaders(jsonResp({
        status: "ok",
        plugin: { id: manifest.plugin_id, version: manifest.version, deployed_at: manifest.deployed_at, schema_hash: manifest.schema_hash },
        models: { mosfets: Object.keys(MOSFET_MODELS), diodes: Object.keys(DIODE_MODELS), leds: Object.keys(LED_MODELS), relays_v: Object.keys(RELAY_SPECS) },
        presets: Object.keys(PRESETS),
        sim_url: publicOrigin + "/circuit/sim",
      }), manifest);
    }

    if (pathname === "/circuit/sim" || pathname === "/circuit/sim/" || pathname === "/circuit" || pathname === "/circuit/" || pathname === "/") {
      return withPluginHeaders(new Response(renderSimHtml(), {
        headers: { "Content-Type": "text/html; charset=utf-8", "Cache-Control": "no-store" },
      }), manifest);
    }

    if (pathname === "/circuit/simulate" && request.method === "POST") {
      try {
        const body = await request.json();
        const result = solveCircuitMNA(body);
        const bytes = new TextEncoder().encode(JSON.stringify({ rails: body?.rails || {}, components: body?.components || [] }));
        let bin = "";
        for (const b of bytes) bin += String.fromCharCode(b);
        const b64 = btoa(bin).replace(/\+/g, "-").replace(/\//g, "_").replace(/=+$/, "");
        return withPluginHeaders(jsonResp({ ...result, sim_url: publicOrigin + "/circuit/sim#spec=" + b64 }), manifest);
      } catch (err) {
        return withPluginHeaders(jsonResp({ error: err.message }, 400), manifest);
      }
    }

    if (pathname === "/mcp" && request.method === "POST") {
      let rpc;
      try { rpc = await request.json(); } catch { return jsonResp({ jsonrpc: "2.0", id: null, error: { code: -32700, message: "Invalid JSON" } }); }
      const { id, method, params } = rpc;
      if (method === "ping") return withPluginHeaders(jsonResp({ jsonrpc: "2.0", id, result: {} }), manifest);
      if (method === "initialize") {
        return withPluginHeaders(jsonResp({
          jsonrpc: "2.0",
          id,
          result: { protocolVersion: params?.protocolVersion || "2025-03-26", capabilities: { tools: {} }, serverInfo: { name: manifest.plugin_id, version: manifest.version } },
        }), manifest);
      }
      if (method === "tools/list") return withPluginHeaders(jsonResp({ jsonrpc: "2.0", id, result: { tools: [CIRCUIT_TOOL_DEF] } }), manifest);
      if (method === "tools/call" && params?.name === "circuit_simulate") {
        try {
          const args = params?.arguments || {};
          const result = solveCircuitMNA(args);
          const bytes = new TextEncoder().encode(JSON.stringify({ rails: args?.rails || {}, components: args?.components || [] }));
          let bin = "";
          for (const b of bytes) bin += String.fromCharCode(b);
          const b64 = btoa(bin).replace(/\+/g, "-").replace(/\//g, "_").replace(/=+$/, "");
          return withPluginHeaders(jsonResp({
            jsonrpc: "2.0",
            id,
            result: { content: [{ type: "text", text: JSON.stringify({ ...result, sim_url: publicOrigin + "/circuit/sim#spec=" + b64 }, null, 2) }] },
          }), manifest);
        } catch (err) {
          return withPluginHeaders(jsonResp({ jsonrpc: "2.0", id, result: { isError: true, content: [{ type: "text", text: err.message }] } }), manifest);
        }
      }
      return withPluginHeaders(jsonResp({ jsonrpc: "2.0", id, error: { code: -32601, message: "Unsupported method or tool" } }), manifest);
    }

    return withPluginHeaders(new Response("Not Found", { status: 404 }), manifest);
  },
};
