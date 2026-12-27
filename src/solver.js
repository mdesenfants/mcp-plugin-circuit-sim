// ============================================================================
// Pure-JS Iterative Damped Newton-Raphson DC MNA Solver + Relay Hysteresis
// Models: N-MOSFETs (AO3400, 2N7000), 3.3V/5V SPDT relays, flyback diodes
// (1N4148, 1N5819), LEDs, potentiometers, switches, and a 3.3V GPIO rail.
// ============================================================================

export const MOSFET_MODELS = {
  AO3400: { name: "AO3400 (3.3V Logic)", vth: 1.1, k: 10.0, rds_on: 0.05, p_max_mw: 500 },
  "2N7000": { name: "2N7000 (TO-92)", vth: 2.1, k: 0.25, rds_on: 1.8, p_max_mw: 200 },
};

export const DIODE_MODELS = {
  "1N4148": { name: "1N4148 Signal", vf: 0.7, r_on: 5.0, i_max_ma: 200 },
  "1N5819": { name: "1N5819 Schottky", vf: 0.3, r_on: 2.0, i_max_ma: 1000 },
};

export const LED_MODELS = {
  red: { name: "Red LED", vf: 2.0, r_on: 15.0, i_max_ma: 20, i_burn_ma: 25, hex: "#ef4444" },
  green: { name: "Green LED", vf: 2.2, r_on: 15.0, i_max_ma: 20, i_burn_ma: 25, hex: "#22c55e" },
  yellow: { name: "Yellow LED", vf: 2.1, r_on: 15.0, i_max_ma: 20, i_burn_ma: 25, hex: "#eab308" },
  blue: { name: "Blue LED", vf: 3.0, r_on: 15.0, i_max_ma: 20, i_burn_ma: 25, hex: "#3b82f6" },
  white: { name: "White LED", vf: 3.1, r_on: 15.0, i_max_ma: 20, i_burn_ma: 25, hex: "#f8fafc" },
};

export const RELAY_SPECS = {
  "3.3": { rated_v: 3.3, r_coil: 30, pull_in_v: 2.475, drop_out_v: 0.33 },
  "5": { rated_v: 5.0, r_coil: 70, pull_in_v: 3.75, drop_out_v: 0.5 },
};

export function solveLinearSystem(A, b) {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    let maxAbs = Math.abs(M[col][col]);
    for (let r = col + 1; r < n; r++) {
      const v = Math.abs(M[r][col]);
      if (v > maxAbs) { maxAbs = v; pivot = r; }
    }
    if (maxAbs < 1e-15) continue;
    if (pivot !== col) { const tmp = M[col]; M[col] = M[pivot]; M[pivot] = tmp; }
    const diag = M[col][col];
    for (let j = col; j <= n; j++) M[col][j] /= diag;
    for (let r = 0; r < n; r++) {
      if (r === col) continue;
      const f = M[r][col];
      if (Math.abs(f) < 1e-18) continue;
      for (let j = col; j <= n; j++) M[r][j] -= f * M[col][j];
    }
  }
  return M.map((row) => (Number.isFinite(row[n]) ? row[n] : 0));
}

export function solveCircuitMNA(spec) {
  const r2 = (v) => (Number.isFinite(v) ? Number(v.toFixed(2)) : 0);
  const r4 = (v) => (Number.isFinite(v) ? Number(v.toFixed(4)) : 0);
  const rails = spec?.rails || {};
  const vccV = Number.isFinite(Number(rails.vcc_v)) ? Number(rails.vcc_v) : 5.0;
  const gpioHigh = Boolean(rails.gpio_high);
  const gpioV = gpioHigh ? (Number.isFinite(Number(rails.gpio_v)) ? Number(rails.gpio_v) : 3.3) : 0.0;
  const gpioRout = 20.0;
  const comps = Array.isArray(spec?.components) ? spec.components : [];

  const normNode = (x) => String(x || "gnd").trim().toLowerCase();
  const nodeSet = new Set(["gnd", "vcc"]);
  let usesGpio = false;
  for (const c of comps) {
    for (const k of ["a", "b", "w", "anode", "cathode", "g", "d", "s", "coil_p", "coil_n", "com", "nc", "no"]) {
      if (c[k] !== undefined && c[k] !== null && String(c[k]).trim() !== "") {
        const nn = normNode(c[k]);
        nodeSet.add(nn);
        if (nn === "gpio") usesGpio = true;
      }
    }
  }

  const unknowns = [...nodeSet].filter((n) => n !== "gnd").sort();
  const idxMap = new Map(unknowns.map((n, i) => [n, i]));
  const N = unknowns.length;
  const getV = (V, name) => {
    const nn = normNode(name);
    if (nn === "gnd") return 0.0;
    const idx = idxMap.get(nn);
    return idx === undefined ? 0.0 : V[idx];
  };

  const relayStates = new Map();
  for (const c of comps) {
    if (c.type === "relay_spdt") relayStates.set(c.id, Boolean(c.initial_energized));
  }

  let V = new Array(N).fill(0.0);
  if (idxMap.has("vcc")) V[idxMap.get("vcc")] = vccV;
  if (idxMap.has("gpio")) V[idxMap.get("gpio")] = gpioV;

  let totalInnerIters = 0;
  let outerIters = 0;
  let converged = false;

  const R_OFF = 1e7;
  const G_OFF = 1 / R_OFF;
  const R_WIRE = 0.05;

  const stampRes = (G, n1, n2, ohms) => {
    const g = 1 / Math.max(0.005, ohms);
    const i1 = idxMap.get(normNode(n1));
    const i2 = idxMap.get(normNode(n2));
    if (i1 !== undefined) G[i1][i1] += g;
    if (i2 !== undefined) G[i2][i2] += g;
    if (i1 !== undefined && i2 !== undefined) { G[i1][i2] -= g; G[i2][i1] -= g; }
  };

  const stampDiode = (G, I, nA, nK, vf, rOn, Vcur) => {
    const va = getV(Vcur, nA), vk = getV(Vcur, nK);
    const vd = va - vk;
    let gEq = G_OFF, iEq = 0;
    if (vd > vf) { gEq = 1 / rOn; iEq = -vf / rOn + vf * G_OFF; }
    const ia = idxMap.get(normNode(nA));
    const ik = idxMap.get(normNode(nK));
    if (ia !== undefined) { G[ia][ia] += gEq; I[ia] -= iEq; }
    if (ik !== undefined) { G[ik][ik] += gEq; I[ik] += iEq; }
    if (ia !== undefined && ik !== undefined) { G[ia][ik] -= gEq; G[ik][ia] -= gEq; }
  };

  const evalMosfet = (m, vgs, vds) => {
    if (vds < 0) {
      const vd = -vds;
      if (vd > 0.7) { const g = 1 / 2.0; return { id: -(vd - 0.7) * g, gm: 0, gds: g, region: "body_diode" }; }
      return { id: vds * G_OFF, gm: 0, gds: G_OFF, region: "cutoff" };
    }
    if (vgs <= m.vth) return { id: vds * G_OFF, gm: 0, gds: G_OFF, region: "cutoff" };
    const vov = vgs - m.vth;
    const gMax = 1 / m.rds_on;
    let id, gm, gds, region;
    if (vds < vov) {
      id = m.k * (vov * vds - 0.5 * vds * vds);
      gds = Math.max(G_OFF, m.k * (vov - vds));
      gm = m.k * vds;
      region = "triode";
    } else {
      const lam = 0.02;
      id = 0.5 * m.k * vov * vov * (1 + lam * vds);
      gds = Math.max(G_OFF, 0.5 * m.k * vov * vov * lam);
      gm = m.k * vov * (1 + lam * vds);
      region = "saturation";
    }
    if (vds > 1e-6 && id > vds * gMax) { id = vds * gMax; gds = gMax; gm = 0; region = "ohmic_on"; }
    return { id, gm, gds, region };
  };

  for (let outer = 0; outer < 4; outer++) {
    outerIters = outer + 1;
    converged = false;
    for (let iter = 0; iter < 30; iter++) {
      totalInnerIters++;
      const G = Array.from({ length: N }, () => new Array(N).fill(0));
      const I = new Array(N).fill(0);
      for (let i = 0; i < N; i++) G[i][i] += 1e-9;

      if (usesGpio && idxMap.has("gpio")) {
        const gi = idxMap.get("gpio");
        const gGpio = 1 / gpioRout;
        G[gi][gi] += gGpio;
        I[gi] += gpioV * gGpio;
      }

      for (const c of comps) {
        if (c.type === "wire") stampRes(G, c.a, c.b, R_WIRE);
        else if (c.type === "resistor") stampRes(G, c.a, c.b, Number(c.ohms) || 1000);
        else if (c.type === "switch") stampRes(G, c.a, c.b, c.closed ? R_WIRE : R_OFF);
        else if (c.type === "potentiometer") {
          const R = Math.max(1, Number(c.ohms) || 10000);
          const alpha = Math.min(0.999, Math.max(0.001, Number(c.wiper ?? 0.5)));
          stampRes(G, c.a, c.w, R * alpha);
          stampRes(G, c.w, c.b, R * (1 - alpha));
        } else if (c.type === "led") {
          const lm = LED_MODELS[String(c.color || "red").toLowerCase()] || LED_MODELS.red;
          stampDiode(G, I, c.anode, c.cathode, lm.vf, lm.r_on, V);
        } else if (c.type === "diode") {
          const dm = DIODE_MODELS[String(c.model || "1N4148").toUpperCase()] || DIODE_MODELS["1N4148"];
          stampDiode(G, I, c.anode, c.cathode, dm.vf, dm.r_on, V);
        } else if (c.type === "nmos") {
          const m = MOSFET_MODELS[String(c.model || "AO3400").toUpperCase()] || MOSFET_MODELS.AO3400;
          stampRes(G, c.g, c.s, R_OFF);
          stampRes(G, c.d, c.s, R_OFF);
          const vg = getV(V, c.g), vd = getV(V, c.d), vs = getV(V, c.s);
          const vgs = vg - vs, vds = vd - vs;
          const { id, gm, gds } = evalMosfet(m, vgs, vds);
          const iEq = id - gm * vgs - gds * vds;
          const ig = idxMap.get(normNode(c.g));
          const idIdx = idxMap.get(normNode(c.d));
          const isIdx = idxMap.get(normNode(c.s));
          if (idIdx !== undefined) {
            if (ig !== undefined) G[idIdx][ig] += gm;
            G[idIdx][idIdx] += gds;
            if (isIdx !== undefined) G[idIdx][isIdx] -= (gm + gds);
            I[idIdx] -= iEq;
          }
          if (isIdx !== undefined) {
            if (ig !== undefined) G[isIdx][ig] -= gm;
            if (idIdx !== undefined) G[isIdx][idIdx] -= gds;
            G[isIdx][isIdx] += (gm + gds);
            I[isIdx] += iEq;
          }
        } else if (c.type === "relay_spdt") {
          const rKey = Number(c.rated_v) <= 4 ? "3.3" : "5";
          const specR = RELAY_SPECS[rKey];
          stampRes(G, c.coil_p, c.coil_n, Number(c.r_coil) || specR.r_coil);
          const en = Boolean(relayStates.get(c.id));
          stampRes(G, c.com, c.no, en ? R_WIRE : R_OFF);
          stampRes(G, c.com, c.nc, en ? R_OFF : R_WIRE);
        }
      }

      if (idxMap.has("vcc")) {
        const vi = idxMap.get("vcc");
        for (let j = 0; j < N; j++) G[vi][j] = (j === vi ? 1 : 0);
        I[vi] = vccV;
      }

      const Vnext = solveLinearSystem(G, I);
      let maxDiff = 0;
      for (let i = 0; i < N; i++) {
        let diff = Vnext[i] - V[i];
        if (Math.abs(diff) > 0.5) diff = Math.sign(diff) * 0.5;
        V[i] += diff;
        if (Math.abs(diff) > maxDiff) maxDiff = Math.abs(diff);
      }
      if (maxDiff < 1e-6) { converged = true; break; }
    }

    let flipped = false;
    for (const c of comps) {
      if (c.type !== "relay_spdt") continue;
      const rKey = Number(c.rated_v) <= 4 ? "3.3" : "5";
      const specR = RELAY_SPECS[rKey];
      const vCoil = Math.abs(getV(V, c.coil_p) - getV(V, c.coil_n));
      const wasEn = Boolean(relayStates.get(c.id));
      let nextEn = wasEn;
      if (!wasEn && vCoil >= specR.pull_in_v) nextEn = true;
      else if (wasEn && vCoil < specR.drop_out_v) nextEn = false;
      if (nextEn !== wasEn) { relayStates.set(c.id, nextEn); flipped = true; }
    }
    if (!flipped) break;
  }

  const nodeVoltages = { gnd: 0 };
  for (const n of unknowns) nodeVoltages[n] = r4(V[idxMap.get(n)]);

  const warnings = [];
  const compResults = [];

  const dcAdj = new Map();
  const addDcEdge = (u, v) => {
    const a = normNode(u), b = normNode(v);
    if (!dcAdj.has(a)) dcAdj.set(a, new Set());
    if (!dcAdj.has(b)) dcAdj.set(b, new Set());
    dcAdj.get(a).add(b); dcAdj.get(b).add(a);
  };
  for (const c of comps) {
    if (c.type === "wire" || c.type === "resistor") addDcEdge(c.a, c.b);
    else if (c.type === "switch" && c.closed) addDcEdge(c.a, c.b);
    else if (c.type === "potentiometer") { addDcEdge(c.a, c.w); addDcEdge(c.w, c.b); }
    else if (c.type === "diode" || c.type === "led") addDcEdge(c.anode, c.cathode);
    else if (c.type === "relay_spdt") {
      addDcEdge(c.coil_p, c.coil_n);
      if (relayStates.get(c.id)) addDcEdge(c.com, c.no);
      else addDcEdge(c.com, c.nc);
    } else if (c.type === "nmos") addDcEdge(c.d, c.s);
  }
  const dcReachable = new Set(["gnd", "vcc"]);
  if (usesGpio) dcReachable.add("gpio");
  const q = [...dcReachable];
  while (q.length) {
    const cur = q.shift();
    for (const nxt of (dcAdj.get(cur) || [])) {
      if (!dcReachable.has(nxt)) { dcReachable.add(nxt); q.push(nxt); }
    }
  }

  const switchedNodes = new Set();
  for (const c of comps) {
    if (c.type === "nmos") { switchedNodes.add(normNode(c.d)); switchedNodes.add(normNode(c.s)); }
    if (c.type === "switch") { switchedNodes.add(normNode(c.a)); switchedNodes.add(normNode(c.b)); }
  }

  for (const c of comps) {
    if (c.type === "wire" || c.type === "resistor" || c.type === "switch") {
      const va = getV(V, c.a), vb = getV(V, c.b);
      const R = c.type === "wire" ? R_WIRE : (c.type === "switch" ? (c.closed ? R_WIRE : R_OFF) : Math.max(0.005, Number(c.ohms) || 1000));
      const iMa = ((va - vb) / R) * 1000;
      const pMw = Math.abs((va - vb) * iMa);
      const maxMw = Number(c.max_mw) || 250;
      if (c.type === "resistor" && pMw > maxMw) {
        warnings.push({ code: "resistor_overheat", severity: "warning", component: c.id, message: `${c.id} dissipating ${r2(pMw)} mW (exceeds ${maxMw} mW).` });
      }
      compResults.push({ id: c.id, type: c.type, v_drop: r4(va - vb), current_ma: r2(iMa), power_mw: r2(pMw), ...(c.type === "switch" ? { closed: Boolean(c.closed) } : {}) });
    } else if (c.type === "potentiometer") {
      const R = Math.max(1, Number(c.ohms) || 10000);
      const alpha = Math.min(0.999, Math.max(0.001, Number(c.wiper ?? 0.5)));
      const va = getV(V, c.a), vw = getV(V, c.w), vb = getV(V, c.b);
      const iAwMa = ((va - vw) / (R * alpha)) * 1000;
      const iWbMa = ((vw - vb) / (R * (1 - alpha))) * 1000;
      const pMw = Math.abs((va - vw) * iAwMa) + Math.abs((vw - vb) * iWbMa);
      if (pMw > 250) warnings.push({ code: "pot_overheat", severity: "warning", component: c.id, message: `${c.id} dissipating ${r2(pMw)} mW (exceeds 250 mW).` });
      compResults.push({ id: c.id, type: "potentiometer", wiper: r4(alpha), v_wiper: r4(vw), i_aw_ma: r2(iAwMa), i_wb_ma: r2(iWbMa), power_mw: r2(pMw) });
    } else if (c.type === "led") {
      const lm = LED_MODELS[String(c.color || "red").toLowerCase()] || LED_MODELS.red;
      const vd = getV(V, c.anode) - getV(V, c.cathode);
      const iMa = vd > lm.vf ? ((vd - lm.vf) / lm.r_on) * 1000 : (vd * G_OFF) * 1000;
      const pMw = Math.max(0, vd * iMa);
      const status = iMa > lm.i_burn_ma ? "overcurrent" : (iMa >= 1.0 ? "lit" : "off");
      if (iMa > lm.i_burn_ma) warnings.push({ code: "led_overcurrent", severity: "error", component: c.id, message: `${c.id} (${lm.name}) drawing ${r2(iMa)} mA (max ${lm.i_max_ma} mA).` });
      compResults.push({ id: c.id, type: "led", color: c.color || "red", v_drop: r4(vd), current_ma: r2(iMa), power_mw: r2(pMw), status });
    } else if (c.type === "diode") {
      const dm = DIODE_MODELS[String(c.model || "1N4148").toUpperCase()] || DIODE_MODELS["1N4148"];
      const vd = getV(V, c.anode) - getV(V, c.cathode);
      const iMa = vd > dm.vf ? ((vd - dm.vf) / dm.r_on) * 1000 : (vd * G_OFF) * 1000;
      const pMw = Math.max(0, vd * iMa);
      if (iMa > dm.i_max_ma) warnings.push({ code: "diode_overcurrent", severity: "error", component: c.id, message: `${c.id} (${dm.name}) drawing ${r2(iMa)} mA (exceeds ${dm.i_max_ma} mA).` });
      compResults.push({ id: c.id, type: "diode", model: dm.name, v_drop: r4(vd), current_ma: r2(iMa), power_mw: r2(pMw), conducting: iMa > 0.05 });
    } else if (c.type === "nmos") {
      const m = MOSFET_MODELS[String(c.model || "AO3400").toUpperCase()] || MOSFET_MODELS.AO3400;
      const vgs = getV(V, c.g) - getV(V, c.s);
      const vds = getV(V, c.d) - getV(V, c.s);
      const { id, region } = evalMosfet(m, vgs, vds);
      const idMa = id * 1000;
      const pMw = Math.abs(vds * idMa);
      if (!dcReachable.has(normNode(c.g))) warnings.push({ code: "floating_gate", severity: "warning", component: c.id, message: `${c.id} gate (${c.g}) is floating; add a 10k pull-down resistor.` });
      if (pMw > m.p_max_mw) warnings.push({ code: "mosfet_overheat", severity: "error", component: c.id, message: `${c.id} (${c.model || "AO3400"}) dissipating ${r2(pMw)} mW in ${region} (max ${m.p_max_mw} mW).` });
      compResults.push({ id: c.id, type: "nmos", model: c.model || "AO3400", v_gs: r4(vgs), v_ds: r4(vds), id_ma: r2(idMa), power_mw: r2(pMw), region });
    } else if (c.type === "relay_spdt") {
      const rKey = Number(c.rated_v) <= 4 ? "3.3" : "5";
      const specR = RELAY_SPECS[rKey];
      const rCoil = Number(c.r_coil) || specR.r_coil;
      const vCoil = getV(V, c.coil_p) - getV(V, c.coil_n);
      const iCoilMa = (vCoil / rCoil) * 1000;
      const energized = Boolean(relayStates.get(c.id));
      const vCom = getV(V, c.com), vNo = getV(V, c.no), vNc = getV(V, c.nc);
      const iContactMa = energized ? ((vCom - vNo) / R_WIRE) * 1000 : ((vCom - vNc) / R_WIRE) * 1000;

      if (Math.abs(vCoil) > 0.2 * specR.rated_v && Math.abs(vCoil) < specR.pull_in_v) {
        warnings.push({ code: "coil_brownout", severity: "warning", component: c.id, message: `${c.id} coil has ${r2(Math.abs(vCoil))} V (needs >= ${r2(specR.pull_in_v)} V to pull in).` });
      }
      const cp = normNode(c.coil_p), cn = normNode(c.coil_n);
      const coilSwitched = switchedNodes.has(cp) || switchedNodes.has(cn);
      const matchingDiodes = comps.filter((d) =>
        d.type === "diode" &&
        ((normNode(d.anode) === cn && normNode(d.cathode) === cp) ||
         (normNode(d.anode) === cp && normNode(d.cathode) === cn))
      );
      if (matchingDiodes.length === 0 && coilSwitched) {
        warnings.push({ code: "missing_flyback", severity: "warning", component: c.id, message: `${c.id} coil is switched without a reverse-biased flyback diode.` });
      } else {
        for (const d of matchingDiodes) {
          const vd = getV(V, d.anode) - getV(V, d.cathode);
          const dm = DIODE_MODELS[String(d.model || "1N4148").toUpperCase()] || DIODE_MODELS["1N4148"];
          const iD = vd > dm.vf ? ((vd - dm.vf) / dm.r_on) * 1000 : 0;
          if (iD > 5) warnings.push({ code: "reversed_flyback", severity: "error", component: d.id, message: `Flyback diode ${d.id} across ${c.id} is reversed (${r2(iD)} mA).` });
        }
      }
      compResults.push({ id: c.id, type: "relay_spdt", rated_v: specR.rated_v, v_coil: r4(vCoil), coil_ma: r2(iCoilMa), energized, active_contact: energized ? "COM->NO" : "COM->NC", contact_ma: r2(iContactMa) });
    }
  }

  let gpioMa = 0;
  if (usesGpio && idxMap.has("gpio")) {
    gpioMa = ((gpioV - getV(V, "gpio")) / gpioRout) * 1000;
    if (Math.abs(gpioMa) > 40) warnings.push({ code: "gpio_overcurrent", severity: "error", component: "gpio", message: `3.3V GPIO drawing ${r2(Math.abs(gpioMa))} mA (exceeds 40 mA MCU limit).` });
  }

  return {
    converged,
    iterations: { outer_relay: outerIters, inner_newton: totalInnerIters },
    rails: { vcc_v: vccV, gpio_high: gpioHigh, gpio_v: r4(usesGpio ? getV(V, "gpio") : gpioV), gpio_ma: r2(gpioMa) },
    node_voltages: nodeVoltages,
    components: compResults,
    warnings,
    healthy: warnings.length === 0,
  };
}
