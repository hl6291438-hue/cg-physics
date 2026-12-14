/**
 * UI Controller, Live Telemetry Chart & Web Serial Hardware Link
 * for the Automated Aircraft CG Balancing System Display.
 */
(function () {
  "use strict";

  const sim = new window.CGPhysics.AircraftCGSimulator();
  const history = [];
  const MAX_HISTORY = 300; // ~30 seconds at 10 Hz sampling
  let sampleAccum = 0;
  let pipeAnimOffset = 0;

  // Optional Web Serial hardware bridge
  let serialPort = null;
  let serialReader = null;
  let hardwareConnected = false;
  let hwTelemetry = null;

  // DOM Elements
  const el = {
    btn2Tank: document.getElementById("btn-mode-2tank"),
    btn4Tank: document.getElementById("btn-mode-4tank"),
    btnSerial: document.getElementById("btn-serial"),
    btnReset: document.getElementById("btn-reset"),
    ctrlPid: document.getElementById("ctrl-pid"),
    ctrlBangBang: document.getElementById("ctrl-bangbang"),
    ctrlManual: document.getElementById("ctrl-manual"),
    chkConserve: document.getElementById("chk-conserve"),

    statusBadge: document.getElementById("status-badge"),
    envelopeBadge: document.getElementById("envelope-badge"),

    beamGroup: document.getElementById("beam-group"),
    tankFwdFill: document.getElementById("tank-fwd-fill"),
    tankAftFill: document.getElementById("tank-aft-fill"),
    tankFwdLabel: document.getElementById("tank-fwd-label"),
    tankAftLabel: document.getElementById("tank-aft-label"),
    pipeFlowLine: document.getElementById("pipe-flow-line"),
    pumpArrowText: document.getElementById("pump-arrow-text"),
    payloadMarker: document.getElementById("payload-marker"),
    payloadMarkerText: document.getElementById("payload-marker-text"),
    cgMarker: document.getElementById("cg-marker"),

    topdownWrapper: document.getElementById("topdown-wrapper"),
    rollChambers: document.getElementById("roll-chambers"),
    rollReadout: document.getElementById("roll-readout"),
    topFwdLabel: document.getElementById("top-fwd-label"),
    topAftLabel: document.getElementById("top-aft-label"),
    topPortLabel: document.getElementById("top-port-label"),
    topStbdLabel: document.getElementById("top-stbd-label"),
    cg2dDot: document.getElementById("cg-2d-dot"),

    kpiPitch: document.getElementById("kpi-pitch"),
    kpiCg: document.getElementById("kpi-cg"),
    kpiFlow: document.getElementById("kpi-flow"),
    kpiTotalFluid: document.getElementById("kpi-total-fluid"),

    sliderFwd: document.getElementById("slider-fwd"),
    sliderAft: document.getElementById("slider-aft"),
    sliderPort: document.getElementById("slider-port"),
    sliderStbd: document.getElementById("slider-stbd"),
    valFwd: document.getElementById("val-fwd"),
    valAft: document.getElementById("val-aft"),
    valPort: document.getElementById("val-port"),
    valStbd: document.getElementById("val-stbd"),

    sliderPayloadMass: document.getElementById("slider-payload-mass"),
    sliderPayloadPos: document.getElementById("slider-payload-pos"),
    valPayloadMass: document.getElementById("val-payload-mass"),
    valPayloadPos: document.getElementById("val-payload-pos"),

    tuneTarget: document.getElementById("tune-target"),
    tuneKp: document.getElementById("tune-kp"),
    tuneKi: document.getElementById("tune-ki"),
    tuneKd: document.getElementById("tune-kd"),
    tuneFlow: document.getElementById("tune-flow"),
    tuneDeadband: document.getElementById("tune-deadband"),

    canvas: document.getElementById("telemetry-canvas")
  };

  const ctx = el.canvas.getContext("2d");

  function setAxesMode(axes) {
    sim.axes = axes;
    el.btn2Tank.classList.toggle("active", axes === 1);
    el.btn4Tank.classList.toggle("active", axes === 2);
    el.topdownWrapper.classList.toggle("hidden", axes === 1);
    el.rollChambers.classList.toggle("hidden", axes === 1);
  }

  function setControlMode(mode) {
    sim.mode = mode;
    sim.pitchCtrl.reset();
    sim.rollCtrl.reset();
    el.ctrlPid.classList.toggle("active", mode === "PID");
    el.ctrlBangBang.classList.toggle("active", mode === "BANGBANG");
    el.ctrlManual.classList.toggle("active", mode === "MANUAL");
    if (hardwareConnected) {
      sendSerialCommand("MODE " + mode);
    }
  }

  // Bind UI controls
  el.btn2Tank.addEventListener("click", () => setAxesMode(1));
  el.btn4Tank.addEventListener("click", () => setAxesMode(2));

  el.ctrlPid.addEventListener("click", () => setControlMode("PID"));
  el.ctrlBangBang.addEventListener("click", () => setControlMode("BANGBANG"));
  el.ctrlManual.addEventListener("click", () => setControlMode("MANUAL"));

  el.btnReset.addEventListener("click", () => {
    const keepAxes = sim.axes;
    const keepMode = sim.mode;
    sim.reset();
    sim.axes = keepAxes;
    sim.mode = keepMode;
    history.length = 0;
    syncTuningToInputs();
    if (hardwareConnected) {
      sendSerialCommand("SET_VOL 150 150");
      sendSerialCommand("TARGET 0");
    }
  });

  // Tank sliders
  [
    ["fwd", el.sliderFwd],
    ["aft", el.sliderAft],
    ["port", el.sliderPort],
    ["stbd", el.sliderStbd]
  ].forEach(([tank, slider]) => {
    slider.addEventListener("input", () => {
      sim.setChamberVolume(tank, parseFloat(slider.value), el.chkConserve.checked);
      if (hardwareConnected && (tank === "fwd" || tank === "aft")) {
        sendSerialCommand(`SET_VOL ${sim.vol.fwd.toFixed(1)} ${sim.vol.aft.toFixed(1)}`);
      }
    });
  });

  // +/- 25 mL buttons
  document.querySelectorAll(".btn-mini[data-tank]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const tank = btn.dataset.tank;
      const delta = parseFloat(btn.dataset.delta);
      sim.setChamberVolume(tank, sim.vol[tank] + delta, el.chkConserve.checked);
      if (hardwareConnected && (tank === "fwd" || tank === "aft")) {
        sendSerialCommand(`SET_VOL ${sim.vol.fwd.toFixed(1)} ${sim.vol.aft.toFixed(1)}`);
      }
    });
  });

  // Payload controls
  el.sliderPayloadMass.addEventListener("input", () => {
    sim.payloadMassG = parseFloat(el.sliderPayloadMass.value);
  });
  el.sliderPayloadPos.addEventListener("input", () => {
    sim.payloadPosCm = parseFloat(el.sliderPayloadPos.value);
  });

  // Presets
  document.getElementById("preset-nose-heavy").addEventListener("click", () => {
    sim.vol.fwd = 240;
    sim.vol.aft = 60;
    sim.payloadMassG = 0;
  });
  document.getElementById("preset-tail-heavy").addEventListener("click", () => {
    sim.vol.fwd = 60;
    sim.vol.aft = 240;
    sim.payloadMassG = 0;
  });
  document.getElementById("preset-cargo").addEventListener("click", () => {
    sim.vol.fwd = 150;
    sim.vol.aft = 150;
    sim.payloadMassG = 75;
    sim.payloadPosCm = -20;
  });
  document.getElementById("preset-wing").addEventListener("click", () => {
    setAxesMode(2);
    sim.vol.fwd = 210;
    sim.vol.aft = 90;
    sim.vol.port = 230;
    sim.vol.stbd = 70;
    sim.payloadMassG = 0;
  });

  // PID Tuning Inputs
  function applyTuningFromInputs() {
    sim.targetPitchDeg = parseFloat(el.tuneTarget.value) || 0;
    const kp = parseFloat(el.tuneKp.value) || 0;
    const ki = parseFloat(el.tuneKi.value) || 0;
    const kd = parseFloat(el.tuneKd.value) || 0;
    const db = parseFloat(el.tuneDeadband.value) || 0.4;
    const flow = parseFloat(el.tuneFlow.value) || 4.0;

    sim.pitchCtrl.kp = kp;
    sim.pitchCtrl.ki = ki;
    sim.pitchCtrl.kd = kd;
    sim.pitchCtrl.deadbandDeg = db;
    sim.rollCtrl.kp = kp;
    sim.rollCtrl.ki = ki;
    sim.rollCtrl.kd = kd;
    sim.rollCtrl.deadbandDeg = db;
    sim.maxFlowMlS = flow;

    if (hardwareConnected) {
      sendSerialCommand(`TARGET ${sim.targetPitchDeg.toFixed(2)}`);
      sendSerialCommand(`TUNE ${kp.toFixed(3)} ${ki.toFixed(3)} ${kd.toFixed(3)}`);
    }
  }

  function syncTuningToInputs() {
    el.tuneTarget.value = sim.targetPitchDeg;
    el.tuneKp.value = sim.pitchCtrl.kp;
    el.tuneKi.value = sim.pitchCtrl.ki;
    el.tuneKd.value = sim.pitchCtrl.kd;
    el.tuneFlow.value = sim.maxFlowMlS;
    el.tuneDeadband.value = sim.pitchCtrl.deadbandDeg;
  }

  [el.tuneTarget, el.tuneKp, el.tuneKi, el.tuneKd, el.tuneFlow, el.tuneDeadband].forEach((inp) => {
    inp.addEventListener("change", applyTuningFromInputs);
  });

  // ==========================================================================
  // WEB SERIAL LINK (Connect Physical ESP32/Arduino)
  // ==========================================================================
  async function sendSerialCommand(cmd) {
    if (!serialPort || !serialPort.writable) return;
    const writer = serialPort.writable.getWriter();
    try {
      const data = new TextEncoder().encode(cmd + "\n");
      await writer.write(data);
    } finally {
      writer.releaseLock();
    }
  }

  el.btnSerial.addEventListener("click", async () => {
    if (hardwareConnected) {
      try {
        if (serialReader) await serialReader.cancel();
        if (serialPort) await serialPort.close();
      } catch (_) {}
      hardwareConnected = false;
      hwTelemetry = null;
      el.btnSerial.textContent = "Connect Hardware";
      return;
    }

    if (!("serial" in navigator)) {
      alert("Web Serial requires Chrome or Edge over localhost or HTTPS.");
      return;
    }

    try {
      serialPort = await navigator.serial.requestPort();
      await serialPort.open({ baudRate: 115200 });
      hardwareConnected = true;
      el.btnSerial.textContent = "Disconnect Hardware";

      const decoder = new TextDecoderStream();
      serialPort.readable.pipeTo(decoder.writable);
      serialReader = decoder.readable.getReader();

      let buffer = "";
      while (hardwareConnected) {
        const { value, done } = await serialReader.read();
        if (done) break;
        buffer += value;
        const lines = buffer.split("\n");
        buffer = lines.pop();
        for (const line of lines) {
          const trimmed = line.trim();
          if (trimmed.startsWith("{")) {
            try {
              hwTelemetry = JSON.parse(trimmed);
            } catch (_) {}
          }
        }
      }
    } catch (err) {
      hardwareConnected = false;
      hwTelemetry = null;
      el.btnSerial.textContent = "Connect Hardware";
      console.warn("Serial connection closed:", err);
    }
  });

  // ==========================================================================
  // RENDERING
  // ==========================================================================
  function updateTankRect(rectEl, volMl) {
    const pct = Math.max(0, Math.min(1, volMl / 300));
    const maxH = 68;
    const h = pct * maxH;
    rectEl.setAttribute("y", (2 + (maxH - h)).toFixed(1));
    rectEl.setAttribute("height", h.toFixed(1));
  }

  function renderUI(dt) {
    const useHw = hardwareConnected && hwTelemetry !== null;
    const pitchDeg = useHw ? hwTelemetry.pitch_deg : sim.pitchDeg;
    const rollDeg = useHw ? hwTelemetry.roll_deg : sim.rollDeg;
    const volFwd = useHw ? hwTelemetry.vol_fwd : sim.vol.fwd;
    const volAft = useHw ? hwTelemetry.vol_aft : sim.vol.aft;
    const volPort = useHw ? hwTelemetry.vol_port : sim.vol.port;
    const volStbd = useHw ? hwTelemetry.vol_stbd : sim.vol.stbd;
    const flowPitch = useHw ? hwTelemetry.flow_pitch : sim.flowPitchMlS;

    const cg = sim.getCGMetrics();
    const cgCm = useHw ? hwTelemetry.cg_cm : cg.cgPitchCm;
    const macPct = useHw ? hwTelemetry.mac_pct : cg.macPct;
    const safeMAC = useHw ? hwTelemetry.safe_cg === 1 : cg.safeMAC;

    // 1. Rotate fuselage SVG (positive pitchDeg = Nose up = clockwise SVG rotation? Wait: Nose is on LEFT!)
    // On screen, Nose is LEFT (-x) and Tail is RIGHT (+x).
    // Nose-UP means LEFT side moves UP (-y), RIGHT side moves DOWN (+y) -> CLOCKWISE rotation (+angle in SVG)!
    el.beamGroup.setAttribute("transform", `translate(410, 180) rotate(${pitchDeg.toFixed(2)})`);

    updateTankRect(el.tankFwdFill, volFwd);
    updateTankRect(el.tankAftFill, volAft);
    el.tankFwdLabel.textContent = `${Math.round(volFwd)} mL`;
    el.tankAftLabel.textContent = `${Math.round(volAft)} mL`;

    // Pump animation
    if (Math.abs(flowPitch) > 0.08) {
      pipeAnimOffset = (pipeAnimOffset + Math.sign(flowPitch) * dt * 45) % 18;
      el.pipeFlowLine.setAttribute("opacity", "0.95");
      el.pipeFlowLine.setAttribute("stroke-dashoffset", pipeAnimOffset.toFixed(1));
      el.pumpArrowText.textContent = flowPitch > 0 ? "◀" : "▶";
      el.pumpArrowText.setAttribute("fill", "#38bdf8");
    } else {
      el.pipeFlowLine.setAttribute("opacity", "0.2");
      el.pumpArrowText.textContent = "•";
      el.pumpArrowText.setAttribute("fill", "#64748b");
    }

    // Payload marker
    if (sim.payloadMassG > 0 && !useHw) {
      el.payloadMarker.setAttribute("visibility", "visible");
      const px = (sim.payloadPosCm / 22) * 190;
      el.payloadMarker.setAttribute("transform", `translate(${px.toFixed(1)}, -28)`);
      el.payloadMarkerText.textContent = `${Math.round(sim.payloadMassG)}g`;
    } else {
      el.payloadMarker.setAttribute("visibility", "hidden");
    }

    // CG dot position along beam
    const cgPx = Math.max(-180, Math.min(180, (cgCm / 22) * 190));
    el.cgMarker.setAttribute("transform", `translate(${cgPx.toFixed(1)}, 0)`);
    el.cgMarker.querySelector("circle").setAttribute("fill", safeMAC ? "#22c55e" : "#ef4444");

    // 4-tank top-down view
    if (sim.axes === 2) {
      el.topFwdLabel.textContent = Math.round(volFwd);
      el.topAftLabel.textContent = Math.round(volAft);
      el.topPortLabel.textContent = Math.round(volPort);
      el.topStbdLabel.textContent = Math.round(volStbd);
      el.rollReadout.textContent = `Roll: ${rollDeg.toFixed(1)}°`;
      const x2d = 160 + Math.max(-90, Math.min(90, (cgCm / 22) * 90));
      const y2d = 110 + Math.max(-70, Math.min(70, (cg.cgRollCm / 16) * 70));
      el.cg2dDot.setAttribute("cx", x2d.toFixed(1));
      el.cg2dDot.setAttribute("cy", y2d.toFixed(1));
      el.cg2dDot.setAttribute("fill", safeMAC && Math.abs(rollDeg) < 1.5 ? "#22c55e" : "#f59e0b");
    }

    // Status pills
    const err = Math.abs(pitchDeg - sim.targetPitchDeg);
    if (err <= 0.7 && Math.abs(flowPitch) < 0.15) {
      el.statusBadge.textContent = useHw ? "HW BALANCED" : "BALANCED";
      el.statusBadge.className = "pill pill-green";
    } else if (sim.mode === "MANUAL") {
      el.statusBadge.textContent = "UNBALANCED (MANUAL)";
      el.statusBadge.className = "pill pill-red";
    } else {
      el.statusBadge.textContent = `BALANCING (${sim.mode})`;
      el.statusBadge.className = "pill pill-amber";
    }

    el.envelopeBadge.textContent = `CG: ${macPct.toFixed(1)}% MAC (${safeMAC ? "SAFE" : "OUT OF LIMIT"})`;
    el.envelopeBadge.className = `pill ${safeMAC ? "pill-blue" : "pill-red"}`;

    // KPIs
    el.kpiPitch.textContent = `${pitchDeg >= 0 ? "+" : ""}${pitchDeg.toFixed(2)}°`;
    el.kpiCg.textContent = `${cgCm >= 0 ? "+" : ""}${cgCm.toFixed(2)} cm`;
    el.kpiFlow.textContent = `${flowPitch >= 0 ? "+" : ""}${flowPitch.toFixed(2)} mL/s`;
    el.kpiTotalFluid.textContent = `${Math.round(volFwd + volAft + (sim.axes === 2 ? volPort + volStbd : 0))} mL`;

    // Sync sliders & labels cleanly without fighting active drag
    if (document.activeElement !== el.sliderFwd) el.sliderFwd.value = Math.round(volFwd);
    if (document.activeElement !== el.sliderAft) el.sliderAft.value = Math.round(volAft);
    if (document.activeElement !== el.sliderPort) el.sliderPort.value = Math.round(volPort);
    if (document.activeElement !== el.sliderStbd) el.sliderStbd.value = Math.round(volStbd);

    el.valFwd.textContent = `${Math.round(volFwd)} mL`;
    el.valAft.textContent = `${Math.round(volAft)} mL`;
    el.valPort.textContent = `${Math.round(volPort)} mL`;
    el.valStbd.textContent = `${Math.round(volStbd)} mL`;
    el.valPayloadMass.textContent = `${Math.round(sim.payloadMassG)} g`;
    el.valPayloadPos.textContent = `${sim.payloadPosCm} cm`;
    el.sliderPayloadMass.value = sim.payloadMassG;
    el.sliderPayloadPos.value = sim.payloadPosCm;

    drawChart(pitchDeg, flowPitch);
  }

  function drawChart(latestPitch, latestFlow) {
    const w = el.canvas.width;
    const h = el.canvas.height;
    ctx.clearRect(0, 0, w, h);

    // Grid lines
    ctx.strokeStyle = "#1e293b";
    ctx.lineWidth = 1;
    const midY = h / 2;
    [-10, -5, 0, 5, 10].forEach((deg) => {
      const y = midY - (deg / 18) * (h * 0.44);
      ctx.beginPath();
      ctx.moveTo(32, y);
      ctx.lineTo(w - 8, y);
      ctx.stroke();
      ctx.fillStyle = "#64748b";
      ctx.font = "10px sans-serif";
      ctx.fillText(`${deg}°`, 4, y + 3);
    });

    // Target line
    const targetY = midY - (sim.targetPitchDeg / 18) * (h * 0.44);
    ctx.strokeStyle = "rgba(34, 197, 94, 0.55)";
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(32, targetY);
    ctx.lineTo(w - 8, targetY);
    ctx.stroke();
    ctx.setLineDash([]);

    if (history.length < 2) return;

    const plotW = w - 42;
    const stepX = plotW / (MAX_HISTORY - 1);

    // Pump flow curve (amber)
    ctx.strokeStyle = "#f59e0b";
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    history.forEach((pt, idx) => {
      const x = 32 + idx * stepX;
      const y = midY - (pt.flow / Math.max(1, sim.maxFlowMlS)) * (h * 0.35);
      if (idx === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();

    // Pitch angle curve (cyan)
    ctx.strokeStyle = "#38bdf8";
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    history.forEach((pt, idx) => {
      const x = 32 + idx * stepX;
      const y = midY - (pt.pitch / 18) * (h * 0.44);
      if (idx === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
  }

  // Main animation loop (60 fps with fixed physics substeps)
  let lastTime = performance.now();
  function tick(now) {
    const frameDt = Math.min(0.05, (now - lastTime) / 1000);
    lastTime = now;

    if (!hardwareConnected) {
      const subSteps = 4;
      const subDt = frameDt / subSteps;
      for (let i = 0; i < subSteps; i++) {
        sim.step(subDt);
      }
    }

    sampleAccum += frameDt;
    if (sampleAccum >= 0.1) {
      sampleAccum = 0;
      const p = hardwareConnected && hwTelemetry ? hwTelemetry.pitch_deg : sim.pitchDeg;
      const f = hardwareConnected && hwTelemetry ? hwTelemetry.flow_pitch : sim.flowPitchMlS;
      history.push({ pitch: p, flow: f });
      if (history.length > MAX_HISTORY) history.shift();
    }

    renderUI(frameDt);
    requestAnimationFrame(tick);
  }

  syncTuningToInputs();
  requestAnimationFrame(tick);
})();
