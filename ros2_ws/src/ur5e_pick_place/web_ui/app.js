(() => {
  const PIPELINE_STEPS = [
    'HOME',
    'DETECTION',
    'VALIDATE_DETECTION',
    'TRANSFORM_CAMERA_TO_BASE',
    'CHECK_REACHABILITY',
    'MOVE_TO_PRE_GRASP',
    'MOVE_TO_GRASP',
    'CLOSE_GRIPPER',
    'VERIFY_GRIP',
    'LIFT_OBJECT',
    'MOVE_TO_PLACE',
    'OPEN_GRIPPER',
    'VERIFY_RELEASE',
    'RETREAT',
    'RETURN_HOME',
    'COMPLETED',
  ];

  const $ = (id) => document.getElementById(id);

  function setPill(el, cls, text) {
    el.className = `pill ${cls}`;
    el.textContent = text;
  }

  function setBit(elId, on, errStyle = false) {
    const el = $(elId);
    el.classList.remove('on', 'on-err');
    if (on) {
      el.classList.add(errStyle ? 'on-err' : 'on');
    }
    el.querySelector('.bit-val').textContent = on ? '1' : '0';
  }

  function baseToSvg(x, y) {
    // base_link origin (0,0) at SVG (55, 140), scale 260 px / m
    return {
      cx: 55 + x * 260,
      cy: 140 - y * 260,
    };
  }

  function renderPipeline(state) {
    const container = $('pipeline-steps');
    const curIdx = PIPELINE_STEPS.indexOf(state);
    container.innerHTML = '';
    PIPELINE_STEPS.forEach((step, idx) => {
      const chip = document.createElement('span');
      chip.className = 'step-chip';
      if (state === 'COMPLETED') {
        chip.classList.add('done');
      } else if (curIdx >= 0) {
        if (idx < curIdx) chip.classList.add('done');
        else if (idx === curIdx) chip.classList.add('active');
      }
      chip.textContent = step.replace('MOVE_TO_', '').replace('TRANSFORM_CAMERA_TO_BASE', 'TF2');
      container.appendChild(chip);
    });

    if (state === 'RETRY_GRASP' || state === 'ABORTED' || state === 'ERROR') {
      const chip = document.createElement('span');
      chip.className = `step-chip ${state === 'RETRY_GRASP' ? 'warn' : 'err'}`;
      chip.textContent = state;
      container.appendChild(chip);
    }
  }

  function renderWorkcell(snap) {
    const place = snap.place_pose || { x: 0.35, y: -0.35 };
    const pPt = baseToSvg(place.x, place.y);
    $('svg-place-rect').setAttribute('x', (pPt.cx - 21).toFixed(1));
    $('svg-place-rect').setAttribute('y', (pPt.cy - 21).toFixed(1));
    $('svg-place-label').setAttribute('x', pPt.cx.toFixed(1));
    $('svg-place-label').setAttribute('y', (pPt.cy + 3).toFixed(1));

    const detGroup = $('svg-detections');
    detGroup.innerHTML = '';
    const dets = (snap.vision && snap.vision.detections) || [];
    dets.forEach((d) => {
      if (!d.base_pose || !d.base_pose.position) return;
      const pos = d.base_pose.position;
      const pt = baseToSvg(pos.x, pos.y);
      const color = d.valid
        ? '#22c55e'
        : d.validity_status === 'LOW_CONFIDENCE'
        ? '#f59e0b'
        : '#ef4444';
      const circle = document.createElementNS('http://www.w3.org/2000/svg', 'circle');
      circle.setAttribute('cx', pt.cx.toFixed(1));
      circle.setAttribute('cy', pt.cy.toFixed(1));
      circle.setAttribute('r', '6');
      circle.setAttribute('fill', color);
      circle.setAttribute('stroke', '#ffffff');
      circle.setAttribute('stroke-width', '1');
      detGroup.appendChild(circle);

      const lbl = document.createElementNS('http://www.w3.org/2000/svg', 'text');
      lbl.setAttribute('x', (pt.cx + 9).toFixed(1));
      lbl.setAttribute('y', (pt.cy + 3).toFixed(1));
      lbl.setAttribute('fill', '#cbd5e1');
      lbl.setAttribute('font-size', '9');
      lbl.textContent = d.object_id;
      detGroup.appendChild(lbl);
    });

    if (snap.tcp_pose) {
      const tcpPt = baseToSvg(snap.tcp_pose.x, snap.tcp_pose.y);
      $('svg-tcp').style.display = 'inline';
      $('tcp-arm-line').setAttribute('x2', tcpPt.cx.toFixed(1));
      $('tcp-arm-line').setAttribute('y2', tcpPt.cy.toFixed(1));
      $('tcp-dot').setAttribute('cx', tcpPt.cx.toFixed(1));
      $('tcp-dot').setAttribute('cy', tcpPt.cy.toFixed(1));
      $('tcp-readout').textContent = `TCP: (${snap.tcp_pose.x.toFixed(3)}, ${snap.tcp_pose.y.toFixed(3)}, ${snap.tcp_pose.z.toFixed(3)})`;
    }
  }

  function renderJoints(joints) {
    const list = $('joints-list');
    list.innerHTML = '';
    Object.entries(joints || {}).forEach(([name, rad]) => {
      const row = document.createElement('div');
      row.className = 'joint-row';
      const pct = Math.max(0, Math.min(100, ((rad + Math.PI) / (2 * Math.PI)) * 100));
      const deg = ((rad * 180) / Math.PI).toFixed(1);
      row.innerHTML = `
        <span class="mono">${name.replace('_joint', '')}</span>
        <div class="joint-bar-bg"><div class="joint-bar-fill" style="width:${pct.toFixed(1)}%"></div></div>
        <span class="mono">${rad.toFixed(2)} (${deg}&deg;)</span>
      `;
      list.appendChild(row);
    });
  }

  function renderVisionTable(vision) {
    const dets = (vision && vision.detections) || [];
    $('vision-summary').textContent = `${dets.length} dets | ${vision.scenario || 'all'} (>=${Number(vision.confidence_threshold || 0.7).toFixed(2)})`;
    const tbody = $('vision-tbody');
    if (!dets.length) {
      tbody.innerHTML = '<tr><td colspan="4" class="muted">Waiting for detections...</td></tr>';
      return;
    }
    tbody.innerHTML = '';
    dets.forEach((d) => {
      const tr = document.createElement('tr');
      const p = d.base_pose && d.base_pose.position;
      const pStr = p ? `${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${p.z.toFixed(2)}` : 'N/A';
      const stCls = d.valid ? 'ev-ok' : d.validity_status === 'LOW_CONFIDENCE' ? 'ev-warn' : 'ev-err';
      tr.innerHTML = `
        <td class="mono">${d.object_id}</td>
        <td>${Number(d.confidence).toFixed(2)}</td>
        <td class="${stCls}">${d.validity_status}</td>
        <td class="mono">${pStr}</td>
      `;
      tbody.appendChild(tr);
    });
  }

  function renderEvents(events) {
    const log = $('event-log');
    log.innerHTML = '';
    (events || []).forEach((ev) => {
      const div = document.createElement('div');
      div.className = 'ev-line';
      const cls = ev.level === 'ok' ? 'ev-ok' : ev.level === 'warn' ? 'ev-warn' : ev.level === 'error' ? 'ev-err' : '';
      div.innerHTML = `<span class="ev-time">${ev.time}</span><span class="ev-src">[${ev.source}]</span><span class="${cls}">${ev.message}</span>`;
      log.appendChild(div);
    });
  }

  function render(snap) {
    const g = snap.gripper || {};
    const pp = snap.pick_place || {};
    const pdo = snap.process_data_out || {};

    $('srv-time').textContent = snap.server_time || '--:--:--';
    setPill($('pill-mqtt'), g.mqtt_connected ? 'pill-ok' : 'pill-err', g.mqtt_connected ? 'MQTT UP' : 'MQTT DOWN');
    setPill(
      $('pill-iodd'),
      g.iodd_source === 'vendor_iodd' ? 'pill-ok' : g.iodd_loaded ? 'pill-warn' : 'pill-err',
      `IODD: ${(g.iodd_source || 'none').toUpperCase()}`
    );

    const ppCls = pp.state === 'COMPLETED' ? 'pill-ok'
      : pp.state === 'ABORTED' || pp.state === 'ERROR' ? 'pill-err'
      : pp.state === 'RETRY_GRASP' ? 'pill-warn' : 'pill-info';
    setPill($('pill-pp'), ppCls, pp.state || 'HOME');
    $('pp-object').textContent = pp.object_id || '--';
    $('pp-attempt').textContent = String(pp.grasp_attempt ?? 0);
    $('pp-reason').textContent = `[${pp.previous_state} -> ${pp.state}] ${pp.reason || ''}`;
    renderPipeline(pp.state || 'HOME');

    const gCls = g.state === 'GRIP_VERIFIED' ? 'pill-ok'
      : g.state === 'ERROR' || g.state === 'DISCONNECTED' ? 'pill-err'
      : g.state === 'CLOSED' || g.state === 'CLOSING' || g.state === 'OPENING' ? 'pill-warn' : 'pill-info';
    setPill($('grip-state-badge'), gCls, g.state || 'DISCONNECTED');

    $('kpi-cycles').textContent = String(g.cycle_counter ?? 0);
    $('kpi-force').textContent = String(g.gripping_force ?? '--');

    setBit('bit-closed', Boolean(g.gripper_closed));
    setBit('bit-gripped', Boolean(g.part_gripped));
    setBit('bit-fault', Boolean(g.fault), true);
    setBit('bit-opencmd', Boolean(pdo.open_cmd));
    setBit('bit-closecmd', Boolean(pdo.close_cmd));
    setBit('bit-mqtt', Boolean(g.mqtt_connected));

    $('pd-out-hex').textContent = pdo.process_data_out_hex ? `0x${pdo.process_data_out_hex}` : '--';
    $('pd-out-bits').textContent = String(pdo.process_data_out_bits || 0);
    $('grip-mode').textContent = g.mode || '--';
    $('grip-source').textContent = g.iodd_source || '--';

    $('btn-part-on').style.opacity = snap.sim_part_present ? '1' : '0.45';
    $('btn-part-off').style.opacity = snap.sim_part_present ? '0.45' : '1';

    renderWorkcell(snap);
    renderJoints(snap.joints);
    renderVisionTable(snap.vision);
    renderEvents(snap.events);
  }

  async function postJson(url, body) {
    try {
      const resp = await fetch(url, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body || {}),
      });
      const data = await resp.json();
      return data;
    } catch (err) {
      return { ok: false, error: String(err) };
    }
  }

  // Bind UI Actions
  $('btn-start-cycle').onclick = () => postJson('/api/pick_place/trigger', {});
  $('btn-estop').onclick = () => postJson('/api/pick_place/emergency_stop', {});
  $('btn-grip-open').onclick = () => postJson('/api/gripper/command', { command: 'OPEN' });
  $('btn-grip-close').onclick = () => postJson('/api/gripper/command', { command: 'CLOSE' });
  $('btn-grip-reset').onclick = () => postJson('/api/gripper/command', { command: 'RESET' });
  $('btn-grip-conflict').onclick = () => postJson('/api/gripper/command', { command: 'CLOSE', open_cmd: true, close_cmd: true });
  $('btn-part-on').onclick = () => postJson('/api/gripper/sim_part', { present: true });
  $('btn-part-off').onclick = () => postJson('/api/gripper/sim_part', { present: false });

  $('btn-write-force').onclick = async () => {
    const val = parseInt($('input-force').value, 10);
    const res = await postJson('/api/gripper/param/write', { index: 64, subindex: 0, value: val });
    $('param-toast').textContent = `${res.ok ? 'OK' : 'REJECTED'}: ${res.reason || res.error || JSON.stringify(res)}`;
  };
  $('btn-read-force').onclick = async () => {
    const res = await postJson('/api/gripper/param/read', { index: 64, subindex: 0 });
    $('param-toast').textContent = `Read 64.0 -> val=${res.value} (${res.reason || res.error})`;
  };
  $('btn-write-cycle-ro').onclick = async () => {
    const res = await postJson('/api/gripper/param/write', { index: 65, subindex: 0, value: 999 });
    $('param-toast').textContent = `${res.ok ? 'OK' : 'REJECTED'}: ${res.reason || res.error || JSON.stringify(res)}`;
  };

  $('btn-apply-vision').onclick = async () => {
    const res = await postJson('/api/vision/config', {
      scenario: $('sel-scenario').value,
      confidence_threshold: parseFloat($('input-conf').value),
    });
    $('param-toast').textContent = `Vision config: ${res.ok ? 'OK' : res.reason || res.error}`;
  };

  $('btn-apply-pp').onclick = async () => {
    const res = await postJson('/api/pick_place/config', {
      x: parseFloat($('input-place-x').value),
      y: parseFloat($('input-place-y').value),
      z: parseFloat($('input-place-z').value),
      max_grasp_retries: parseInt($('input-retries').value, 10),
    });
    $('param-toast').textContent = `Cell config: ${res.ok ? 'OK' : res.reason || res.error}`;
  };

  // Connect live SSE stream with initial snapshot fallback
  fetch('/api/state').then((r) => r.json()).then(render).catch(() => {});
  const evtSrc = new EventSource('/api/events');
  evtSrc.onopen = () => setPill($('pill-sse'), 'pill-ok', 'SSE LIVE');
  evtSrc.onerror = () => setPill($('pill-sse'), 'pill-warn', 'SSE RECONNECTING');
  evtSrc.onmessage = (ev) => {
    try { render(JSON.parse(ev.data)); } catch (_) {}
  };
})();
