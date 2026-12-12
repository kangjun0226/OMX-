'use strict';

const encoderGraph = (() => {
  const names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1'];
  const colors = ['#116b7a', '#a65216', '#5540a2', '#267741', '#ad3158', '#515f72'];
  const visible = names.map(() => true);
  const idleWindow = 20_000;
  const maximumSamples = 5000;
  const topics = {
    '/joint_states': ['sensor_msgs/msg/JointState', 'measured', 40],
    '/arm_controller/controller_state': ['control_msgs/msg/JointTrajectoryControllerState', 'reference', 40],
    '/omx_throw/act_joint_targets': ['trajectory_msgs/msg/JointTrajectory', 'target', 80],
  };
  const root = document.getElementById('encoder-panel');
  const summary = document.getElementById('encoder-state');
  const canvas = document.getElementById('encoder-chart');
  const ctx = canvas.getContext('2d');
  const history = {measured: [], reference: [], target: []};
  let checkpoint = '';
  let subscribedSocket;
  let active = false;
  let frozenAt;
  let sessionStart;
  let pendingStartUntil;
  let redraw;
  let zoom = 1;
  const pan = document.getElementById('encoder-pan');
  const zoomIn = document.getElementById('encoder-zoom-in');
  const zoomOut = document.getElementById('encoder-zoom-out');
  const zoomReset = document.getElementById('encoder-zoom-reset');
  const interval = document.getElementById('encoder-interval');

  function clearHistory() {
    history.measured = [];
    history.reference = [];
    history.target = [];
    frozenAt = undefined;
    sessionStart = undefined;
    pendingStartUntil = undefined;
    zoom = 1;
    pan.value = 1000;
  }

  function startSession() {
    if (active) return;
    clearHistory();
    sessionStart = performance.now();
    active = true;
    render();
  }

  function syncSocket(socket) {
    const desired = checkpoint && socket?.readyState === WebSocket.OPEN ? socket : undefined;
    if (subscribedSocket === desired) return;
    if (subscribedSocket?.readyState === WebSocket.OPEN) {
      for (const topic of Object.keys(topics)) {
        subscribedSocket.send(JSON.stringify({op: 'unsubscribe', id: `encoder-${topic}`, topic}));
      }
    }
    subscribedSocket = desired;
    if (subscribedSocket) {
      for (const [topic, [type, , throttleRate]] of Object.entries(topics)) {
        subscribedSocket.send(JSON.stringify({
          op: 'subscribe', id: `encoder-${topic}`, topic, type, throttle_rate: throttleRate, queue_length: 1,
        }));
      }
    }
  }

  function drawTrace(samples, index, x, y, dash) {
    let previous;
    ctx.beginPath();
    ctx.strokeStyle = colors[index];
    ctx.setLineDash(dash);
    for (const sample of samples) {
      const position = sample.values[index];
      if (position == null) {
        previous = undefined;
        continue;
      }
      if (previous == null || sample.gap) ctx.moveTo(x(sample.at), y(position));
      else ctx.lineTo(x(sample.at), y(position));
      previous = sample.at;
    }
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function render() {
    const now = frozenAt ?? performance.now();
    const fullStart = sessionStart ?? now - idleWindow;
    const fullDuration = Math.max(1, now - fullStart);
    const duration = fullDuration / zoom;
    const start = fullStart + (fullDuration - duration) * Number(pan.value) / 1000;
    const end = start + duration;
    zoomIn.disabled = zoom >= 32;
    zoomOut.disabled = zoom <= 1;
    zoomReset.disabled = pan.disabled = zoom === 1;
    interval.textContent = `표시 ${(duration / 1000).toFixed(1)}초`;
    const plotted = Object.fromEntries(Object.entries(history).map(([kind, samples]) =>
      [kind, samples.filter(({at}) => at >= start && at <= end)]));
    if (sessionStart == null) {
      for (const kind of Object.keys(history)) history[kind] = history[kind].filter(({at}) => at >= fullStart);
    }
    const measured = history.measured.at(-1);
    summary.textContent = frozenAt != null ? `ACT 종료 · 전체 ${(fullDuration / 1000).toFixed(1)}초 고정`
      : !subscribedSocket ? 'ROS 연결 대기 중'
      : !measured || now - measured.at > 1500 ? 'OMX-F 관절값 수신 대기 중 (/joint_states)'
      : active ? `ACT 실행 중 · 시작부터 ${(fullDuration / 1000).toFixed(1)}초 기록` : '실측 각도 · 최근 20초';
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    if (!width || !height || !ctx) return;
    const scale = window.devicePixelRatio || 1;
    if (canvas.width !== Math.round(width * scale) || canvas.height !== Math.round(height * scale)) {
      canvas.width = Math.round(width * scale);
      canvas.height = Math.round(height * scale);
    }
    let low = Infinity;
    let high = -Infinity;
    for (const samples of Object.values(plotted)) {
      for (const {values} of samples) {
        values.forEach((q, i) => {
          if (visible[i] && Number.isFinite(q)) {
            low = Math.min(low, q);
            high = Math.max(high, q);
          }
        });
      }
    }
    if (!Number.isFinite(low)) { low = -1; high = 1; }
    const pad = Math.max(.05, (high - low) * .10);
    const x = (at) => 44 + (at - start) / duration * (width - 55);
    const y = (q) => 12 + (high + pad - q) / (high - low + 2 * pad) * (height - 37);
    ctx.setTransform(scale, 0, 0, scale, 0, 0);
    ctx.clearRect(0, 0, width, height);
    ctx.fillStyle = '#456068';
    ctx.font = '11px system-ui';
    ctx.strokeStyle = '#dbe6e7';
    ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const q = low - pad + i * (high - low + 2 * pad) / 4;
      const row = y(q);
      ctx.beginPath(); ctx.moveTo(43, row); ctx.lineTo(width - 10, row); ctx.stroke();
      ctx.fillText(q.toFixed(2), 2, row + 3);
    }
    for (let i = 0; i <= 4; i++) {
      const elapsed = duration * i / 4;
      const seconds = (start + elapsed - (sessionStart ?? now)) / 1000;
      const tick = x(start + elapsed);
      const label = i === 4 && zoom === 1 ? (frozenAt == null ? '현재' : '종료') : `${Number(seconds.toFixed(1))}초`;
      ctx.fillText(label, tick - (i === 4 ? 25 : 0), height - 5);
    }
    ctx.lineWidth = 1.6;
    for (let i = 0; i < names.length; i++) {
      if (!visible[i]) continue;
      drawTrace(plotted.measured, i, x, y, []);
      drawTrace(plotted.reference, i, x, y, [7, 3, 1, 3]);
      drawTrace(plotted.target, i, x, y, [2, 4]);
    }
  }

  zoomIn.onclick = () => { zoom = Math.min(32, zoom * 2); render(); };
  zoomOut.onclick = () => { zoom = Math.max(1, zoom / 2); render(); };
  zoomReset.onclick = () => { zoom = 1; pan.value = 1000; render(); };
  pan.oninput = render;

  const legend = document.getElementById('encoder-joints');
  names.forEach((name, i) => {
    const button = document.createElement('button');
    button.type = 'button';
    button.textContent = i === 5 ? '그리퍼' : `J${i + 1}`;
    button.style.setProperty('--joint-color', colors[i]);
    button.setAttribute('aria-pressed', 'true');
    button.onclick = () => {
      visible[i] = !visible[i];
      button.setAttribute('aria-pressed', String(visible[i]));
      render();
    };
    legend.append(button);
  });

  return {
    select(path, socket) {
      if (path !== checkpoint) {
        checkpoint = path;
        active = false;
        clearHistory();
      }
      root.hidden = !path;
      syncSocket(socket);
      if (!path) {
        clearInterval(redraw);
        redraw = undefined;
        return;
      }
      if (redraw == null) redraw = setInterval(render, 200);
      render();
    },
    begin() {
      startSession();
      pendingStartUntil = performance.now() + 1200;
    },
    state(status) {
      const running = Boolean(status?.act_running && checkpoint === status.active_policy_path);
      if (running) pendingStartUntil = undefined;
      if (active && !running) {
        if (status && pendingStartUntil != null && performance.now() < pendingStartUntil) return;
        pendingStartUntil = undefined;
        frozenAt = performance.now();
        active = false;
        render();
      } else if (running) {
        startSession();
      }
    },
    ingest(topic, msg) {
      if (!checkpoint || frozenAt != null || !Object.hasOwn(topics, topic)) return;
      const kind = topics[topic][1];
      if (kind === 'target' && !active) return;
      const joints = kind === 'measured' ? msg.name : msg.joint_names;
      const positions = kind === 'measured' ? msg.position
        : kind === 'reference' ? msg.reference?.positions
        : msg.points?.at(-1)?.positions;
      if (!Array.isArray(joints) || !Array.isArray(positions)) return;
      const values = names.map((joint) => {
        const q = positions[joints.indexOf(joint)];
        return Number.isFinite(q) ? q : null;
      });
      if (!values.some(Number.isFinite)) return;
      const at = performance.now();
      const previous = history[kind].at(-1);
      history[kind].push({at, values, gap: previous != null && at - previous.at > 1000});
      if (history[kind].length > maximumSamples) {
        const samples = history[kind];
        history[kind] = samples.filter((sample, index) =>
          index % 2 === 0 || index === samples.length - 1 || sample.gap || samples[index + 1]?.gap);
        if (history[kind].length > maximumSamples) {
          history[kind] = samples.filter((sample, index) => index % 2 === 0 || index === samples.length - 1);
        }
      }
    },
  };
})();
