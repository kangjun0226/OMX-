'use strict';

const swingPlayer = (() => {
  const canvas = document.getElementById('swing-canvas');
  const context = canvas.getContext('2d');
  const timeline = document.getElementById('swing-time');
  const clock = document.getElementById('swing-clock');
  let plan;
  let view;
  let animation;

  function ballAt(t) {
    const {release_position: position, release_velocity: velocity, gravity} = plan;
    return position.map((p, i) => p + velocity[i] * t - (i === 2 ? gravity * t * t / 2 : 0));
  }

  function line(points, color, width = 2, dashed = false) {
    context.beginPath();
    context.strokeStyle = color;
    context.lineWidth = width;
    context.setLineDash(dashed ? [6, 6] : []);
    points.forEach(([x, y], i) => i ? context.lineTo(x, y) : context.moveTo(x, y));
    context.stroke();
    context.setLineDash([]);
  }

  function dot([x, y], radius, fill) {
    context.fillStyle = fill;
    context.beginPath();
    context.arc(x, y, radius, 0, Math.PI * 2);
    context.fill();
  }

  function draw(t) {
    const frame = plan.frames.findLast((sample) => sample[0] <= t) || plan.frames[0];
    const {project, arc, left, right} = view;
    context.clearRect(0, 0, canvas.width, canvas.height);
    line([project([left, plan.floor], true), project([right, plan.floor], true)], '#8ba4aa');
    line(arc, '#c47725', 2, true);
    dot(project(plan.release_position), 4, '#c47725');

    const arm = frame[1].map((point) => project(point));
    line(arm, '#34647a', 11);
    arm.slice(1, -1).forEach((point) => dot(point, 5, '#17394b'));
    const tip = arm.at(-1);
    const wrist = arm.at(-2);
    const angle = Math.atan2(tip[1] - wrist[1], tip[0] - wrist[0]);
    const fraction = (frame[2] - plan.closed) / (plan.open - plan.closed);
    const opening = 3 + 12 * Math.max(0, Math.min(1, fraction));
    for (const side of [-1, 1]) {
      line([wrist, [
        tip[0] - Math.sin(angle) * opening * side,
        tip[1] + Math.cos(angle) * opening * side,
      ]], '#163d52', 3);
    }
    if (t <= plan.release_at + plan.flight_time) {
      dot(t < plan.release_at ? tip : project(ballAt(t - plan.release_at)), 6, '#e48c32');
    }
    const labels = {READY: '준비', SWING: '스윙', RELEASE: '릴리스',
      FOLLOW_THROUGH: '감속', RESET: '복귀'};
    const planned = plan.phases.findLast(([at]) => at <= t)?.[1];
    const stage = t >= plan.open_at && t < plan.release_at ? '그리퍼 개방 시작' : labels[planned];
    const ballStage = t < plan.release_at ? '' :
      t < plan.release_at + plan.flight_time ? ' · 공 비행' : ' · 예상 착지';
    clock.textContent = `${t.toFixed(2)}초 · ${stage}${ballStage}`;
    timeline.value = t;
  }

  function replay() {
    cancelAnimationFrame(animation);
    const start = performance.now();
    const advance = (now) => {
      const time = Math.min(Number(timeline.max), (now - start) / 1000);
      draw(time);
      if (time < Number(timeline.max)) animation = requestAnimationFrame(advance);
    };
    animation = requestAnimationFrame(advance);
  }

  timeline.oninput = () => {
    cancelAnimationFrame(animation);
    draw(timeline.valueAsNumber);
  };
  document.getElementById('swing-play').onclick = replay;

  return {
    show(data) {
      plan = data;
      const [vx, vy] = plan.release_velocity;
      const horizontal = Math.hypot(vx, vy);
      const axis = horizontal > 0.001 ? [vx / horizontal, vy / horizontal] : [1, 0];
      const side = ([x, y, z]) => [x * axis[0] + y * axis[1], z];
      const arc = Array.from({length: 41}, (_, i) => ballAt(plan.flight_time * i / 40));
      const sidePoints = plan.frames.flatMap((sample) => sample[1].map(side)).concat(arc.map(side));
      const left = Math.min(...sidePoints.map(([x]) => x)) - .06;
      const right = Math.max(...sidePoints.map(([x]) => x)) + .06;
      const bottom = Math.min(plan.floor, ...sidePoints.map(([, z]) => z)) - .04;
      const top = Math.max(...sidePoints.map(([, z]) => z)) + .04;
      const scale = Math.min((canvas.width - 48) / (right - left), (canvas.height - 48) / (top - bottom));
      const xOffset = (canvas.width - (right - left) * scale) / 2;
      const yOffset = (canvas.height - (top - bottom) * scale) / 2;
      const project = (point, projected = false) => {
        const [x, z] = projected ? point : side(point);
        return [xOffset + (x - left) * scale, yOffset + (top - z) * scale];
      };
      view = {left, right, project, arc: arc.map((point) => project(point))};
      document.getElementById('swing-player').hidden = false;
      timeline.max = Math.max(plan.duration, plan.release_at + plan.flight_time);
      document.getElementById('swing-metrics').textContent =
        `개방 명령 ${plan.open_at.toFixed(3)}초 · 예상 이탈 ${plan.release_at.toFixed(3)}초 · 이탈 속도 ${Math.hypot(...plan.release_velocity).toFixed(2)} m/s · 예상 수평 비행 거리 ${(horizontal * plan.flight_time * 100).toFixed(1)} cm`;
      draw(0);
      replay();
    },
  };
})();
