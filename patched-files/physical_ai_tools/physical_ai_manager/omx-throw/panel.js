'use strict';

const element = (id) => document.getElementById(id);
const pending = new Map();
const form = element('settings');
const cameraPreviews = [...document.querySelectorAll('[data-camera]')].map((img) => ({
  img, status: img.nextElementSibling, retry: undefined,
}));
let socket;
let sequence = 0;
let lastStatus;
let editing = false;
let autoRequestError;
let motionPending = false;
let acceptedMotionMessage;
let actCommandPending = false;
let actRequestError;
const modelSelect = element('act-model');

function notice(text, failed = false) {
  element('notice').textContent = text;
  element('notice').classList.toggle('error', failed);
}

function connect() {
  const scheme = location.protocol === 'https:' ? 'wss:' : 'ws:';
  socket = new WebSocket(`${scheme}//${location.host}/omx-rosbridge`);
  socket.onopen = () => {
    element('connection').textContent = 'ROS 연결됨';
    refresh();
    loadActModels();
    encoderGraph.select(modelSelect.value, socket);
    cameraPreviews.forEach(connectCamera);
  };
  socket.onclose = () => {
    element('connection').textContent = '연결 끊김 · 재시도 중';
    for (const request of pending.values()) request.reject(Error('ROS connection closed.'));
    pending.clear();
    lastStatus = undefined;
    encoderGraph.state(undefined);
    encoderGraph.select(modelSelect.value);
    cameraPreviews.forEach(disconnectCamera);
    updateButtons();
    setTimeout(connect, 1500);
  };
  socket.onmessage = ({data}) => {
    let response;
    try { response = JSON.parse(data); } catch { return; }
    if (response.op === 'publish') {
      encoderGraph.ingest(response.topic, response.msg);
      return;
    }
    const request = pending.get(response.id);
    if (!request || !['service_response', 'status'].includes(response.op)) return;
    pending.delete(response.id);
    if (response.result === false || response.level === 'error') {
      request.reject(Error(response.msg || response.values?.message || 'ROS service failed.'));
    } else {
      request.resolve(response.values);
    }
  };
}

function disconnectCamera({img, status, retry}) {
  clearTimeout(retry);
  img.onload = img.onerror = null;
  img.removeAttribute('src');
  img.hidden = true;
  status.textContent = '영상 대기 중';
}

function connectCamera(camera) {
  disconnectCamera(camera);
  if (socket?.readyState !== WebSocket.OPEN) return;
  const {img, status} = camera;
  img.onload = () => {
    clearTimeout(camera.retry);
    img.hidden = false;
  };
  img.onerror = () => {
    img.hidden = true;
    if (socket?.readyState !== WebSocket.OPEN) return;
    status.textContent = '영상 재연결 중';
    clearTimeout(camera.retry);
    camera.retry = setTimeout(() => connectCamera(camera), 3000);
  };
  camera.retry = setTimeout(() => connectCamera(camera), 12000);
  img.src = `/omx-video/${img.dataset.camera}?t=${Date.now()}`;
}

element('camera-reconnect').onclick = () => cameraPreviews.forEach(connectCamera);

function service(name, type, args = {}) {
  if (!socket || socket.readyState !== WebSocket.OPEN) return Promise.reject(Error('ROS 연결 대기 중'));
  const id = `omx-throw-${++sequence}`;
  return new Promise((resolve, reject) => {
    pending.set(id, {resolve, reject});
    socket.send(JSON.stringify({op: 'call_service', id, service: `/omx_throw/${name}`, type, args}));
    setTimeout(() => {
      if (pending.delete(id)) reject(Error('ROS service timed out.'));
    }, 3500);
  });
}

function trigger(name) {
  return service(name, 'std_srvs/srv/Trigger').then((value) => {
    if (!value?.success) throw Error(value?.message || 'Command failed.');
    return value.message;
  });
}

const motionPoses = {
  ready: ['ready'], act_home: [], swing_end: ['swing'], swing_test: ['ready', 'swing'], open: [], close: [],
  measure_delay: [], reset: [], throw: ['ready', 'swing', 'reset'],
};
const poseLabels = {ready: '준비 자세', swing: '스윙 끝 자세', reset: '초기 자세'};

function motionBlockReason(status, command) {
  if (!status) return 'ROS 연결 대기 중';
  if (status.leader_mode) return '리더 교시를 마친 뒤 추론 전용 OMX 모드로 전환하세요.';
  if (status.owner !== 'direct') return '위의 ACT에서 제어권 가져오기를 누르세요.';
  if (status.busy || motionPending) return '현재 동작이 끝나면 테스트할 수 있습니다.';
  if (!status.joint_state_ready) return 'OMX-F 관절값 수신 대기 중';
  if (!status.geometry_ready) return 'OMX-F 로봇 모델 수신 대기 중';
  const missing = motionPoses[command].filter((name) => !status.poses[name]);
  if (missing.length) return `${missing.map((name) => poseLabels[name]).join('·')}를 먼저 저장하세요.`;
  if (command === 'measure_delay' && status.dry_run) return '개방 지연은 실물 테스트에서 측정할 수 있습니다.';
  if (command === 'throw' && !status.dry_run && !status.release_enabled) return '실물 릴리스가 비활성화되어 있습니다.';
  return '';
}

function handoffThrowBlockReason(status) {
  if (!status) return 'ROS 연결 대기 중';
  if (!status.hardware_enabled || !status.release_enabled) return '실물 릴리스 활성화가 필요합니다.';
  if (status.auto_armed || status.auto_handoff) return '수동 제어로 바꾼 뒤 사용하세요.';
  if (status.busy || motionPending || actCommandPending) return '현재 명령이 처리 중입니다.';
  if (!status.act_running || status.owner !== 'act' || status.leader_mode) return 'ACT 집기 추론 중 사용할 수 있습니다.';
  if (status.act_policy_started === false) return 'ACT가 첫 동작을 시작할 때까지 기다리세요.';
  if (!status.joint_state_ready || !status.geometry_ready) return 'OMX-F 관절값과 로봇 모델을 확인하세요.';
  if (motionPoses.throw.some((name) => !status.poses[name])) return '준비·스윙 끝·초기 자세를 저장하세요.';
  if (editing) return '변경한 설정을 저장하세요.';
  return '';
}

let galleryVersion;
function renderGraspGallery(photos, editable) {
  const gallery = element('grasp-gallery');
  const version = JSON.stringify(photos);
  if (galleryVersion !== version) {
    galleryVersion = version;
    gallery.replaceChildren();
    for (const photo of photos) {
      const card = document.createElement('div');
      const img = document.createElement('img');
      img.src = 'data:image/png;base64,' + photo.png;
      img.alt = '파지 기준 ' + photo.slot;
      const caption = document.createElement('small');
      caption.textContent = '#' + photo.slot + ' · ' + photo.angle.toFixed(3) + ' rad';
      const remove = document.createElement('button');
      remove.type = 'button';
      remove.textContent = '삭제';
      remove.setAttribute('aria-label', '파지 사진 ' + photo.slot + '번 삭제');
      remove.onclick = async () => {
        if (!window.confirm('파지 사진 ' + photo.slot + '번을 삭제할까요?')) return;
        const result = element('grasp-reference-result');
        try {
          result.textContent = await trigger('delete_held_' + photo.slot);
          result.classList.remove('error');
        } catch (error) {
          result.textContent = error.message;
          result.classList.add('error');
        }
        refresh();
      };
      card.append(img, caption, remove);
      gallery.append(card);
    }
  }
  for (const button of gallery.querySelectorAll('button')) button.disabled = !editable;
}

function updateButtons() {
  const status = lastStatus;
  const busy = status?.busy;
  for (const button of document.querySelectorAll('[data-command]')) {
    const command = button.dataset.command;
    if (command === 'claim_and_throw') {
      const reason = handoffThrowBlockReason(status);
      button.disabled = Boolean(reason);
      button.title = reason;
      continue;
    }
    if (Object.hasOwn(motionPoses, command)) {
      const reason = motionBlockReason(status, command);
      button.disabled = Boolean(reason);
      button.title = reason;
      continue;
    }
    button.disabled = !status || (command === 'take_control' && (status.leader_mode || status.owner === 'direct')) ||
      (command === 'give_back' && status.owner !== 'direct') ||
      ((command.startsWith('save_') || command.startsWith('capture_')) &&
        (!status.pose_save_unlocked || !status.joint_state_ready || status.act_running || status.auto_armed)) ||
      ((busy || motionPending) && command !== 'stop');
  }
  const autoEngaged = Boolean(status?.auto_armed || status?.auto_handoff || status?.auto_recovery || status?.auto_executing);
  const autoSelected = Boolean(status?.auto_selected || autoEngaged);
  const references = status?.grasp_references || [];
  element('throw-manual').setAttribute('aria-pressed', String(!autoSelected));
  element('throw-manual').disabled = !autoSelected || Boolean(status?.auto_executing);
  element('throw-auto').setAttribute('aria-pressed', String(autoSelected));
  const autoBlock = !status ? 'ROS 연결 대기 중' :
    !status.hardware_enabled || !status.release_enabled ? '실물 릴리스 활성화가 필요합니다.' :
    status.leader_mode ? '추론 전용 OMX 모드로 전환하세요.' :
    status.owner !== 'act' ? 'ACT에 제어권을 반환하세요.' :
    motionPoses.throw.some((name) => !status.poses[name]) ? '준비·스윙 끝·초기 자세를 저장하세요.' :
    busy ? '현재 동작이 끝날 때까지 기다리세요.' : editing ? '변경한 설정을 저장하세요.' : '';
  const autoButton = element('throw-auto');
  autoButton.disabled = autoEngaged || Boolean(autoBlock);
  autoButton.textContent = status?.auto_executing ? '자동 투척 진행 중' : status?.auto_recovery ? '자동 재집기 중' : status?.auto_handoff ? '제어권 전환 중'
    : status?.auto_armed ? '자동 제어 대기 중' : autoSelected ? '자동 제어 다시 시작' : '자동 제어 시작';
  autoButton.title = autoBlock;
  const autoText = status?.auto_message || 'ROS 연결 대기 중';
  const showAutoResult = autoSelected || autoText.includes('취소') || autoText.includes('해제');
  element('auto-throw-status').textContent = autoRequestError ||
    (autoEngaged ? autoText : showAutoResult ? [autoText, autoBlock].filter(Boolean).join(' · ') : autoBlock || autoText);
  const photos = status?.grasp_gallery || [];
  renderGraspGallery(photos, status?.pose_save_unlocked && !busy && !status.act_running && !autoEngaged);
  const addPhoto = document.querySelector('[data-command="capture_held_grasp"]');
  addPhoto.disabled ||= photos.length >= 8 || !status?.grasp_gallery;
  addPhoto.textContent = photos.length >= 8 ? '파지 사진 8장 저장됨' : '탁구공 파지 사진 추가';
  element('grasp-reference-status').textContent =
    `빈 그리퍼 기준 ${references.includes('empty') ? '저장됨' : '미설정'} · 탁구공 파지 사진 ${photos.length}/8장`;
  const comparison = status?.grasp_preview;
  element('grasp-similarity').textContent = comparison
    ? `최근 한 프레임 · 파지 차이 ${comparison.held.toFixed(3)} / 저장 허용값 ${status.settings.grasp_image_max.toFixed(3)} · 빈 상태 차이 ${comparison.empty.toFixed(3)} · ${comparison.matches ? '파지 기준 일치' : '미확인'}`
    : 'camera2 최신 영상과 빈 상태·파지 기준 영상이 필요합니다.';
  const graspAngles = status?.grasp_reference_angles || {};
  const grip = status?.joint_state_ready ? status.joints?.[5] : undefined;
  const limits = status?.joint_limits?.[5];
  const outside = grip != null && limits && (grip < limits[0] || grip > limits[1]);
  const guide = element('grasp-angle-guide');
  guide.textContent = [
    ...(grip == null ? [] : [`현재 ${grip.toFixed(3)} rad`]),
    ...(graspAngles.empty == null ? [] : [`빈 그리퍼 기준 ${graspAngles.empty.toFixed(3)} rad`]),
    ...(outside ? ['제한 초과 · 리더로 그리퍼를 조금 열어 기준 각도에 맞추세요.'] : []),
  ].join(' · ');
  guide.classList.toggle('error', Boolean(outside));
  const unlocked = Boolean(status?.pose_save_unlocked);
  for (const id of ['pose-save-lock', 'grasp-save-lock']) {
    const saveLock = element(id);
    saveLock.textContent = unlocked ? '저장 잠그기' : '저장 잠금 해제';
    saveLock.disabled = !status || (!unlocked && (busy || status.act_running || autoEngaged));
  }
  element('pose-save-lock-state').textContent = unlocked ? '자세·그리퍼 값 저장 가능' : '자세·그리퍼 값 저장 잠금';
  element('grasp-reference-help').textContent =
    !status ? 'ROS 연결 대기 중' :
    busy || status.act_running || autoEngaged ? '현재 동작이나 자동 대기를 종료한 뒤 기준을 등록하세요.' :
    !unlocked ? '기준 등록을 하려면 여기서 저장 잠금을 해제하세요.' :
    !status.joint_state_ready ? 'OMX-F 관절값 수신 대기 중' :
    references.length < 2 ? '빈 그리퍼와 탁구공 파지 기준을 모두 저장하세요.' :
    status.owner === 'direct' ? '등록 완료. 자동 제어 시작 전에 ACT에 제어권을 반환하세요.' : '두 기준이 저장됐습니다.';
  const commonReason = motionBlockReason(status, 'open');
  const throwReason = motionBlockReason(status, 'throw');
  element('motion-help').textContent = commonReason ||
    (throwReason ? `던지기 실행 · ${throwReason}` :
      status.dry_run ? 'Dry Run은 예상 궤적만 표시합니다. 실제 로봇은 움직이지 않습니다.' : '실물 테스트가 활성화되어 있습니다.');
  const connected = socket?.readyState === WebSocket.OPEN;
  const actRunning = Boolean(status?.act_running);
  element('act-start').disabled = status?.leader_mode || !status || status.owner !== 'act' || busy ||
    actRunning || actCommandPending || !status.joint_state_ready || !modelSelect.value;
  modelSelect.disabled = actRunning || actCommandPending;
  element('act-stop').disabled = !actRunning || actCommandPending;
  element('act-reload').disabled = !connected || actCommandPending;
  element('act-status').textContent = !status ? 'ROS 연결 대기 중'
    : actRunning ? (status.act_stage || 'ACT 추론 실행 중')
    : status.owner === 'direct' ? 'ROS 2 직접 제어 중 · ACT 시작 차단'
    : status.leader_mode ? '추론 전용 OMX 모드를 선택하세요.'
    : !status.joint_state_ready ? 'OMX-F 관절값 수신 대기 중 (/joint_states)' : 'ACT 추론 대기 중';
  const actError = element('act-error');
  actError.textContent = actRequestError || status?.act_error || '';
  actError.hidden = !actError.textContent;
  element('dry').disabled = !status || busy || status.dry_run;
  element('live').disabled = !status?.hardware_enabled || busy || !status.dry_run ||
    status.owner !== 'direct' || !status.joint_state_ready || !status.geometry_ready;
  element('live').title = !status?.hardware_enabled ? '--hardware-test 옵션으로 매니저를 시작하세요.'
    : status.owner !== 'direct' ? 'ACT에서 제어권을 가져오세요.' : '';
  element('use-delay').disabled = status?.measured_delay_ms == null;
  form.querySelector('[type=submit]').disabled = !status || busy || autoEngaged;
}

async function loadActModels() {
  const selected = modelSelect.value;
  try {
    const response = await service('act_models', 'physical_ai_interfaces/srv/GetSavedPolicyList');
    if (!response?.success) throw Error(response?.message || '학습 파일 목록을 불러오지 못했습니다.');
    const paths = response.saved_policy_path;
    modelSelect.replaceChildren(new Option(
      paths.length ? '체크포인트 선택' : '로컬 ACT 체크포인트 없음', ''));
    for (const path of paths) {
      modelSelect.add(new Option(path.split('/outputs/train/').pop(), path));
    }
    if (paths.includes(selected)) modelSelect.value = selected;
    encoderGraph.select(modelSelect.value, socket);
  } catch (error) {
    notice(error.message, true);
  } finally {
    updateButtons();
  }
}

async function runActCommand(send, onSuccess) {
  actRequestError = undefined;
  actCommandPending = true;
  updateButtons();
  try {
    const response = await send();
    if (!response?.success) throw Error(response?.message || 'ACT 명령이 실패했습니다.');
    onSuccess?.();
    notice(response.message);
  } catch (error) {
    actRequestError = error.message;
    notice(error.message, true);
  } finally {
    actCommandPending = false;
    updateButtons();
    refresh();
  }
}

element('act-form').onsubmit = (event) => {
  event.preventDefault();
  const parameters = [
    {name: 'policy_path', value: {type: 4, string_value: modelSelect.value}},
    {name: 'instruction', value: {type: 4, string_value: element('act-instruction').value.trim()}},
    {name: 'fps', value: {type: 2, integer_value: element('act-fps').valueAsNumber}},
  ];
  runActCommand(async () => {
    const response = await service('start_filtered_act', 'rcl_interfaces/srv/SetParametersAtomically', {parameters});
    return {success: response?.result?.successful, message: response?.result?.reason};
  }, () => encoderGraph.begin());
};
element('act-stop').onclick = () => runActCommand(
  () => service('stop_act', 'std_srvs/srv/Trigger'));
element('act-reload').onclick = loadActModels;
modelSelect.onchange = () => {
  encoderGraph.select(modelSelect.value, socket);
  encoderGraph.state(lastStatus);
  updateButtons();
};

function renderMeasuredJoints(status) {
  const line = element('joint-state');
  if (!status.joint_state_ready || !status.joints) {
    line.textContent = '관절 데이터 대기 중';
    return;
  }
  line.replaceChildren();
  status.joints.forEach((q, i) => {
    const joint = document.createElement('span');
    const limits = status.joint_limits?.[i];
    const outside = limits && (q < limits[0] || q > limits[1]);
    joint.textContent = `${i < 5 ? 'J' + (i + 1) : '그리퍼'} ${q.toFixed(outside ? 4 : 3)} rad`;
    if (outside) {
      joint.classList.add('joint-out-of-range');
      joint.append(` (제한 초과 · 허용 ${limits[0].toFixed(4)} ~ ${limits[1].toFixed(4)} rad)`);
    }
    if (i > 0) line.append(' · ');
    line.append(joint);
  });
}

let polling = false;
async function refresh() {
  if (polling || !socket || socket.readyState !== WebSocket.OPEN) return;
  polling = true;
  try {
    const status = JSON.parse(await trigger('status'));
    lastStatus = status;
    encoderGraph.state(status);
    element('owner').textContent = status.owner === 'act' ? 'ACT' : 'ROS 2 직접 제어';
    element('phase').textContent = status.phase;
    element('mode').textContent = status.dry_run ? 'Dry Run' : '실물 테스트';
    renderMeasuredJoints(status);
    const {table_height_m: table, clearance_m: margin} = status.settings;
    element('pose-clearance-settings').textContent =
      `자동 저장 검사 기준 · 작업면 ${(table * 100).toFixed(2)} cm · 최소 여유 ${(margin * 100).toFixed(2)} cm`;
    const clearance = status.table_clearance;
    const clearanceLine = element('table-clearance');
    clearanceLine.textContent = clearance
      ? `현재 자세 · ${clearance.point} ${(clearance.height_m * 100).toFixed(2)} cm · 필요 높이 ${(clearance.minimum_m * 100).toFixed(2)} cm`
      : '';
    clearanceLine.classList.toggle('error', Boolean(clearance && clearance.height_m < clearance.minimum_m));
    element('saved').textContent = ['ready', 'swing', 'reset'].map((key, i) =>
      `${['준비', '스윙 끝', '초기'][i]} 자세 ${status.poses[key] ? '저장됨' : '미설정'}`).join(' · ');
    const {open_position: open, closed_position: closed} = status.settings;
    element('gripper-values').textContent =
      `현재 그리퍼 설정 · 열림 ${open.toFixed(3)} rad · 닫힘 ${closed.toFixed(3)} rad`;
    const progress = element('dry-progress');
    progress.hidden = status.preview_progress == null;
    progress.value = status.preview_progress ?? 0;
    const preview = element('dry-preview');
    preview.hidden = !status.preview_joints;
    preview.textContent = status.preview_joints
      ? `예상 자세 · ${status.preview_joints.map((q, i) =>
        `${i < 5 ? 'J' + (i + 1) : '그리퍼'} ${q.toFixed(3)} rad`).join(' · ')}`
      : '';
    if (acceptedMotionMessage && !status.busy && status.message !== acceptedMotionMessage &&
        status.message !== refresh.previousMessage) {
      const completed = status.message === 'Dry Run completed. No motor command was sent.';
      showMotionResult(completed ? 'Dry Run 완료 · 모터 명령을 보내지 않았습니다.' : status.message,
        /stopped:|unavailable|rejected|투척 취소/i.test(status.message));
      acceptedMotionMessage = undefined;
    }
    element('delay').textContent = status.measured_delay_ms == null
      ? '개방 지연 측정값 없음'
      : `그리퍼 움직임 감지까지 약 ${status.measured_delay_ms} ms`;
    if (!editing) for (const input of form.querySelectorAll('input, select')) input.value = status.settings[input.name];
    if (status.message !== refresh.previousMessage) notice(status.message);
    refresh.previousMessage = status.message;
  } catch (error) {
    notice(error.message, true);
  } finally {
    polling = false;
    updateButtons();
  }
}

const saveLabels = {
  save_ready: '준비 자세', save_swing: '스윙 끝 자세', save_reset: '초기 자세',
  save_open: '그리퍼 열림값', save_closed: '그리퍼 닫힘값',
};

function showSaveResult(message, failed = false) {
  const result = element('pose-save-result');
  result.textContent = message;
  result.classList.toggle('error', failed);
}

function showMotionResult(message, failed = false) {
  const result = element('motion-result');
  result.textContent = message;
  result.classList.toggle('error', failed);
}

async function simulateSwing() {
  const result = element('simulation-status');
  const button = element('simulate-swing');
  if (button.disabled) return;
  result.classList.remove('error');
  if (editing) {
    result.textContent = '설정 저장을 누른 뒤 시뮬레이션하세요.';
    return;
  }
  button.disabled = true;
  result.textContent = '현재 자세에서 투척 궤적 계산 중…';
  try {
    swingPlayer.show(JSON.parse(await trigger('preview_swing')));
    result.textContent = '현재 실측 자세부터 전체 투척 계획 재생 · 실물 스윙 테스트는 저속이며 공을 놓지 않습니다.';
  } catch (error) {
    result.textContent = `시뮬레이션 실패 · ${error.message}`;
    result.classList.add('error');
  } finally {
    button.disabled = false;
  }
}

element('simulate-swing').onclick = simulateSwing;

for (const button of document.querySelectorAll('[data-command]')) {
  button.onclick = async () => {
    const command = button.dataset.command;
    const label = saveLabels[command];
    const reference = command.startsWith('capture_');
    const referenceResult = element('grasp-reference-result');
    if (reference) referenceResult.classList.remove('error');
    const combinedThrow = command === 'claim_and_throw';
    const motion = combinedThrow || Object.hasOwn(motionPoses, command);
    if (combinedThrow &&
        (handoffThrowBlockReason(lastStatus) ||
         !window.confirm('탁구공을 잡았고 팔과 공이 지나가는 범위가 비어 있습니까? 확인하면 ACT를 멈추고 실제로 던집니다.'))) return;
    if (label) showSaveResult(`${label} 저장 중…`);
    if (motion) {
      acceptedMotionMessage = undefined;
      motionPending = true;
      showMotionResult('궤적 검사 중…');
      updateButtons();
    }
    try {
      if (command === 'swing_test') await simulateSwing();
      const message = await trigger(command);
      if (reference) referenceResult.textContent = message;
      else if (label) showSaveResult(`${label} 저장 완료`);
      else if (motion) {
        acceptedMotionMessage = message;
        showMotionResult(message);
      } else if (command === 'stop') showMotionResult(message);
      else notice(message);
    } catch (error) {
      if (reference) {
        referenceResult.textContent = error.message;
        referenceResult.classList.add('error');
      } else if (motion || command === 'stop') {
        showMotionResult(`실행 실패 · ${error.message}`, true);
      } else if (!label) {
        notice(error.message, true);
      } else {
        const reason = error.message === 'OMX gripper open position must be above closed position.'
          ? '열림값은 닫힘값보다 커야 합니다. 그리퍼를 해당 위치로 움직인 뒤 다시 저장하세요.'
          : error.message;
        showSaveResult(`${label} 저장 실패 · ${reason}`, true);
      }
    } finally {
      if (motion) motionPending = false;
      refresh();
    }
  };
}
for (const [id, enable] of [['dry', true], ['live', false]]) {
  element(id).onclick = async () => {
    if (!enable && !window.confirm('실물 테스트에서는 동작 버튼을 누르면 실제 팔이 움직입니다. 공을 빼고 작업 반경을 확인했습니까?')) return;
    try {
      const response = await service('dry_run', 'std_srvs/srv/SetBool', {data: enable});
      notice(response.message, !response.success);
    } catch (error) { notice(error.message, true); }
    refresh();
  };
}
async function setAutoThrow(enable) {
  if (enable && !window.confirm('camera2에서 탁구공 파지가 확인되면 실물 투척합니다. 영상 판정은 오인식할 수 있습니다. 정체 시 재집기를 시도합니다. 팔과 공의 이동 범위를 비웠습니까?')) return;
  autoRequestError = undefined;
  try {
    const response = await service('auto_grasp_throw', 'std_srvs/srv/SetBool', {data: enable});
    if (!response?.success) throw Error(response?.message || '제어 방식을 바꾸지 못했습니다.');
    notice(response.message);
  } catch (error) {
    notice(error.message, true);
    autoRequestError = error.message;
    updateButtons();
  }
  refresh();
}

element('throw-auto').onclick = () => setAutoThrow(true);
element('throw-manual').onclick = () => setAutoThrow(false);
element('grasp-setup').ontoggle = () => {
  element('wrist-camera-preview').classList.toggle('show-grasp-region', element('grasp-setup').open);
};

async function changePoseSaveLock(result) {
  const report = (message, failed = false) => {
    result.textContent = message;
    result.classList.toggle('error', failed);
  };
  if (!lastStatus) return;
  try {
    const response = await service('pose_save_lock', 'std_srvs/srv/SetBool', {
      data: Boolean(lastStatus.pose_save_unlocked),
    });
    if (!response?.success) throw Error(response?.message || '잠금 상태를 바꾸지 못했습니다.');
    report(response.message);
  } catch (error) {
    report(error.message, true);
  }
  refresh();
}

element('pose-save-lock').onclick = () => changePoseSaveLock(element('pose-save-result'));
element('grasp-save-lock').onclick = () => changePoseSaveLock(element('grasp-reference-result'));
form.oninput = () => { editing = true; updateButtons(); };
form.onsubmit = async (event) => {
  event.preventDefault();
  const parameters = [...new FormData(form)].map(([name, value]) => ({
    name, value: {type: 3, double_value: Number(value)},
  }));
  try {
    const response = await service('settings', 'rcl_interfaces/srv/SetParametersAtomically', {parameters});
    if (!response.result.successful) throw Error(response.result.reason);
    editing = false;
    notice('설정을 저장했습니다.');
  } catch (error) { notice(error.message, true); }
  refresh();
};
element('use-delay').onclick = () => {
  form.elements.release_delay_ms.value = lastStatus.measured_delay_ms;
  editing = true;
};
updateButtons();
connect();
setInterval(refresh, 800);

const bringupModes = {leader: '리더 연동', inference: '추론 전용', stopped: '정지'};
let bringupRequestPending = false;
let bringupPollPending = false;

function updateBringup(status) {
  element('bringup-status').textContent = !status ? '호스트 실행 서비스 연결 대기 중'
    : status.pending ? 'OMX 모드 전환 중'
    : status.message || `패널에서 실행한 OMX · ${bringupModes[status.mode]}`;
  for (const mode of Object.keys(bringupModes)) {
    element(`bringup-${mode}`).disabled = !status || status.pending || bringupRequestPending ||
      (mode === status.mode && !status.message) ||
      (lastStatus?.act_running || lastStatus?.owner === 'direct');
  }
}

async function readBringup() {
  if (bringupPollPending || bringupRequestPending) return;
  bringupPollPending = true;
  try {
    const response = await fetch('/omx-bringup/status', {signal: AbortSignal.timeout(2500)});
    if (!response.ok) throw Error('호스트 실행 상태를 읽지 못했습니다.');
    const status = await response.json();
    if (!bringupRequestPending) updateBringup(status);
  } catch {
    updateBringup(undefined);
  } finally {
    bringupPollPending = false;
  }
}

for (const mode of Object.keys(bringupModes)) {
  element(`bringup-${mode}`).onclick = async () => {
    if (mode !== 'stopped' &&
        !window.confirm(`${bringupModes[mode]} 모드에서 팔이 초기 자세로 움직입니다. 작업 반경을 확인했습니까?`)) return;
    bringupRequestPending = true;
    updateBringup({pending: true});
    try {
      const response = await fetch(`/omx-bringup/${mode}`, {
        method: 'POST', headers: {'X-OMX-Panel': '1'}, signal: AbortSignal.timeout(3000),
      });
      if (!response.ok) throw Error('OMX 모드 변경 요청이 거부됐습니다.');
    } catch (error) {
      notice(error.message, true);
    } finally {
      bringupRequestPending = false;
      readBringup();
    }
  };
}

readBringup();
setInterval(readBringup, 1000);
