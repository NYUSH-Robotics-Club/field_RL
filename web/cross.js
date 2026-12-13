// Signals are ordered by wheel, at the gearbox output. Never scale by the motor ratio.
const wheels = [['RF','右前'], ['LF','左前'], ['LR','左后'], ['RR','右后']];
const rpm = 30 / Math.PI;
const columns = [
  ['targets', '目标', 'rpm', rpm, 1],
  ['rates', '实测', 'rpm', rpm, 1],
  ['torques', '力矩', 'N·m', 1, 2],
  ['slides', '悬挂', 'mm', 1000, 1],
];
const stages = {magazine: '弹仓待发', nip: '已上链待发', flight: '飞行中'};
const lockText = {speed: '初速超限锁定', heat: '热量超限锁定'};
// Turret motors, in the motor coordinates of the firmware console.
const turretAxes = [['yaw', 'Yaw'], ['small', '小俯仰'], ['big', '大俯仰']];
const turretColumns = [['code', '码值', 1, 0], ['target_code', '目标', 1, 0], ['effort', '力矩', 1, 2]];
const postures = {unknown: '未知', extended: '伸头', align_yaw: 'yaw 对齐', align_pitch: '俯仰对齐',
  retracting: '缩头中', retracted: '缩头', extending: '伸头中', paused: '暂停', fault: '故障'};
const faults = {configuration: '配置', feedback: '反馈超时', travel: '行程越界', alignment: '对齐失败',
  timeout: '超时', no_progress: '无进展'};

function format(value, scale, digits) {
  if (!Number.isFinite(value)) return '—';
  const text = (value * scale).toFixed(digits);
  return Number(text) === 0 ? (0).toFixed(digits) : text;
}

function setText(node, text) {
  if (node && node.textContent !== text) node.textContent = text;
}

function createPanel() {
  const root = document.createElement('section');
  root.id = 'crossDrive';
  root.innerHTML = `
    <div id="crossPanel" hidden>
      <div class="cross-head"><strong>轮端遥测</strong><span id="crossMass"></span><span id="crossLimit"></span></div>
      <table id="crossWheels" aria-label="行走电机轮端遥测">
        <thead><tr><th scope="col">轮位</th>
          ${columns.map(([,label,unit]) => `<th scope="col">${label}<small>${unit}</small></th>`).join('')}
        </tr></thead>
        <tbody>${wheels.map(([code,label]) => `<tr data-wheel="${code}">
          <th scope="row">${label} <small>${code}</small></th>
          ${columns.map(([key]) => `<td data-metric="${key}">—</td>`).join('')}
        </tr>`).join('')}</tbody>
      </table>
      <div class="cross-head"><strong>发射机构</strong><span id="crossStage"></span></div>
      <table class="cross-plain" aria-label="发射机构遥测">
        <tbody>
          <tr><th scope="row">拨弹电机</th><td data-metric="feed_rpm">—</td></tr>
          <tr><th scope="row">摩擦轮</th><td data-metric="friction_rpm">—</td></tr>
          <tr><th scope="row">弹链速度</th><td data-metric="chain_speed">—</td></tr>
          <tr><th scope="row">出膛速度</th><td data-metric="launch_speed">—</td></tr>
        </tbody>
      </table>
      <div id="crossTurret" hidden>
        <div class="cross-head"><strong>云台</strong><span id="crossPosture"></span></div>
        <table aria-label="云台电机遥测">
          <thead><tr><th scope="col">轴</th>
            ${turretColumns.map(([,label,unit]) => `<th scope="col">${label}<small>${unit}</small></th>`).join('')}
          </tr></thead>
          <tbody>${turretAxes.map(([code,label]) => `<tr data-axis="${code}">
            <th scope="row">${label}</th>
            ${turretColumns.map(([key]) => `<td data-metric="${key}">—</td>`).join('')}
          </tr>`).join('')}</tbody>
        </table>
        <p id="crossTurretKeys"><kbd>←</kbd><kbd>→</kbd>yaw <kbd>↑</kbd><kbd>↓</kbd>俯仰 <kbd>Z</kbd>缩头 <kbd>X</kbd>伸头</p>
      </div>
      <div class="cross-head"><strong>装甲与热量</strong><span id="crossLock"></span></div>
      <table class="cross-plain" aria-label="装甲血量与射击热量">
        <tbody>
          <tr><th scope="row">装甲血量</th><td data-metric="hp">—</td></tr>
          <tr><th scope="row">射击热量</th><td data-metric="heat">—</td></tr>
        </tbody>
      </table>
      <ul id="crossHits" aria-label="命中记录"></ul>
    </div>
    <button type="button" id="crossToggle" aria-controls="crossPanel" aria-expanded="false"
      aria-keyshortcuts="M" title="展开或收起行走电机遥测 (M)">
      <svg aria-hidden="true" viewBox="0 0 24 24"><path d="M4 18a9 9 0 1 1 16 0M12 14l5-6M3 13h2m14 0h2M12 4v2"/><circle cx="12" cy="14" r="1.5"/></svg>
      电机 <kbd>M</kbd><svg aria-hidden="true"><use href="#down"/></svg>
    </button>`;
  document.getElementById('telemetry').append(root);
  const panel = root.querySelector('#crossPanel');
  const toggle = root.querySelector('#crossToggle');
  const mass = root.querySelector('#crossMass');
  const status = root.querySelector('#crossLimit');
  const stage = root.querySelector('#crossStage');
  const turret = root.querySelector('#crossTurret');
  const posture = root.querySelector('#crossPosture');
  const lock = root.querySelector('#crossLock');
  const hits = root.querySelector('#crossHits');
  // Only the wheel table has one cell per column.
  const rows = Array.from(root.querySelectorAll('#crossWheels tbody tr'),
                          row => Array.from(row.querySelectorAll('td')));
  const turretRows = Array.from(root.querySelectorAll('#crossTurret tbody tr'),
                                row => Array.from(row.querySelectorAll('td')));
  const metric = key => root.querySelector(`td[data-metric="${key}"]`);
  let drive, massKg, source, referee, ledger=[];

  function render() {
    if (panel.hidden) return;
    setText(mass, Number.isFinite(massKg) ? `${source} · ${format(massKg, 1, 2)} kg` : '');
    const limited = drive?.limited;
    const clipping = Array.isArray(limited) ? limited.some(Boolean) : limited;
    setText(status, clipping == null ? '等待遥测' : clipping ? '力矩限幅' : '未限幅');
    status.classList.toggle('limited', !!clipping);
    rows.forEach((cells, i) => {
      columns.forEach(([key,,,scale,digits], j) => {
        setText(cells[j], format(drive?.[key]?.[i], scale, digits));
      });
    });
    const launcher = drive?.launcher;
    setText(stage, launcher ? (stages[launcher.stage] || launcher.stage) : '等待遥测');
    setText(metric('feed_rpm'), format(launcher?.feed_rpm, 1, 0));
    setText(metric('friction_rpm'), format(Math.abs(launcher?.friction_rpm), 1, 0));
    setText(metric('chain_speed'), format(launcher?.chain_speed, 1, 3));
    setText(metric('launch_speed'), format(launcher?.launch_speed, 1, 2));
    const gimbal = drive?.gimbal;
    turret.hidden = !gimbal;
    if (gimbal) {
      const fault = gimbal.fault !== 'none' ? (faults[gimbal.fault] || gimbal.fault) : '';
      const notes = [postures[gimbal.posture] || gimbal.posture, fault, gimbal.shooter_allowed ? '' : '禁止发射']
        .filter(Boolean);
      setText(posture, notes.join(' · '));
      posture.classList.toggle('limited', !!fault || !gimbal.shooter_allowed);
      turretRows.forEach((cells, i) => {
        const axis = gimbal.axes?.[turretAxes[i][0]];
        turretColumns.forEach(([key,,scale,digits], j) => setText(cells[j], format(axis?.[key], scale, digits)));
      });
    }
    const hp = referee?.hp, heat = referee?.heat;
    setText(metric('hp'), hp == null ? '—' : `${hp} / ${referee.max}`);
    setText(metric('heat'), heat == null ? '—' : `${heat} / ${referee.heat_max}`);
    setText(lock, referee?.locked ? (lockText[referee.lock_reason] || '锁定') : '');
    lock.classList.toggle('limited', !!referee?.locked);
    const list = ledger.slice(-4).reverse();
    hits.textContent = '';
    for (const hit of list) {
      const item = document.createElement('li');
      item.textContent = `${hit.t.toFixed(2)}s ${hit.plate} −${hit.damage} 血 ${hit.speed.toFixed(1)} m/s`;
      hits.append(item);
    }
  }

  toggle.addEventListener('click', () => {
    panel.hidden = !panel.hidden;
    toggle.setAttribute('aria-expanded', String(!panel.hidden));
    render();
  });
  window.addEventListener('keydown', event => {
    if (event.code !== 'KeyM' || event.repeat || event.isComposing || event.defaultPrevented ||
        event.ctrlKey || event.metaKey || event.altKey || root.hidden || event.target.isContentEditable ||
        event.target.closest?.('input,select,textarea') || document.querySelector('dialog[open],body.operating')) return;
    event.preventDefault();
    toggle.click();
  });

  return (s, car) => {
    root.hidden = s.profile !== 'cross';
    drive = car?.drive;
    referee = car?.referee;
    ledger = s.referee?.hits || [];
    massKg = s.chassis?.mass_kg;
    source = s.chassis?.controller||'模型';
    if (!root.hidden) render();
  };
}

let refresh;
export function updateCross(s, car) {
  if (!refresh && s.profile === 'cross') refresh = createPanel();
  refresh?.(s, car);
}
