import {vehicleMass} from './vehicles.js';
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

export function carLabel(cars, id) {
  const car = cars[id];
  if (!car) return '—';
  const number = car.referee?.number ?? (1 + id % Math.ceil(cars.length / 2));
  return (car.team ? '蓝' : '红') + String(number).padStart(2, '0');
}

export function hitLabel(cars, hit) {
  return `${carLabel(cars, hit.shooter)} → ${carLabel(cars, hit.target)} · ${hit.plate} −${hit.damage}`;
}

export function matchStatus(referee) {
  if (referee?.ejected) return '红牌罚下';
  if (referee?.offline) return '异常离线';
  if (referee?.dead) {
    const seconds = Math.ceil(referee.respawn_s * 10) / 10;
    return seconds > 0 ? `已阵亡 · ${seconds.toFixed(1)} 秒后复活` : '已阵亡';
  }
  const warnings = [];
  if (referee?.power_cut_s > 0) warnings.push('底盘断电 '+referee.power_cut_s.toFixed(1)+'s');
  if (referee?.weak) warnings.push('虚弱 · 返回补给区');
  else if (referee?.locked) warnings.push(referee.lock_reason==='module' ? '裁判未确认装配'
    : (lockText[referee.lock_reason] || '锁定')+(referee.permanent_lock?'至局末':''));
  if (referee?.invulnerable) warnings.push('无敌'+(referee.shield_s>0?' '+Math.ceil(referee.shield_s)+'s':''));
  return warnings.join(' · ');
}

export function postureLabel(gimbal) {
  if (!gimbal) return '';
  const fault = gimbal.fault && gimbal.fault !== 'none' ? (faults[gimbal.fault] || gimbal.fault) : '';
  return [postures[gimbal.posture] || gimbal.posture, fault, gimbal.shooter_allowed ? '' : '禁止发射']
    .filter(Boolean).join(' · ');
}

export function powerReadings(car) {
  const value = key => car?.[key] ?? car?.drive?.[key];
  const pair = (key, max, unit) => Number.isFinite(value(key))
    ? `${value(key).toFixed(1)} / ${value(max) ?? '—'} ${unit}` : '—';
  return {
    watts: pair('power_w', 'power_limit_w', 'W'),
    buffer: pair('power_buffer_j', 'power_buffer_max_j', 'J'),
    limited: !!value('power_limited'),
  };
}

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
      <table class="cross-plain" aria-label="底盘能耗">
        <tbody>
          <tr><th scope="row">底盘功率</th><td data-metric="power_w">—</td></tr>
          <tr><th scope="row">缓冲能量</th><td data-metric="power_buffer_j">—</td></tr>
        </tbody>
      </table>
      <div class="cross-head"><strong>发射机构</strong><span id="crossStage"></span></div>
      <table class="cross-plain" aria-label="发射机构遥测">
        <tbody>
          <tr><th scope="row">剩余弹量</th><td data-metric="ammo">—</td></tr>
          <tr><th scope="row">飞行中</th><td data-metric="in_flight">—</td></tr>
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
  const cells = new Map(Array.from(root.querySelectorAll('.cross-plain td[data-metric]'),
                                   cell => [cell.dataset.metric, cell]));
  const metric = key => cells.get(key);
  let car, state, lastLedger = '';

  function render() {
    if (panel.hidden) return;
    const drive = car?.drive, referee = car?.referee;
    const chassis = state.chassisByProfile?.cross ?? state.chassis;
    const massKg = vehicleMass(state, car.i);
    const source = chassis?.total_mass_kg == null ? '底盘' : '整车';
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
    const power = powerReadings(car);
    setText(metric('power_w'), power.watts + (power.limited ? ' · 限功率' : ''));
    setText(metric('power_buffer_j'), power.buffer);
    const ammo = referee?.ammo ?? launcher?.ammo;
    setText(metric('ammo'), ammo == null ? '—' : `${ammo} / ${referee?.ammo_max ?? launcher?.ammo_max ?? '—'}`);
    setText(metric('in_flight'), String(launcher?.in_flight ?? car?.projectiles?.length ?? '—'));
    setText(stage, launcher ? (stages[launcher.stage] || launcher.stage) : '等待遥测');
    setText(metric('feed_rpm'), format(launcher?.feed_rpm, 1, 0));
    setText(metric('friction_rpm'), format(Math.abs(launcher?.friction_rpm), 1, 0));
    setText(metric('chain_speed'), format(launcher?.chain_speed, 1, 3));
    setText(metric('launch_speed'), format(launcher?.launch_speed, 1, 2));
    const gimbal = drive?.gimbal;
    turret.hidden = !gimbal;
    if (gimbal) {
      setText(posture, postureLabel(gimbal));
      posture.classList.toggle('limited', !!(gimbal.fault && gimbal.fault !== 'none') || !gimbal.shooter_allowed);
      turretRows.forEach((cells, i) => {
        const axis = gimbal.axes?.[turretAxes[i][0]];
        turretColumns.forEach(([key,,scale,digits], j) => setText(cells[j], format(axis?.[key], scale, digits)));
      });
    }
    const hp = referee?.hp, heat = referee?.heat;
    setText(metric('hp'), hp == null ? '—' : `${hp} / ${referee.max}`);
    setText(metric('heat'), heat == null ? '—' : `${heat} / ${referee.heat_max}`);
    setText(lock, matchStatus(referee));
    lock.classList.toggle('limited', !!(referee?.dead || referee?.locked));
    const list = (state.referee?.hits || []).slice(-4).reverse().map(hit =>
      `${hit.t.toFixed(2)}s ${hitLabel(state.cars, hit)}血 ${hit.speed.toFixed(1)}m/s`);
    const signature = list.join('\n');
    if (lastLedger !== signature) {
      lastLedger = signature;
      hits.replaceChildren(...list.map(text => {
        const item = document.createElement('li');
        item.textContent = text;
        return item;
      }));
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
        event.target.closest?.('input,select,textarea') || document.querySelector('dialog[open],body.operating,.menu:not([hidden])')) return;
    event.preventDefault();
    toggle.click();
  });

  return (s, current) => {
    root.hidden = (current?.profile ?? s.profile) !== 'cross';
    if (root.hidden && !panel.hidden) {
      panel.hidden = true;
      toggle.setAttribute('aria-expanded', 'false');
    }
    state = s;
    car = current;
    if (!root.hidden) render();
  };
}

let refresh;
export function updateCross(s, car) {
  if (!refresh && (car?.profile ?? s.profile) === 'cross') refresh = createPanel();
  refresh?.(s, car);
}
