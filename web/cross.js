// Signals are ordered by wheel, at the gearbox output. Never scale by the motor ratio.
const wheels = [['RF','右前'], ['LF','左前'], ['LR','左后'], ['RR','右后']];
const rpm = 30 / Math.PI;
const columns = [
  ['targets', '目标', 'rpm', rpm, 1],
  ['rates', '实测', 'rpm', rpm, 1],
  ['torques', '力矩', 'N·m', 1, 2],
  ['slides', '悬挂', 'mm', 1000, 1],
];

function format(value, scale, digits) {
  if (!Number.isFinite(value)) return '—';
  const text = (value * scale).toFixed(digits);
  return Number(text) === 0 ? (0).toFixed(digits) : text;
}

function setText(node, text) {
  if (node.textContent !== text) node.textContent = text;
}

function createPanel() {
  const root = document.createElement('section');
  root.id = 'crossDrive';
  root.innerHTML = `
    <div id="crossPanel" hidden>
      <div class="cross-head"><strong>轮端遥测</strong><span id="crossMass"></span><span id="crossLimit"></span></div>
      <table aria-label="行走电机轮端遥测">
        <thead><tr><th scope="col">轮位</th>
          ${columns.map(([,label,unit]) => `<th scope="col">${label}<small>${unit}</small></th>`).join('')}
        </tr></thead>
        <tbody>${wheels.map(([code,label]) => `<tr data-wheel="${code}">
          <th scope="row">${label} <small>${code}</small></th>
          ${columns.map(([key]) => `<td data-metric="${key}">—</td>`).join('')}
        </tr>`).join('')}</tbody>
      </table>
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
  const rows = Array.from(root.querySelectorAll('tbody tr'), row => Array.from(row.querySelectorAll('td')));
  let drive, massKg, source;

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
