const state = { token: '', timer: null, zoom: 1, objectUrl: null, revision: -1 };
const $ = (id) => document.getElementById(id);

function headers() { return { 'X-Shared-Map-Token': state.token }; }

async function api(path, type = 'json') {
  const response = await fetch(path, { headers: headers(), cache: 'no-store' });
  if (!response.ok) throw new Error(response.status === 403 ? 'Token was not accepted.' : `Request failed (${response.status}).`);
  return type === 'blob' ? response.blob() : response.json();
}

function age(timestamp) {
  if (!timestamp) return 'Waiting';
  const seconds = Math.max(0, Math.round(Date.now() / 1000 - timestamp));
  if (seconds < 2) return 'Just now';
  if (seconds < 60) return `${seconds}s ago`;
  return `${Math.floor(seconds / 60)}m ago`;
}

function escapeHtml(value) {
  return String(value).replace(/[&<>'"]/g, (char) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', "'": '&#39;', '"': '&quot;' }[char]));
}

function robotCard(name, robot, anchor) {
  const transform = robot.transform || {};
  const status = transform.status || 'unaligned';
  const received = Number(robot.received || 0);
  return `<article class="robot">
    <div class="robot-head"><h3>${escapeHtml(name)}</h3><span class="badge ${escapeHtml(status)}">${escapeHtml(status)}</span></div>
    <dl><dt>Role</dt><dd>${name === anchor ? 'Anchor' : 'Contributor'}</dd>
      <dt>Local revision</dt><dd>${Number(robot.revision || 0)}</dd>
      <dt>Last received</dt><dd>${age(received)}</dd>
      <dt>Alignment score</dt><dd>${Number(transform.score || 0).toFixed(2)}</dd></dl>
  </article>`;
}

function setZoom(value) {
  state.zoom = Math.min(5, Math.max(.2, value));
  const image = $('mapImage');
  if (image.naturalWidth) image.style.width = `${image.naturalWidth * state.zoom}px`;
}

function fitMap() {
  const image = $('mapImage');
  const viewport = $('mapViewport');
  if (!image.naturalWidth) return;
  setZoom(Math.min((viewport.clientWidth - 30) / image.naturalWidth, (viewport.clientHeight - 30) / image.naturalHeight, 1.5));
}

async function refreshMap(revision) {
  if (revision === state.revision) return;
  const blob = await api('/v1/shared_map.png', 'blob');
  if (state.objectUrl) URL.revokeObjectURL(state.objectUrl);
  state.objectUrl = URL.createObjectURL(blob);
  const image = $('mapImage');
  await new Promise((resolve, reject) => {
    image.onload = resolve;
    image.onerror = reject;
    image.src = state.objectUrl;
  });
  $('mapEmpty').classList.add('hidden');
  state.revision = revision;
  fitMap();
}

async function refresh() {
  try {
    const status = await api('/v1/status');
    $('connection').classList.add('online');
    $('connection').lastElementChild.textContent = 'Live';
    $('revision').textContent = status.revision ?? '—';
    $('updated').textContent = age(Number(status.updated || 0));
    const map = status.shared_map;
    $('mapSize').textContent = map ? `${map.width} × ${map.height}` : 'Waiting';
    $('resolution').textContent = map ? `${Number(map.resolution).toFixed(2)} m/cell` : '—';
    const entries = Object.entries(status.robots || {});
    $('robots').innerHTML = entries.length ? entries.map(([name, robot]) => robotCard(name, robot, status.anchor_robot)).join('') : '<p>Waiting for robot maps…</p>';
    if (map) await refreshMap(Number(status.revision));
  } catch (error) {
    $('connection').classList.remove('online');
    $('connection').lastElementChild.textContent = 'Connection lost';
    if (!state.timer) throw error;
  }
}

$('tokenForm').addEventListener('submit', async (event) => {
  event.preventDefault();
  $('formError').textContent = '';
  state.token = $('token').value.trim();
  try {
    await refresh();
    sessionStorage.setItem('sharedMapToken', state.token);
    $('accessPanel').classList.add('hidden');
    $('dashboard').classList.remove('hidden');
    state.timer = window.setInterval(refresh, 3000);
  } catch (error) {
    state.token = '';
    $('formError').textContent = error.message;
  }
});

$('zoomIn').addEventListener('click', () => setZoom(state.zoom * 1.25));
$('zoomOut').addEventListener('click', () => setZoom(state.zoom / 1.25));
$('fitMap').addEventListener('click', fitMap);
window.addEventListener('resize', fitMap);

const savedToken = sessionStorage.getItem('sharedMapToken');
if (savedToken) {
  $('token').value = savedToken;
  $('tokenForm').requestSubmit();
}
