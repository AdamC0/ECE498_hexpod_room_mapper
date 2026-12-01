const state = { timer: null, zoom: 1, objectUrl: null, revision: -1 };
const $ = (id) => document.getElementById(id);

async function api(path, type = 'json') {
  const response = await fetch(path, { cache: 'no-store' });
  if (!response.ok) throw new Error(`Request failed (${response.status}).`);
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
  const poseAge = robot.pose ? age(Number(robot.pose.received || 0)) : 'Unavailable';
  return `<article class="robot">
    <div class="robot-head"><h3>${escapeHtml(name)}</h3><span class="badge ${escapeHtml(status)}">${escapeHtml(status)}</span></div>
    <dl><dt>Role</dt><dd>${name === anchor ? 'Anchor' : 'Contributor'}</dd>
      <dt>Local revision</dt><dd>${Number(robot.revision || 0)}</dd>
      <dt>Last received</dt><dd>${age(received)}</dd>
      <dt>Robot pose</dt><dd>${poseAge}</dd>
      <dt>Alignment score</dt><dd>${Number(transform.score || 0).toFixed(2)}</dd></dl>
  </article>`;
}

function setZoom(value) {
  state.zoom = Math.min(5, Math.max(.2, value));
  const image = $('mapImage');
  const stage = $('mapStage');
  if (image.naturalWidth) {
    stage.style.width = `${image.naturalWidth * state.zoom}px`;
    stage.style.height = `${image.naturalHeight * state.zoom}px`;
  }
}

function fitMap() {
  const image = $('mapImage');
  const viewport = $('mapViewport');
  if (!image.naturalWidth) return;
  setZoom(Math.min((viewport.clientWidth - 30) / image.naturalWidth, (viewport.clientHeight - 30) / image.naturalHeight, 1.5));
}

function renderMarkers(status, map) {
  const markers = [];
  const widthMeters = Number(map.width) * Number(map.resolution);
  const heightMeters = Number(map.height) * Number(map.resolution);
  for (const [name, robot] of Object.entries(status.robots || {})) {
    const pose = robot.pose;
    if (!pose) continue;
    const left = 100 * (Number(pose.x) - Number(map.origin_x)) / widthMeters;
    const top = 100 - 100 * (Number(pose.y) - Number(map.origin_y)) / heightMeters;
    if (left < 0 || left > 100 || top < 0 || top > 100) continue;
    const stale = Date.now() / 1000 - Number(pose.received || 0) > 15;
    const anchor = name === status.anchor_robot;
    const label = anchor ? 'Robot 1' : 'Robot 2';
    const heading = -Number(pose.yaw) * 180 / Math.PI;
    markers.push(`<div class="robot-marker ${anchor ? 'anchor' : 'contributor'} ${stale ? 'stale' : ''}" style="left:${left.toFixed(3)}%;top:${top.toFixed(3)}%" title="${escapeHtml(label)}: ${Number(pose.x).toFixed(2)}, ${Number(pose.y).toFixed(2)} m">
      <span class="marker-heading" style="transform:rotate(${heading.toFixed(2)}deg)"></span>
      <span class="marker-core"></span><span class="marker-label">${escapeHtml(label)}</span>
    </div>`);
  }
  $('mapMarkers').innerHTML = markers.join('');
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
    if (map) {
      await refreshMap(Number(status.revision));
      renderMarkers(status, map);
    }
  } catch (error) {
    $('connection').classList.remove('online');
    $('connection').lastElementChild.textContent = 'Connection lost';
    console.error(error);
  }
}

$('zoomIn').addEventListener('click', () => setZoom(state.zoom * 1.25));
$('zoomOut').addEventListener('click', () => setZoom(state.zoom / 1.25));
$('fitMap').addEventListener('click', fitMap);
window.addEventListener('resize', fitMap);

refresh();
state.timer = window.setInterval(refresh, 3000);
