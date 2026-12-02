'use strict';
const $ = id => document.getElementById(id);
const SERVICE = '6f8a0001-7e9a-4b16-9c32-4d696e695164';
const COMMAND = '6f8a0002-7e9a-4b16-9c32-4d696e695164';
const TELEMETRY = '6f8a0003-7e9a-4b16-9c32-4d696e695164';
const states = ['DISARMED', 'READY', 'ARMED', 'FAULT'];
const reasons = ['none', 'imu_unavailable', 'attitude_unavailable', 'motor_fault', 'motor_timeout', 'input_timeout', 'output_timeout', 'invalid_command', 'emergency_stop'];
const results = ['Command received', 'Invalid or out-of-order command', 'Command expired', 'Not ready', 'Flight controller unavailable; cannot arm', 'Another controller is connected'];
let link = null, connecting = false, generation = 0, timer = null;
let session = 0, sequence = 0, serverTick = 0, lastTelemetry = 0, pendingOperation = 0;
let inFlight = false, controllerAvailable = false, visibleState = 0, lastResult = 0;
const demand = {throttle: 0, roll: 0, pitch: 0, yaw: 0};
const joysticks = [];
// Must match firmware kMotorCommandMaxAgeUs (task_motor.h).
const LEASE_MS = 250;
// Send the next command soon after each reply; the lease covers one round trip.
const SEND_INTERVAL_MS = 20;

function zeroControls() {
  for (const joystick of joysticks) joystick.reset();
  demand.throttle = demand.roll = demand.pitch = demand.yaw = 0;
  renderInputs();
}
function renderInputs() {
  $('throttle-value').textContent = `${(demand.throttle / 10).toFixed(1)}%`;
  $('roll-input-value').textContent = `${(demand.roll / 100).toFixed(1)}°`;
  $('pitch-input-value').textContent = `${(demand.pitch / 100).toFixed(1)}°`;
  $('yaw-value').textContent = `${(demand.yaw / 100).toFixed(1)}°/s`;
}
function controlsAreFresh() {
  return !!link && !!session && !connecting && !document.hidden && performance.now() - lastTelemetry < LEASE_MS;
}
function joystickInputAllowed() {
  return controlsAreFresh() && $('info-panel').hidden;
}
function showInfo(open, restoreFocus = true) {
  if (open === !$('info-panel').hidden) return;
  zeroControls();
  if (pendingOperation === 1) pendingOperation = 0;
  $('info-panel').hidden = !open;
  if (open && !controlsAreFresh()) $('connection-settings').open = true;
  document.body.classList.toggle('info-open', open);
  for (const id of ['info-button', 'connection-summary']) $(id).setAttribute('aria-expanded', String(open));
  updateButtons();
  if (open) $('info-close').focus({preventScroll: true});
  else if (restoreFocus) $('info-button').focus({preventScroll: true});
}
function createJoystick(id, left) {
  const pad = $(id);
  const keys = new Set();
  let x = 0, y = left ? 1 : 0, pointer = null;
  const clamp = value => Math.max(-1, Math.min(1, value));
  const deadzone = value => Math.abs(value) <= .04 ? 0 : Math.sign(value) * (Math.abs(value) - .04) / .96;
  function commit() {
    pad.style.setProperty('--stick-x', x);
    pad.style.setProperty('--stick-y', y);
    pad.classList.toggle('active', pointer !== null || keys.size > 0);
    if (left) {
      demand.throttle = Math.round((1 - y) * 500);
      demand.yaw = Math.round(deadzone(x) * 18000);
    } else {
      demand.roll = Math.round(deadzone(x) * 3000);
      demand.pitch = Math.round(deadzone(y) * 3000);
    }
    renderInputs();
  }
  function reset() {
    const held = pointer;
    pointer = null;
    keys.clear(); x = 0; y = left ? 1 : 0;
    if (held && pad.hasPointerCapture(held.id)) pad.releasePointerCapture(held.id);
    commit();
  }
  pad.addEventListener('pointerdown', event => {
    if (!joystickInputAllowed() || pad.matches(':disabled') || pointer !== null || keys.size ||
        (event.pointerType === 'mouse' && event.button !== 0)) return;
    event.preventDefault();
    pad.focus({preventScroll: true});
    // Anchor to the current stick position. Touching the pad never jumps throttle.
    pointer = {id: event.pointerId, startX: event.clientX, startY: event.clientY, x, y};
    pad.setPointerCapture(event.pointerId);
    commit();
  });
  pad.addEventListener('pointermove', event => {
    if (!pointer || pointer.id !== event.pointerId) return;
    if (!joystickInputAllowed() || (event.pointerType === 'mouse' && !(event.buttons & 1))) {
      zeroControls(); return;
    }
    event.preventDefault();
    const bounds = pad.getBoundingClientRect();
    const travel = bounds.width * .34;
    if (travel <= 0) return;
    // Clamp axes independently so yaw cannot change throttle at a corner.
    x = clamp(pointer.x + (event.clientX - pointer.startX) / travel);
    y = clamp(pointer.y + (event.clientY - pointer.startY) / travel);
    commit();
  });
  pad.addEventListener('pointerup', event => {
    if (pointer?.id === event.pointerId) reset();
  });
  pad.addEventListener('pointercancel', event => {
    if (pointer?.id === event.pointerId) zeroControls();
  });
  pad.addEventListener('lostpointercapture', event => {
    if (pointer?.id === event.pointerId) zeroControls();
  });
  pad.addEventListener('contextmenu', event => event.preventDefault());
  function keyboardAxes() {
    x = (Number(keys.has('ArrowRight')) - Number(keys.has('ArrowLeft'))) * .5;
    if (!left) y = (Number(keys.has('ArrowDown')) - Number(keys.has('ArrowUp'))) * .5;
    else if (!keys.has('ArrowUp') && !keys.has('ArrowDown')) y = 1;
    commit();
  }
  pad.addEventListener('keydown', event => {
    if (event.key === 'Escape' || event.key === ' ') { event.preventDefault(); zeroControls(); return; }
    if (!event.key.startsWith('Arrow') || !joystickInputAllowed() || pointer !== null) return;
    event.preventDefault(); keys.add(event.key);
    if (left && (event.key === 'ArrowUp' || event.key === 'ArrowDown'))
      y = clamp(y + (event.key === 'ArrowUp' ? -.08 : .08));
    keyboardAxes();
  });
  pad.addEventListener('keyup', event => {
    if (!event.key.startsWith('Arrow')) return;
    event.preventDefault(); keys.delete(event.key); keyboardAxes();
  });
  pad.addEventListener('blur', () => { if (pointer === null) reset(); });
  commit();
  return {reset};
}
function updateButtons() {
  const fresh = controlsAreFresh();
  if (!fresh) zeroControls();
  $('controls').disabled = !fresh || !$('info-panel').hidden;
  $('control-status').textContent = fresh ? (controllerAvailable ? 'Ready' : 'Command preview') : 'Locked';
  $('control-status').classList.toggle('ready', fresh);
  $('arm').disabled = !fresh || !controllerAvailable || visibleState !== 1;
  $('disarm').disabled = !fresh;
  $('stop').disabled = !fresh;
  $('connect').disabled = !!link || connecting;
  $('disconnect').disabled = !link && !connecting;
  $('transport').disabled = !!link || connecting;
  const label = fresh ? 'Connected' : (connecting ? 'Connecting' : (link ? 'Waiting' : 'Not connected'));
  $('connection-label').textContent = label;
  $('connection-summary').classList.toggle('connected', fresh);
  $('connection-summary').setAttribute('aria-label', `${label}. Open connection settings`);
  $('link-wifi').hidden = $('transport').value !== 'wifi';
  $('link-ble').hidden = $('transport').value !== 'ble';
  $('connection-settings-label').textContent = `${$('transport').value === 'wifi' ? 'Wi-Fi' : 'Bluetooth LE'} · ${label}`;
  $('arm').title = controllerAvailable ? 'Request arming through failsafe' : 'Arming is locked: the PID controller is unavailable';
  $('controller').textContent = fresh && controllerAvailable
    ? 'PID controller active. Arm requires healthy sensors and both joysticks at zero. Bench gains require hardware tuning.'
    : 'Arming is locked while the connection or PID controller is unavailable.';
}
function telemetry(bytes) {
  const v = bytes instanceof DataView ? bytes : new DataView(bytes);
  if (v.byteLength !== 20 || v.getUint8(0) !== 1 || v.getUint8(1) !== 0x80) throw new Error('Invalid telemetry');
  const receivedSession = v.getUint32(4, true);
  if (!receivedSession) throw new Error('Control session ended');
  const firstConnection = receivedSession !== session;
  if (firstConnection) { session = receivedSession; sequence = 0; zeroControls(); }
  else if (performance.now() - lastTelemetry >= LEASE_MS) zeroControls();
  serverTick = v.getUint16(18, true);
  lastTelemetry = performance.now();
  visibleState = v.getUint8(2);
  const flags = v.getUint8(3);
  controllerAvailable = !!(flags & 16);
  $('safety').textContent = states[visibleState] || 'UNKNOWN';
  $('reason').textContent = reasons[v.getUint8(16)] || 'unknown';
  $('roll').textContent = flags & 2 ? `${(v.getInt16(12, true) / 100).toFixed(2)}°` : '—';
  $('pitch').textContent = flags & 2 ? `${(v.getInt16(14, true) / 100).toFixed(2)}°` : '—';
  $('health').textContent = `IMU: ${flags & 1 ? 'OK' : 'not ready'} · Attitude: ${flags & 2 ? 'OK' : 'not ready'} · Motor worker: ${flags & 4 ? 'OK' : 'not ready'} · Fresh command: ${flags & 8 ? 'yes' : 'no'}`;
  const result = v.getUint8(17);
  // Keep command rejection visible while ordinary heartbeat packets resume.
  if (result || !lastResult) $('result').textContent = !result && !v.getUint32(8, true)
    ? 'Link ready' : (results[result] || 'Protocol error');
  lastResult = result || lastResult;
  $('status').textContent = 'Connected · receiving telemetry';
  updateButtons();
  if (firstConnection) $('connection-settings').open = false;
}
function packet(operation = 0) {
  const bytes = new ArrayBuffer(20), v = new DataView(bytes);
  v.setUint8(0, 1); v.setUint8(1, operation);
  // Echo the server clock, never extrapolate it: stale telemetry expires commands.
  v.setUint16(2, serverTick, true); v.setUint32(4, session, true);
  sequence = (sequence + 1) >>> 0;
  v.setUint32(8, sequence, true);
  if (!operation) {
    v.setUint16(12, demand.throttle, true);
    v.setInt16(14, demand.roll, true);
    v.setInt16(16, demand.pitch, true);
    v.setInt16(18, demand.yaw, true);
  }
  return bytes;
}
function disconnected(message = 'Disconnected') {
  generation++;
  const old = link; link = null; connecting = false;
  clearInterval(timer); timer = null; inFlight = false;
  session = 0; lastTelemetry = 0; pendingOperation = 0; controllerAvailable = false; lastResult = 0;
  zeroControls(); updateButtons();
  $('status').textContent = message;
  $('safety').textContent = '—'; $('reason').textContent = '—';
  $('roll').textContent = '—'; $('pitch').textContent = '—';
  $('health').textContent = 'No fresh telemetry';
  $('result').textContent = '';
  if (old?.kind === 'wifi') old.socket.close();
  if (old?.kind === 'ble' && old.device.gatt.connected) old.device.gatt.disconnect();
}
async function tick() {
  updateButtons();
  const current = link;
  if (!current || document.hidden) return;
  if (lastTelemetry && performance.now() - lastTelemetry > 500) {
    disconnected('Telemetry lost; reconnect to continue'); return;
  }
  if (inFlight) return;
  const fresh = session && performance.now() - lastTelemetry < LEASE_MS;
  const operation = pendingOperation;
  try {
    if (current.kind === 'wifi') {
      if (current.socket.readyState !== WebSocket.OPEN) return;
      if (current.socket.bufferedAmount) { disconnected('Link congested'); return; }
      // Wait for one response before sending another frame.
      if (current.waiting) return;
      current.waiting = true;
      current.socket.send(fresh ? packet(operation) : new Uint8Array([0x80]));
      if (fresh && pendingOperation === operation) pendingOperation = 0;
    } else {
      inFlight = true;
      if (fresh) {
        await current.command.writeValueWithResponse(packet(operation));
        if (pendingOperation === operation) pendingOperation = 0;
      }
      if (link === current) {
        const value = await current.telemetry.readValue();
        if (link === current) telemetry(value);
      }
    }
  } catch (error) {
    if (link === current) disconnected(error.message);
  } finally { if (link === current) inFlight = false; }
}
$('connect').onclick = async () => {
  if (connecting || link) return;
  connecting = true; const attempt = ++generation;
  zeroControls(); updateButtons(); $('status').textContent = 'Connecting…';
  try {
    if ($('transport').value === 'wifi') {
      if (location.protocol !== 'http:' || !location.hostname) throw new Error('Open the page served by the drone at http://192.168.4.1 to use Wi-Fi');
      const socket = new WebSocket(`ws://${location.host}/control`);
      socket.binaryType = 'arraybuffer';
      const current = {kind: 'wifi', socket, waiting: false};
      link = current;
      socket.onopen = () => {
        if (link !== current) return;
        connecting = false; lastTelemetry = performance.now();
        timer = setInterval(tick, SEND_INTERVAL_MS); tick(); updateButtons();
      };
      socket.onmessage = event => {
        if (link !== current) return;
        try { current.waiting = false; telemetry(event.data); } catch (error) { disconnected(error.message); }
      };
      socket.onerror = () => { if (link === current) disconnected('Could not connect to Wi-Fi/WebSocket'); };
      socket.onclose = () => { if (link === current) disconnected('The drone closed the connection'); };
    } else {
      if (!window.isSecureContext || !navigator.bluetooth) throw new Error('BLE requires HTTPS or localhost and a browser with Web Bluetooth support');
      const device = await navigator.bluetooth.requestDevice({filters: [{services: [SERVICE]}]});
      if (attempt !== generation) return;
      const gatt = await device.gatt.connect();
      if (attempt !== generation) { device.gatt.disconnect(); return; }
      const current = {kind: 'ble', device}; link = current;
      device.addEventListener('gattserverdisconnected', () => { if (link === current) disconnected('BLE disconnected'); });
      const service = await gatt.getPrimaryService(SERVICE);
      current.command = await service.getCharacteristic(COMMAND);
      current.telemetry = await service.getCharacteristic(TELEMETRY);
      // Reading prompts OS pairing and passkey entry before controls are enabled.
      const value = await current.telemetry.readValue();
      if (link !== current) return;
      connecting = false; telemetry(value);
      timer = setInterval(tick, 50);
    }
  } catch (error) { if (attempt === generation) disconnected(error.message); }
};
$('disconnect').onclick = () => disconnected();
$('center').onclick = zeroControls;
$('arm').onclick = () => { zeroControls(); pendingOperation = 1; lastResult = 0; };
$('disarm').onclick = () => { zeroControls(); pendingOperation = 2; lastResult = 0; };
$('stop').onclick = () => { zeroControls(); pendingOperation = 3; lastResult = 0; };
$('transport').onchange = () => {
  $('hint').textContent = $('transport').value === 'wifi'
    ? 'Wi-Fi: join the MiniQuadcopter network, then open http://192.168.4.1 (HTTP).'
    : 'BLE: serve this page over HTTPS or localhost; enter the passkey configured in menuconfig when your OS prompts.';
  updateButtons();
};
$('info-button').onclick = () => showInfo($('info-panel').hidden);
$('connection-summary').onclick = () => { showInfo(true); $('connection-settings').open = true; };
$('info-close').onclick = () => showInfo(false);
document.addEventListener('keydown', event => {
  if (event.key === 'Escape' && !$('info-panel').hidden) {
    event.preventDefault(); showInfo(false);
  }
});
document.addEventListener('pointerdown', event => {
  if (!$('info-panel').hidden && !$('info-panel').contains(event.target) &&
      !$('info-button').contains(event.target) && !$('connection-summary').contains(event.target))
    showInfo(false, false);
}, true);
joysticks.push(createJoystick('joystick-left', true), createJoystick('joystick-right', false));
document.addEventListener('visibilitychange', () => { if (document.hidden) disconnected('Page hidden; control connection closed'); });
window.addEventListener('pagehide', () => disconnected());
window.addEventListener('blur', () => {
  console.warn('[DEBUG] Window blur', {
        hidden: document.hidden,
        connected: !!link,
        session: session
    });
  // Do not cancel the native Bluetooth chooser or the initial OS pairing prompt.
  if (link && session && !connecting) disconnected('Window lost focus; control connection closed');
});
window.addEventListener('resize', zeroControls);
updateButtons();
