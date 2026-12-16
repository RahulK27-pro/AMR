/**
 * amrBridge.js — WebSocket + REST service for the AMR Control Dashboard
 *
 * Usage:
 *   import bridge from './amrBridge';
 *   bridge.connect();
 *   bridge.onTelemetry((data) => { ... });
 *   bridge.sendGoal(x, y);
 *   bridge.sendCmdVel(linear, angular);
 *   bridge.sendStop();
 */

const isBrowser = typeof window !== 'undefined' && typeof window.location !== 'undefined';
const DEFAULT_HTTP_PROTOCOL = isBrowser && window.location.protocol === 'https:' ? 'https:' : 'http:';
const DEFAULT_WS_PROTOCOL = DEFAULT_HTTP_PROTOCOL === 'https:' ? 'wss:' : 'ws:';
const DEFAULT_HOST = (isBrowser && window.location.hostname) ? window.location.hostname : 'localhost';
const DEFAULT_PORT = isBrowser
  ? (window.location.port === '5173' ? '8000' : (window.location.port || ''))
  : '';

const CRITICAL_NAV_STATES = new Set([
  'ESTOP',
  'MAP_MISMATCH',
  'WHEEL_SLIP',
  'MOTOR_STALL',
  'OBSTACLE_BLOCKED',
  'SCAN_STALE',
  'TF_STALE',
]);

const WARN_NAV_STATES = new Set([
  'YIELDING',
  'RECOVERY',
  'RECOVERING',
  'DETOURING',
  'RE_ROUTING',
  'PREEMPTED',
]);

function normalizePort(port) {
  if (port === undefined || port === null) return '';
  const s = String(port).trim();
  if (!s || s === '0') return '';
  return s;
}

function _safeStorageGet(storageObj, key) {
  try {
    if (storageObj && typeof storageObj.getItem === 'function') {
      return storageObj.getItem(key);
    }
  } catch (_) { }
  return null;
}

function _safeStorageSet(storageObj, key, val) {
  try {
    if (storageObj && typeof storageObj.setItem === 'function') {
      storageObj.setItem(key, val);
    }
  } catch (_) { }
}

function _safeStorageRemove(storageObj, key) {
  try {
    if (storageObj && typeof storageObj.removeItem === 'function') {
      storageObj.removeItem(key);
    }
  } catch (_) { }
}

function _getOrCreateClientId() {
  const ss = typeof sessionStorage !== 'undefined' ? sessionStorage : null;
  const existing = _safeStorageGet(ss, 'amr_client_id');
  if (existing && /^[A-Za-z0-9_.:-]{4,80}$/.test(existing)) {
    return existing;
  }
  let created = '';
  try {
    if (typeof crypto !== 'undefined' && typeof crypto.randomUUID === 'function') {
      created = `web_${crypto.randomUUID()}`;
    }
  } catch (_) { }
  if (!created) {
    created = `web_${Date.now().toString(36)}_${Math.random().toString(36).slice(2, 10)}`;
  }
  _safeStorageSet(ss, 'amr_client_id', created);
  return created;
}

class AmrBridgeService {
  constructor() {
    this._httpProtocol = DEFAULT_HTTP_PROTOCOL;
    this._wsProtocol = DEFAULT_WS_PROTOCOL;
    this._host = DEFAULT_HOST;
    this._port = DEFAULT_PORT;
    this._ws = null;
    this._telemetryCbs = [];
    this._statusCbs = [];
    this._eventCbs = [];
    this._status = 'disconnected'; // 'connected' | 'connecting' | 'disconnected' | 'error'
    this._reconnectTimer = null;
    this._latestTelemetry = null;
    this._lastNavState = null;
    this._lastLocStatus = null;
    this._lastAlert = null;
    this._lastWaypoint = null;
    this._lastMotorFaultKey = null;
    this._teleopTarget = { linear: 0, angular: 0 };
    this._teleopCur = { linear: 0, angular: 0 };
    this._teleopTimer = null;
    this._teleopLastSentTs = 0;

    this._clientId = _getOrCreateClientId();

    if (isBrowser && typeof window.addEventListener === 'function') {
      const zeroOnUnload = () => {
        const hadMotion =
          Math.abs(this._teleopCur.linear) > 1e-4 ||
          Math.abs(this._teleopCur.angular) > 1e-4 ||
          Math.abs(this._teleopTarget.linear) > 1e-4 ||
          Math.abs(this._teleopTarget.angular) > 1e-4;
        this._resetTeleopRamp();
        if (this._ws && this._ws.readyState === WebSocket.OPEN) {
          try {
            this._ws.send(JSON.stringify({ type: 'cmd_vel', linear: 0, angular: 0 }));
          } catch (_) { }
          try {
            this._ws.onclose = null;
            this._ws.close();
          } catch (_) { }
        }
        if (hadMotion) {
          this._sendBeaconZeroCmdVel();
        }
      };
      window.addEventListener('pagehide', zeroOnUnload);
      window.addEventListener('beforeunload', zeroOnUnload);
    }
  }

  get host() { return this._host; }
  get port() { return this._port; }
  get hostPort() { return this._port ? `${this._host}:${this._port}` : this._host; }
  get baseUrl() { return `${this._httpProtocol}//${this.hostPort}`; }
  get clientId() { return this._clientId; }
  get wsBaseUrl() { return `${this._wsProtocol}//${this.hostPort}/ws/telemetry`; }
  get wsUrl() {
    const base = this.wsBaseUrl;
    if (!this._clientId) return base;
    return `${base}?client_id=${encodeURIComponent(this._clientId)}`;
  }
  getRawMapUrl(mapName = '', theme = '') {
    const params = new URLSearchParams();
    if (mapName) params.set('map_name', mapName);
    if (theme) params.set('theme', theme);
    params.set('_t', Date.now());
    return `${this.baseUrl}/api/map/raw?${params.toString()}`;
  }
  get rawMapUrl() { return this.getRawMapUrl(); }

  async fetchRawMapObjectUrl(mapName = '', theme = '') {
    const params = new URLSearchParams();
    if (mapName) params.set('map_name', mapName);
    if (theme) params.set('theme', theme);
    params.set('_t', Date.now());
    const res = await this._fetch(`/api/map/raw?${params.toString()}`);
    if (!res.ok) {
      throw new Error(`HTTP ${res.status}`);
    }
    const blob = await res.blob();
    return URL.createObjectURL(blob);
  }

  _clientHeaders(extra = {}) {
    const headers = { ...extra };
    if (this._clientId) {
      headers['X-AMR-Client-Id'] = this._clientId;
    }
    return headers;
  }

  async _fetch(path, options = {}) {
    const opts = {
      ...options,
      headers: this._clientHeaders(options.headers || {}),
    };
    return fetch(`${this.baseUrl}${path}`, opts);
  }

  async getLeaseStatus() {
    return this._get('/api/lease');
  }

  async acquireLease(force = false) {
    const res = await this._postJson('/api/lease/acquire', { force: Boolean(force) });
    if (res?.ok && res?.lease) {
      if (this._latestTelemetry) {
        this._latestTelemetry = { ...this._latestTelemetry, lease: res.lease };
        this._telemetryCbs.forEach((cb) => cb(this._latestTelemetry));
      }
      this.emitEvent('info', force ? 'Control lease reclaimed for this browser.' : 'Control lease acquired.');
    } else if (res?.error) {
      this.emitEvent('warn', res.error);
    }
    return res;
  }

  async releaseLease() {
    const res = await this._postJson('/api/lease/release', {});
    if (res?.ok && res?.lease && this._latestTelemetry) {
      this._latestTelemetry = { ...this._latestTelemetry, lease: res.lease };
      this._telemetryCbs.forEach((cb) => cb(this._latestTelemetry));
      this.emitEvent('info', 'Control lease released.');
    }
    return res;
  }

  // ---- Connection management ----

  connect(host = DEFAULT_HOST, port = DEFAULT_PORT) {
    this._host = (host || DEFAULT_HOST).trim();
    this._port = normalizePort(port);
    this._doConnect();
  }

  _doConnect() {
    this._resetTeleopRamp();
    this._setStatus('connecting');
    if (this._ws) {
      this._ws.onclose = null;
      this._ws.close();
    }
    const ws = new WebSocket(this.wsUrl);
    this._ws = ws;

    ws.onopen = () => {
      this._setStatus('connected');
      this.emitEvent('info', `Connected to AMR Bridge at ${this.hostPort}`);
      clearTimeout(this._reconnectTimer);
    };

    ws.onmessage = (e) => {
      try {
        const data = JSON.parse(e.data);
        if (data?.type === 'lease_conflict') {
          this.emitEvent('warn', data.error || 'Control lease held by another operator.');
          if (data.lease && this._latestTelemetry) {
            this._latestTelemetry = { ...this._latestTelemetry, lease: data.lease };
            this._telemetryCbs.forEach((cb) => cb(this._latestTelemetry));
          }
          return;
        }
        this._handleTelemetry(data);
      } catch (_) { }
    };

    ws.onerror = () => {
      this._resetTeleopRamp();
      this._setStatus('error');
    };

    ws.onclose = (ev) => {
      this._resetTeleopRamp();
      this._setStatus('disconnected');
      if (ev && ev.code === 4403) {
        return;
      }
      if (this._ws !== ws) return;
      // Auto-reconnect after 2 s
      this._reconnectTimer = setTimeout(() => {
        if (this._ws === ws) {
          this._doConnect();
        }
      }, 2000);
    };
  }

  _handleTelemetry(data) {
    this._latestTelemetry = data;
    this._telemetryCbs.forEach(cb => cb(data));

    // Nav state transition detection
    if (data.nav_state && data.nav_state !== this._lastNavState) {
      const prev = this._lastNavState;
      this._lastNavState = data.nav_state;
      if (prev !== null) {
        const level = CRITICAL_NAV_STATES.has(data.nav_state) ? 'critical'
          : WARN_NAV_STATES.has(data.nav_state) ? 'warn'
            : data.nav_state === 'ARRIVED' ? 'success'
              : 'info';
        this.emitEvent(level, `Navigation State: ${data.nav_state} (from ${prev})`);
      }
    }

    // Latched hardware motor fault transitions (/motor_fault)
    const mf = data.motor_fault;
    if (mf && typeof mf === 'object' && mf.fault) {
      const mfKey = `${mf.fault}:${mf.side || ''}:${mf.timestamp || ''}`;
      if (mfKey !== this._lastMotorFaultKey) {
        this._lastMotorFaultKey = mfKey;
        const sideLabel = mf.side ? `${mf.side} wheel` : 'drive motor';
        const dutyLabel = mf.duty_pct != null ? `duty ${mf.duty_pct}%` : 'high duty';
        const durLabel = mf.stall_sec != null ? `for ${mf.stall_sec}s` : '';
        this.emitEvent('critical', `${mf.fault}: ${sideLabel} stalled (${dutyLabel} ${durLabel}). Clear E-STOP to reset.`.replace(/\s+/g, ' '));
      }
    } else if (this._lastMotorFaultKey !== null) {
      this._lastMotorFaultKey = null;
    }

    // Localization mismatch transitions
    const locStatus = data.localization_status;
    if (locStatus?.status && locStatus.status !== this._lastLocStatus) {
      this._lastLocStatus = locStatus.status;
      if (locStatus.status === 'MAP_MISMATCH') {
        this.emitEvent('critical', locStatus.message || 'MAP_MISMATCH: LiDAR scan does not match active map.');
      } else if (locStatus.status === 'VERIFIED') {
        this.emitEvent('success', 'Auto-Localizer verified scan match against active map.');
      }
    }

    // Obstacle alert detection
    if (data.obstacle_alert && data.obstacle_alert !== this._lastAlert) {
      this._lastAlert = data.obstacle_alert;
      this.emitEvent('warn', `Obstacle Alert: ${data.obstacle_alert}`);
    } else if (!data.obstacle_alert && this._lastAlert) {
      this._lastAlert = null;
    }

    // Mission waypoint tracking
    if (data.mission?.current != null && data.mission.current !== this._lastWaypoint) {
      this._lastWaypoint = data.mission.current;
      if (data.mission.total > 0) {
        this.emitEvent('info', `Mission Progress: Waypoint ${data.mission.current} of ${data.mission.total} (${data.mission.goal_node || 'target'})`);
      }
    }
  }

  disconnect() {
    clearTimeout(this._reconnectTimer);
    this._resetTeleopRamp();
    if (this._ws) {
      if (this._ws.readyState === WebSocket.OPEN) {
        try {
          this._ws.send(JSON.stringify({ type: 'cmd_vel', linear: 0, angular: 0 }));
        } catch (_) { }
      }
      this._ws.onclose = null;
      this._ws.close();
    }
    this._setStatus('disconnected');
  }

  _setStatus(s) {
    this._status = s;
    this._statusCbs.forEach(cb => cb(s));
  }

  // ---- Event subscriptions ----

  onTelemetry(cb) { this._telemetryCbs.push(cb); return () => { this._telemetryCbs = this._telemetryCbs.filter(x => x !== cb); }; }
  onStatusChange(cb) { this._statusCbs.push(cb); return () => { this._statusCbs = this._statusCbs.filter(x => x !== cb); }; }
  onEvent(cb) { this._eventCbs.push(cb); return () => { this._eventCbs = this._eventCbs.filter(x => x !== cb); }; }
  getLatestTelemetry() { return this._latestTelemetry; }

  emitEvent(level, message) {
    const evt = {
      id: Date.now() + Math.random().toString(36).substring(2, 6),
      time: new Date().toLocaleTimeString(),
      timestamp: Date.now(),
      level, // 'info' | 'warn' | 'critical' | 'success'
      message,
    };
    this._eventCbs.forEach(cb => cb(evt));
  }

  // ---- REST helpers ----

  async _post(path, body = {}) {
    try {
      const res = await this._fetch(path, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body),
      });
      if (res.status === 409) {
        const data = await res.json().catch(() => ({}));
        if (data?.lease_conflict && data?.error) {
          this.emitEvent('warn', data.error);
        }
      }
      return res.ok;
    } catch (_) { return false; }
  }

  async _postJson(path, body = {}) {
    try {
      const res = await this._fetch(path, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body),
      });
      const data = await res.json().catch(() => ({}));
      if (!res.ok) {
        if (res.status === 409 && data?.lease_conflict && data?.lease && this._latestTelemetry) {
          this._latestTelemetry = { ...this._latestTelemetry, lease: data.lease };
          this._telemetryCbs.forEach((cb) => cb(this._latestTelemetry));
        }
        return {
          ...data,
          ok: false,
          status: res.status,
          error: data?.error || `Request failed (HTTP ${res.status})`,
        };
      }
      return {
        ...data,
        ok: Boolean(data?.ok ?? true),
      };
    } catch (err) {
      return { ok: false, error: err?.message || 'Network error' };
    }
  }

  async _get(path) {
    try {
      const res = await this._fetch(path);
      if (!res.ok) return null;
      return res.json();
    } catch (_) { return null; }
  }

  // ---- Commands ----

  _resetTeleopRamp() {
    if (this._teleopTimer) {
      clearInterval(this._teleopTimer);
      this._teleopTimer = null;
    }
    this._teleopTarget = { linear: 0, angular: 0 };
    this._teleopCur = { linear: 0, angular: 0 };
  }

  _sendBeaconZeroCmdVel() {
    const payload = JSON.stringify({ linear: 0, angular: 0 });
    try {
      if (typeof navigator !== 'undefined' && typeof navigator.sendBeacon === 'function') {
        const blob = new Blob([payload], { type: 'application/json' });
        navigator.sendBeacon(`${this.baseUrl}/api/cmd_vel`, blob);
        return;
      }
    } catch (_) { }
    try {
      fetch(`${this.baseUrl}/api/cmd_vel`, {
        method: 'POST',
        headers: this._clientHeaders({ 'Content-Type': 'application/json' }),
        body: payload,
        keepalive: true,
      }).catch(() => { });
    } catch (_) { }
  }

  _dispatchCmdVelRaw(linear, angular) {
    const lin = Number(linear) || 0;
    const ang = Number(angular) || 0;
    const isZero = Math.abs(lin) < 1e-6 && Math.abs(ang) < 1e-6;
    if (this._ws && this._ws.readyState === WebSocket.OPEN) {
      try {
        this._ws.send(JSON.stringify({ type: 'cmd_vel', linear: lin, angular: ang }));
        return Promise.resolve(true);
      } catch (_) { }
    }
    // Never fall back to delayed HTTP POST for non-zero motion after WS loss.
    if (!isZero) {
      this._resetTeleopRamp();
      return Promise.resolve(false);
    }
    return this._post('/api/cmd_vel', { linear: 0, angular: 0 });
  }

  sendCmdVel(linear, angular, { immediate = false } = {}) {
    const lin = Number(linear) || 0;
    const ang = Number(angular) || 0;
    if (immediate || (Math.abs(lin) < 1e-6 && Math.abs(ang) < 1e-6)) {
      this._resetTeleopRamp();
      return this._dispatchCmdVelRaw(lin, ang);
    }
    return this._dispatchCmdVelRaw(lin, ang);
  }

  setTeleopTarget(linear, angular) {
    const lin = Number(linear) || 0;
    const ang = Number(angular) || 0;
    const isZeroTarget = Math.abs(lin) < 1e-4 && Math.abs(ang) < 1e-4;
    if (isZeroTarget) {
      // Immediate stop on release/zero target — avoid 0.5-0.8s browser ramp-down lag.
      this._resetTeleopRamp();
      this._dispatchCmdVelRaw(0, 0);
      return;
    }
    if (!this._ws || this._ws.readyState !== WebSocket.OPEN) {
      this._resetTeleopRamp();
      return;
    }
    this._teleopTarget = { linear: lin, angular: ang };
    if (!this._teleopTimer) {
      this._stepTeleopRamp();
      if (this._teleopTarget.linear !== 0 || this._teleopTarget.angular !== 0 ||
        this._teleopCur.linear !== 0 || this._teleopCur.angular !== 0) {
        this._teleopTimer = setInterval(() => this._stepTeleopRamp(), 50);
      }
    }
  }

  _stepTeleopRamp() {
    if (!this._ws || this._ws.readyState !== WebSocket.OPEN) {
      this._resetTeleopRamp();
      return;
    }
    const dt = 0.05;
    const stepAxis = (cur, tgt, accel, decel) => {
      const diff = tgt - cur;
      if (Math.abs(diff) <= 1e-4) return tgt;
      const decelNow = (cur * tgt < 0) || (Math.abs(tgt) < Math.abs(cur));
      const maxStep = (decelNow ? decel : accel) * dt;
      if (Math.abs(diff) <= maxStep) return tgt;
      return cur + Math.sign(diff) * maxStep;
    };

    const nextLin = stepAxis(this._teleopCur.linear, this._teleopTarget.linear, 0.90, 2.50);
    const nextAng = stepAxis(this._teleopCur.angular, this._teleopTarget.angular, 2.50, 6.00);
    const changed =
      Math.abs(nextLin - this._teleopCur.linear) > 1e-4 ||
      Math.abs(nextAng - this._teleopCur.angular) > 1e-4;
    this._teleopCur = { linear: nextLin, angular: nextAng };

    const now = Date.now();
    const isZero = Math.abs(nextLin) < 1e-4 && Math.abs(nextAng) < 1e-4;
    const tgtZero = Math.abs(this._teleopTarget.linear) < 1e-4 && Math.abs(this._teleopTarget.angular) < 1e-4;

    if (changed || (!isZero && now - this._teleopLastSentTs >= 95)) {
      this._teleopLastSentTs = now;
      this._dispatchCmdVelRaw(isZero ? 0 : Number(nextLin.toFixed(4)), isZero ? 0 : Number(nextAng.toFixed(4)));
    }

    if (isZero && tgtZero) {
      this._resetTeleopRamp();
    }
  }
  async sendGoal(x, y, yaw = 0) {
    this.emitEvent('info', `Dispatched Single Goal → (${x.toFixed(2)}, ${y.toFixed(2)}) m`);
    const res = await this._postJson('/api/goal', { x, y, yaw });
    if (!res.ok) {
      this.emitEvent('critical', res.error || 'Goal dispatch rejected');
    }
    return Boolean(res.ok);
  }
  async sendStop() {
    this._resetTeleopRamp();
    const ok = await this._post('/api/stop');
    if (ok) {
      this.emitEvent('critical', 'EMERGENCY STOP Triggered');
    } else {
      this.emitEvent('critical', 'Failed to send EMERGENCY STOP command');
    }
    return ok;
  }
  async clearEstop() {
    const ok = await this._post('/api/estop/clear');
    if (ok) {
      this.emitEvent('info', 'E-STOP Cleared — Resuming Operation');
    } else {
      this.emitEvent('warn', 'Failed to clear E-STOP on bridge');
    }
    return ok;
  }
  sendInitialPose(x, y, theta = 0) {
    this.emitEvent('info', `Set AMCL Initial Pose → (${x.toFixed(2)}, ${y.toFixed(2)}) θ=${theta.toFixed(2)}rad`);
    return this._post('/api/initial_pose', { x, y, theta });
  }
  async sendGoalSequence(nodes) {
    this.emitEvent('info', `Dispatched Mission Queue [${nodes.join(' → ')}]`);
    const res = await this._postJson('/api/goal_sequence', { nodes });
    if (!res.ok) {
      this.emitEvent('critical', res.error || 'Mission queue rejected');
    }
    return Boolean(res.ok);
  }
  sendObstacleCmdVel(linear, angular) {
    return this._post('/api/obstacle/cmd_vel', { linear, angular });
  }
  async spawnObstacle(x, y, yaw = 0.0) {
    const res = await this._postJson('/api/obstacle/spawn', { x, y, yaw });
    if (res.ok) {
      this.emitEvent('info', res.msg || `Placed Dynamic Obstacle at (${Number(x).toFixed(2)}, ${Number(y).toFixed(2)})`);
    } else {
      this.emitEvent('warn', `Failed to place Dynamic Obstacle: ${res.error || 'Rejected'}`);
    }
    return res;
  }
  async removeObstacle() {
    const res = await this._postJson('/api/obstacle/remove', {});
    if (res.ok) {
      this.emitEvent('info', res.msg || 'Removed Dynamic Obstacle from simulation');
    } else {
      this.emitEvent('warn', `Failed to remove Dynamic Obstacle: ${res.error || 'Rejected'}`);
    }
    return res;
  }
  getObstacleStatus() {
    return this._get('/api/obstacle/status');
  }

  async getMapImage(mapName = '', clean = true) {
    return this._get(`/api/map?clean=${clean ? 'true' : 'false'}${mapName ? `&map_name=${encodeURIComponent(mapName)}` : ''}`);
  }
  async getMapMetadata(mapName = '') { return this._get(`/api/map/metadata${mapName ? `?map_name=${encodeURIComponent(mapName)}` : ''}`); }
  async getGraphData(mapName = '') { return this._get(`/api/graph${mapName ? `?map_name=${encodeURIComponent(mapName)}` : ''}`); }
  async getStatus() { return this._get('/api/status'); }
  async getMode() { return this._get('/api/mode'); }
  async switchMode(mode, piIp = '') {
    this.emitEvent('info', `Switching bridge mode to ${mode.toUpperCase()}${piIp ? ` (Pi: ${piIp})` : ''}...`);
    try {
      const res = await this._fetch('/api/mode', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ mode, pi_ip: piIp || null }),
      });
      const data = await res.json().catch(() => ({}));
      if (res.ok && data?.ok) {
        if (data.restarting) {
          this.emitEvent('warn', `Bridge restarting in ${data.mode.toUpperCase()} mode — reconnecting automatically...`);
        } else {
          this.emitEvent('success', `Bridge already in ${data.mode.toUpperCase()} mode`);
        }
        return { ok: true, data };
      }
      const errMsg = data?.error || 'Mode switch failed';
      this.emitEvent('critical', errMsg);
      return { ok: false, error: errMsg };
    } catch (err) {
      this.emitEvent('critical', `Mode switch error: ${err.message}`);
      return { ok: false, error: err.message };
    }
  }
  async triggerAutoRelocalization() {
    this.emitEvent('info', 'Requesting zero-prior auto-relocalization...');
    try {
      const res = await this._fetch('/api/localization/auto', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
      });
      const data = await res.json().catch(() => ({}));
      if (res.ok && data?.ok) {
        this.emitEvent('success', data.message || 'Auto-relocalization succeeded!');
        return { ok: true, data };
      }
      const errMsg = data?.error || data?.message || 'Auto-relocalization failed';
      this.emitEvent('warn', errMsg);
      return { ok: false, error: errMsg };
    } catch (err) {
      this.emitEvent('critical', `Auto-relocalization network error: ${err.message}`);
      return { ok: false, error: err.message };
    }
  }
  async getActiveMap() { return this._get('/api/map/active'); }
  async setActiveMap(mapName) { return this._postJson('/api/map/active', { map_name: mapName }); }

  // ---- Mapping Pipeline (Phase 1 & 2A Hardware Coexistence) ----
  async getMappingStatus() { return this._get('/api/mapping/status'); }
  async startMapping(mapName = 'hospital_map', world = 'hospital.world', runExplore = false, headless = true, useRviz = false, options = {}) {
    const payload = {
      map_name: mapName,
      world: world || null,
      run_explore: Boolean(runExplore),
      headless: Boolean(headless),
      use_rviz: Boolean(useRviz),
      auto_start_pi: Boolean(options?.autoStartPi),
      stop_pi_on_stop: Boolean(options?.stopPiOnStop),
    };
    this.emitEvent('info', `Starting mapping pipeline: "${mapName}" (${world ? `world: ${world}, ` : 'hardware, '}explore: ${runExplore ? 'autonomous' : 'manual'})`);
    const res = await this._postJson('/api/mapping/start', payload);
    if (!res.ok) {
      this.emitEvent('critical', res.error || 'Failed to start mapping session');
    }
    return res;
  }
  async stopMapping(options = {}) {
    this.emitEvent('warn', 'Stopped mapping session');
    const body = options?.stopPi !== undefined ? { stop_pi: Boolean(options.stopPi) } : {};
    return this._postJson('/api/mapping/stop', body);
  }
  async redoMapping(options = {}) {
    this.emitEvent('info', 'Reset mapping session (Redo)');
    const body = options?.stopPi !== undefined ? { stop_pi: Boolean(options.stopPi) } : {};
    return this._postJson('/api/mapping/redo', body);
  }
  async launchGui(app = 'rviz', mode = null) {
    this.emitEvent('info', `Launching ${app.toUpperCase()} GUI visualizer...`);
    try {
      const res = await this._fetch('/api/gui/launch', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ app, mode }),
      });
      const data = await res.json().catch(() => ({}));
      if (res.ok && data?.ok) {
        this.emitEvent('success', `${app.toUpperCase()} visualizer window opened.`);
        return { ok: true, data };
      }
      return { ok: false, error: data?.error || `Failed to launch ${app}` };
    } catch (err) {
      return { ok: false, error: err.message };
    }
  }
  async startAutoExplore() {
    this.emitEvent('info', 'Starting autonomous frontier exploration');
    const res = await this._postJson('/api/mapping/explore/start', {});
    if (!res.ok) {
      this.emitEvent('warn', res.error || 'Auto-explore rejected');
    }
    return res;
  }
  async pauseAutoExplore() {
    this.emitEvent('warn', 'Paused autonomous exploration');
    return this._postJson('/api/mapping/explore/pause', {});
  }
  async resumeAutoExplore() {
    this.emitEvent('info', 'Resumed autonomous exploration');
    const res = await this._postJson('/api/mapping/explore/resume', {});
    if (!res.ok) {
      this.emitEvent('warn', res.error || 'Could not resume auto-explore');
    }
    return res;
  }
  async stopAutoExplore() {
    return this._postJson('/api/mapping/explore/stop', {});
  }
  async getLiveMap(clean = false) {
    return this._get(`/api/mapping/live_map?clean=${clean ? 'true' : 'false'}`);
  }

  // ---- Map Verification & Saving (Phase 2) ----
  async getMapVerification() {
    return this._get('/api/mapping/verify');
  }

  async saveMap(mapName) {
    this.emitEvent('info', `Saving and verifying map: "${mapName}"...`);
    try {
      const res = await this._fetch('/api/mapping/save', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ map_name: mapName }),
      });
      const data = await res.json().catch(() => ({}));
      if (res.ok && data?.ok) {
        const piMsg = data.report?.pi_synced ? ' & synced to Pi' : '';
        this.emitEvent('success', `Map "${data.report?.map_name || mapName}" verified & saved${piMsg}!`);
        return { ok: true, report: data.report };
      }
      const errMsg = data?.error || 'Failed to save map';
      this.emitEvent('critical', `Map save failed: ${errMsg}`);
      return { ok: false, error: errMsg };
    } catch (err) {
      this.emitEvent('critical', `Map save error: ${err.message}`);
      return { ok: false, error: err.message };
    }
  }

  async getSavedMaps() {
    return this._get('/api/mapping/saved_maps');
  }

  // ---- Graph Extraction Pipeline (Phase 3) ----
  async extractGraph(options = {}) {
    const mapName = options.map_name || this._latestTelemetry?.active_map || 'warehouse_map';
    this.emitEvent('info', `Running Graph Roadmap Extraction on "${mapName}"...`);
    try {
      const res = await this._fetch('/api/mapping/graph/extract', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(options),
      });
      const data = await res.json().catch(() => ({}));
      if (res.ok && data?.ok) {
        this.emitEvent('success', `Graph roadmap extracted: ${data.report.total_nodes} nodes, ${data.report.total_edges} edges.`);
        return { ok: true, report: data.report };
      }
      const errMsg = data?.error || 'Graph extraction failed';
      this.emitEvent('critical', `Extraction error: ${errMsg}`);
      return { ok: false, error: errMsg };
    } catch (err) {
      this.emitEvent('critical', `Extraction network error: ${err.message}`);
      return { ok: false, error: err.message };
    }
  }

  async getLatestGraph(mapName = '') {
    return this._get(`/api/mapping/graph/latest?map_name=${encodeURIComponent(mapName)}`);
  }

  // ---- Graph Verification Pipeline (Phase 4) ----
  async verifyGraph(mapName = '') {
    this.emitEvent('info', `Running Graph Verification Audit on "${mapName || 'active roadmap'}"...`);
    try {
      const res = await this._get(`/api/mapping/graph/verify?map_name=${encodeURIComponent(mapName)}`);
      if (res?.ok) {
        this.emitEvent('success', `Graph roadmap verified: status ${res.status} (${res.metrics?.connectivity_pct}% connected).`);
      }
      return res;
    } catch (err) {
      this.emitEvent('critical', `Graph verification error: ${err.message}`);
      return { ok: false, error: err.message };
    }
  }

  async planRoute(startNode, goalNode, mapName = '') {
    this.emitEvent('info', `Planning A*/Dijkstra route probe: ${startNode} ➔ ${goalNode}...`);
    try {
      const res = await this._fetch('/api/mapping/graph/plan_route', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ start_node: startNode, goal_node: goalNode, map_name: mapName }),
      });
      const data = await res.json().catch(() => ({}));
      if (res.ok && data?.ok) {
        this.emitEvent('success', `Route verified: ${data.total_distance_m}m in ${data.hop_count} hops.`);
        return { ok: true, route: data };
      }
      const errMsg = data?.error || 'Route planning failed';
      this.emitEvent('warn', `Routing probe notice: ${errMsg}`);
      return { ok: false, error: errMsg };
    } catch (err) {
      this.emitEvent('critical', `Routing network error: ${err.message}`);
      return { ok: false, error: err.message };
    }
  }

  // ---- Phase 5: Name Places / Nodes Pipeline ----
  async getNamedPlaces(mapName = '') {
    return this._get(`/api/mapping/places?map_name=${encodeURIComponent(mapName)}`);
  }

  async saveNamedPlaces(places, mapName = '') {
    this.emitEvent('info', `Saving ${places.length} named places to roadmap...`);
    try {
      const res = await this._fetch('/api/mapping/places/save', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ map_name: mapName, places }),
      });
      const data = await res.json().catch(() => ({}));
      if (res.ok && data?.ok) {
        this.emitEvent('success', `Saved ${data.count} places to roadmap JSON & files!`);
        return { ok: true, data };
      }
      const errMsg = data?.error || 'Failed to save named places';
      this.emitEvent('critical', `Places save error: ${errMsg}`);
      return { ok: false, error: errMsg };
    } catch (err) {
      this.emitEvent('critical', `Network error saving places: ${err.message}`);
      return { ok: false, error: err.message };
    }
  }

  async getDefaultPlaceTemplates(mapName = '') {
    try {
      const res = await this._fetch(`/api/mapping/places/default_templates?map_name=${encodeURIComponent(mapName)}`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
      });
      const data = await res.json().catch(() => ({}));
      if (res.ok && data?.ok) {
        return { ok: true, templates: data.templates };
      }
      return { ok: false, error: data?.error || 'Failed to generate templates' };
    } catch (err) {
      return { ok: false, error: err.message };
    }
  }

  async deleteNamedPlace(placeId, mapName = '') {
    try {
      const res = await this._fetch(`/api/mapping/places/${encodeURIComponent(placeId)}?map_name=${encodeURIComponent(mapName)}`, {
        method: 'DELETE',
      });
      const data = await res.json().catch(() => ({}));
      if (res.ok && data?.ok) {
        this.emitEvent('warn', `Removed place "${placeId}"`);
        return { ok: true, data };
      }
      return { ok: false, error: data?.error || 'Failed to delete place' };
    } catch (err) {
      return { ok: false, error: err.message };
    }
  }

  // ---- Phase 6: Navigation Using Place Names ----

  async dispatchPlace(place, mapName = '') {
    this.emitEvent('info', `Dispatching AMR to place "${place.name}" [Node ${place.node_id}]`);
    try {
      const res = await this._fetch('/api/mapping/navigation/dispatch_place', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          place_id: place.id,
          place_name: place.name,
          node_id: place.node_id,
          x: place.x,
          y: place.y,
          yaw: place.theta || 0,
          map_name: mapName,
        }),
      });
      const data = await res.json().catch(() => ({}));
      if (res.ok && data?.ok) {
        this.emitEvent('success', `Navigation active: En route to "${place.name}"`);
        return { ok: true, data };
      }
      return { ok: false, error: data?.error || 'Failed to dispatch navigation' };
    } catch (err) {
      return { ok: false, error: err.message };
    }
  }

  async dispatchPlaceSequence(places, mapName = '') {
    const names = places.map((p) => p.name).join(' ➔ ');
    this.emitEvent('info', `Dispatching multi-stop mission [${names}]`);
    try {
      const res = await this._fetch('/api/mapping/navigation/dispatch_sequence', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          places: places.map((p) => ({
            place_id: p.id,
            place_name: p.name,
            node_id: p.node_id,
            x: p.x,
            y: p.y,
            yaw: p.theta || 0,
          })),
          map_name: mapName,
        }),
      });
      const data = await res.json().catch(() => ({}));
      if (res.ok && data?.ok) {
        this.emitEvent('success', `Multi-stop mission active: ${places.length} stops`);
        return { ok: true, data };
      }
      return { ok: false, error: data?.error || 'Failed to dispatch sequence' };
    } catch (err) {
      return { ok: false, error: err.message };
    }
  }

  async cancelPlaceNavigation() {
    this.emitEvent('warn', 'Cancelled active place navigation');
    try {
      const res = await this._fetch('/api/mapping/navigation/cancel', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
      });
      return await res.json().catch(() => ({ ok: true }));
    } catch (err) {
      return { ok: false, error: err.message };
    }
  }

  async getNavigationStatus() {
    return this._get('/api/mapping/navigation/status');
  }

  // ---- Full Navigation System Lifecycle (1-Click Start/Stop) ----

  async startNavigationSystem(mapName = '', world = '', options = {}) {
    const autoStartPi = Boolean(options?.autoStartPi);
    const stopPiOnStop = Boolean(options?.stopPiOnStop);
    this.emitEvent('info', `Starting autonomous navigation stack on map "${mapName}"...`);
    try {
      const res = await this._fetch('/api/system/start', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          map_name: mapName,
          world: world || null,
          auto_start_pi: autoStartPi,
          stop_pi_on_stop: stopPiOnStop,
        }),
      });
      const data = await res.json().catch(() => ({}));
      if (res.ok && data?.ok) {
        this.emitEvent('success', `Navigation stack launch initiated for "${mapName}"`);
        return { ok: true, data };
      }
      const errMsg = data?.error || 'Failed to start navigation system';
      this.emitEvent('critical', errMsg);
      return { ok: false, error: errMsg };
    } catch (err) {
      this.emitEvent('critical', `Network error starting system: ${err.message}`);
      return { ok: false, error: err.message };
    }
  }

  async stopNavigationSystem(options = {}) {
    this.emitEvent('warn', 'Stopping autonomous navigation stack...');
    try {
      const payload = options?.stopPi !== undefined ? { stop_pi: Boolean(options.stopPi) } : {};
      const res = await this._fetch('/api/system/stop', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload),
      });
      const data = await res.json().catch(() => ({}));
      if (res.ok && data?.ok) {
        this.emitEvent(
          'info',
          data?.pi_stopped
            ? 'Navigation stack and Pi hardware stack stopped cleanly.'
            : 'Navigation stack stopped successfully.'
        );
        return { ok: true, data };
      }
      return { ok: false, error: data?.error || 'Failed to stop navigation system' };
    } catch (err) {
      return { ok: false, error: err.message };
    }
  }

  async getSystemStatus() {
    return this._get('/api/system/status');
  }

  // ---- Optional Raspberry Pi SSH Hardware Bringup ----

  async getPiStatus(force = true) {
    return this._get(`/api/hardware/pi/status?force=${force ? 'true' : 'false'}`);
  }

  async startPiHardware() {
    this.emitEvent('info', 'Starting ./scripts/hardware/start_hardware.sh on Raspberry Pi via SSH...');
    const res = await this._postJson('/api/hardware/pi/start', {});
    if (res.ok) {
      this.emitEvent('success', res.message || 'Pi hardware bringup started via SSH.');
    } else {
      this.emitEvent('critical', res.error || 'Failed to start Pi hardware stack');
    }
    return res;
  }

  async stopPiHardware() {
    this.emitEvent('warn', 'Stopping Raspberry Pi hardware stack via SSH...');
    const res = await this._postJson('/api/hardware/pi/stop', {});
    if (res.ok) {
      this.emitEvent('info', res.message || 'Pi hardware stack stopped.');
    } else {
      this.emitEvent('critical', res.error || 'Failed to stop Pi hardware stack');
    }
    return res;
  }

  async getPiLogs(lines = 50) {
    return this._get(`/api/hardware/pi/logs?lines=${Number(lines) || 50}`);
  }
}

const bridge = new AmrBridgeService();
export default bridge;

