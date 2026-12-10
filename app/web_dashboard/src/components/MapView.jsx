import { useState, useEffect, useRef, useCallback, useMemo } from 'react';
import bridge from '../services/amrBridge';

// ── Map constants (warehouse_map.yaml calibration) ──────────────────────────
const DEFAULT_MAP_RES = 0.05;
const DEFAULT_ORIGIN_X = -7.397;
const DEFAULT_ORIGIN_Y = -6.596;
const MAP_WIDTH_PX = 329;
const MAP_HEIGHT_PX = 275;

// Breadcrumb trail settings
const TRAIL_MAX_POINTS = 120;   // ~24 s at 5 Hz
const TRAIL_MIN_DIST = 0.05;  // metres — min movement before adding a crumb

// LERP smoothing: lower = smoother but slower response; 0.18 @ 60fps ≈ 100ms settle
const LERP_FACTOR = 0.18;

/**
 * Transforms the high-tech dark floorplan into a clinical light blueprint in-memory.
 * Translates walkable rooms/corridors to pure crisp white,
 * perimeter padding to architectural ice-blue slate,
 * and cyan walls/furniture to crisp deep obsidian navy (#0f172a).
 */
function createLightMapCanvas(image, mapName = '', mode = 'sim') {
  if (!image) return null;
  const w = image.naturalWidth || image.width;
  const h = image.naturalHeight || image.height;
  if (!w || !h) return null;

  try {
    const canvas = document.createElement('canvas');
    canvas.width = w;
    canvas.height = h;
    const ctx = canvas.getContext('2d');
    ctx.drawImage(image, 0, 0);

    // If active map is hospital_map, the map image already has light free space and dark obstacles.
    // Return untouched canvas immediately to prevent double-inverting backwards into dark floor!
    if (mapName === 'hospital_map') {
      return canvas;
    }

    const imgData = ctx.getImageData(0, 0, w, h);
    const d = imgData.data;
    const len = d.length;

    // Detect if image is already formatted as a light map (e.g. clean white floor [255, 255, 255])
    // or a grayscale ROS PGM export ([254,254,254] free, [205,205,205] unknown, [0,0,0] wall).
    let whiteCount = 0;
    let grayCount = 0;
    let lightGrayCount = 0;
    let totalSamples = 0;
    const step = Math.max(4, Math.floor(len / 1000) * 4);
    for (let i = 0; i < len; i += step) {
      const r = d[i];
      const g = d[i + 1];
      const b = d[i + 2];
      totalSamples++;
      if (r > 240 && g > 240 && b > 240) whiteCount++;
      if (Math.abs(r - g) <= 2 && Math.abs(g - b) <= 2) {
        grayCount++;
        if (r >= 180) lightGrayCount++;
      }
    }
    const isGrayscalePgm = totalSamples > 0 && (grayCount / totalSamples) > 0.9 && (
      mode === 'hardware' || (lightGrayCount / totalSamples) > 0.25
    );
    // Preserve light maps & hardware/grayscale PGM exports cleanly without inverting even if white <= 15%
    if (totalSamples > 0 && ((whiteCount / totalSamples) > 0.15 || isGrayscalePgm)) {
      return canvas;
    }

    for (let i = 0; i < len; i += 4) {
      const a = d[i + 3];
      if (a === 0) continue;

      const r = d[i];
      const g = d[i + 1];
      const b = d[i + 2];

      // 1. Walls and Obstacles (Cyan [0, 212, 255] or bright lines in dark maps)
      const isCyanWall = (g > 120 && b > 150 && r < 125);
      const isBrightWall = (r > 175 && g > 175 && b > 175);

      if (isCyanWall || isBrightWall) {
        // Deep obsidian navy (#0f172a) for crisp architectural walls and furniture
        d[i] = 15;
        d[i + 1] = 23;
        d[i + 2] = 42;
      }
      // 2. Walkable Interior Floor (Dark interior space [12, 16, 28] or [8, 12, 22])
      else if (r < 32 && g < 36 && b < 52) {
        // Pure clean white (#ffffff) for all rooms, corridors, and doorways
        d[i] = 255;
        d[i + 1] = 255;
        d[i + 2] = 255;
      }
      // 3. Exterior Perimeter / Non-walkable background ([26, 32, 46])
      else if (r >= 20 && r <= 65 && g >= 24 && g <= 70 && b >= 34 && b <= 85) {
        // Soft architectural blueprint ice-blue (#e2eaf4) to seamlessly match light dashboard
        d[i] = 226;
        d[i + 1] = 234;
        d[i + 2] = 244;
      }
      // 4. Any other pixels (generic fallback)
      else {
        const lum = 0.299 * r + 0.587 * g + 0.114 * b;
        if (lum < 75) {
          d[i] = 255;
          d[i + 1] = 255;
          d[i + 2] = 255;
        } else if (lum > 170) {
          d[i] = 15;
          d[i + 1] = 23;
          d[i + 2] = 42;
        }
      }
    }

    ctx.putImageData(imgData, 0, 0);
    return canvas;
  } catch (err) {
    console.warn('createLightMapCanvas error:', err);
    return null;
  }
}

const NAV_STATE_COLORS = {
  NAVIGATING: '#00ff9d',
  PLANNING: '#3b82f6',
  DETOURING: '#06b6d4',
  RE_ROUTING: '#38bdf8',
  RECOVERY: '#a855f7',
  RECOVERING: '#a855f7',
  YIELDING: '#ff8c00',
  PREEMPTED: '#f59e0b',
  ARRIVED: '#ffd700',
  WHEEL_SLIP: '#f59e0b',
  OBSTACLE_BLOCKED: '#ff3355',
  MAP_MISMATCH: '#ff3355',
  MOTOR_STALL: '#ff3355',
  ESTOP: '#ff3355',
  CANCELLED: '#64748b',
  IDLE: '#4a5580',
};

function resolveNavState(t) {
  if (!t) return 'IDLE';
  if (t.estop_active || t.nav_state === 'ESTOP') return 'ESTOP';
  if (t.motor_fault && typeof t.motor_fault === 'object' && t.motor_fault.fault === 'MOTOR_STALL') {
    return 'MOTOR_STALL';
  }
  return t.nav_state || 'IDLE';
}

export default function MapView({ telemetry, selectedNodes = [], onSelectNode, activeMap = 'hospital_map', theme = 'dark', mode = 'sim' }) {
  const canvasRef = useRef(null);
  const containerRef = useRef(null);

  // ── Map state ─────────────────────────────────────────────────────────────
  const [meta, setMeta] = useState({
    resolution: DEFAULT_MAP_RES,
    origin_x: DEFAULT_ORIGIN_X,
    origin_y: DEFAULT_ORIGIN_Y,
    width: MAP_WIDTH_PX,
    height: MAP_HEIGHT_PX,
  });
  const [graphNodes, setGraphNodes] = useState([]);
  const [graphEdges, setGraphEdges] = useState([]);
  const [mapImage, setMapImage] = useState(null);
  const [lightMapCanvas, setLightMapCanvas] = useState(null);

  // ── Viewport (pan & zoom) ─────────────────────────────────────────────────
  const [zoom, setZoom] = useState(1.8);
  const [pan, setPan] = useState({ x: 0, y: 0 });
  const panRef = useRef({ x: 0, y: 0 });
  const isDraggingRef = useRef(false);
  const dragStartRef = useRef({ x: 0, y: 0 });
  const panStartRef = useRef({ x: 0, y: 0 });

  // ── UI layer toggles ──────────────────────────────────────────────────────
  const [showPlaces, setShowPlaces] = useState(true);
  const [showGraph, setShowGraph] = useState(false);
  const [showPath, setShowPath] = useState(true);
  const [showTrail, setShowTrail] = useState(true);
  const [showScan, setShowScan] = useState(mode === 'hardware');
  const [autoFollow, setAutoFollow] = useState(false);
  const [showObstacle, setShowObstacle] = useState(true);
  const [isDropObstacleMode, setIsDropObstacleMode] = useState(false);
  const [isSetPoseMode, setIsSetPoseMode] = useState(false);
  const [isRelocalizing, setIsRelocalizing] = useState(false);
  const setPoseDragRef = useRef(null);
  const suppressNextClickRef = useRef(false);
  const telemetryRef = useRef(telemetry);
  telemetryRef.current = telemetry;
  const cursorWorldRef = useRef(null);

  useEffect(() => {
    if (mode === 'hardware') {
      setShowScan(true);
      setIsDropObstacleMode(false);
    }
  }, [mode]);

  const computeFitZoom = useCallback((wPx, hPx) => {
    const el = containerRef.current;
    const cw = el?.clientWidth || 720;
    const ch = el?.clientHeight || 500;
    if (!wPx || !hPx) return 1.8;
    const fit = Math.min((cw * 0.78) / wPx, (ch * 0.78) / hPx);
    return Math.min(8.5, Math.max(1.5, Number(fit.toFixed(2))));
  }, []);

  // ── Interaction state ─────────────────────────────────────────────────────
  const [namedPlaces, setNamedPlaces] = useState([]);
  const [hoveredPlace, setHoveredPlace] = useState(null);
  const [hoveredNode, setHoveredNode] = useState(null);
  const hoveredPlaceRef = useRef(null);
  hoveredPlaceRef.current = hoveredPlace;
  const hoveredNodeRef = useRef(null);
  hoveredNodeRef.current = hoveredNode;
  const [cursorWorld, setCursorWorld] = useState(null);
  const [goalFeedback, setGoalFeedback] = useState(null);
  const [lastGoal, setLastGoal] = useState(null);

  // External trigger for dropping obstacle (e.g. from control panel)
  useEffect(() => {
    const handleTriggerDrop = () => {
      setIsDropObstacleMode(true);
      setGoalFeedback('Click anywhere on map to drop dynamic obstacle (ESC to cancel)');
    };
    const handleEsc = (e) => {
      if (e.key === 'Escape') {
        setIsDropObstacleMode(false);
        setIsSetPoseMode(false);
        setPoseDragRef.current = null;
      }
    };
    window.addEventListener('amr-trigger-drop-obstacle', handleTriggerDrop);
    window.addEventListener('keydown', handleEsc);
    return () => {
      window.removeEventListener('amr-trigger-drop-obstacle', handleTriggerDrop);
      window.removeEventListener('keydown', handleEsc);
    };
  }, []);

  // ── Smoothed robot pose (LERP target) ─────────────────────────────────────
  // Stored in a ref so the 60fps render loop reads the latest without re-renders
  const smoothPoseRef = useRef({ x: 0, y: 0, yaw: 0 });
  const rawPoseRef = useRef({ x: 0, y: 0, yaw: 0 });

  // ── Breadcrumb trail ──────────────────────────────────────────────────────
  const trailRef = useRef([]); // [{ px, py }, …] in map-pixel coords

  // ── Pulsing goal animation ────────────────────────────────────────────────
  const pulseRef = useRef(0); // incremented each frame

  // ── Auto-follow pan ref (mutated by render loop, synced on toggle/drag end)
  const autoFollowPanRef = useRef(null);
  const prevNavStateRef = useRef(null);
  const graphCacheRef = useRef({ key: null, canvas: null });
  const selectedNodesRef = useRef(selectedNodes);
  selectedNodesRef.current = selectedNodes;

  const graphNodeById = useMemo(() => {
    const map = new Map();
    for (const n of graphNodes) {
      map.set(n.id, n);
    }
    return map;
  }, [graphNodes]);

  // Clear pulsed goal marker when goal reaches terminal state
  useEffect(() => {
    const st = resolveNavState(telemetry);
    const prev = prevNavStateRef.current;
    prevNavStateRef.current = st;
    if (!st || st === prev) return;
    if (st === 'ARRIVED' || st === 'IDLE' || st === 'CANCELLED' || st === 'PREEMPTED' || st === 'ESTOP') {
      setLastGoal(null);
    }
  }, [telemetry?.nav_state, telemetry?.estop_active, telemetry?.motor_fault]);

  // Sync React pan state when autoFollow turns off
  useEffect(() => {
    if (!autoFollow) {
      setPan({ ...panRef.current });
    }
  }, [autoFollow]);

  // ─────────────────────────────────────────────────────────────────────────
  // 1. Load metadata, graph & places when activeMap changes (preserve on theme switch)
  // ─────────────────────────────────────────────────────────────────────────
  useEffect(() => {
    let mounted = true;
    trailRef.current = []; // Reset trail so it doesn't carry old coordinates
    smoothPoseRef.current = { x: 0, y: 0, yaw: 0 };
    rawPoseRef.current = { x: 0, y: 0, yaw: 0 };
    graphCacheRef.current = { key: null, canvas: null };
    setLastGoal(null);

    bridge.getMapMetadata(activeMap).then((data) => {
      if (data && mounted) {
        const nextMeta = {
          resolution: data.resolution || DEFAULT_MAP_RES,
          origin_x: data.origin_x ?? (activeMap === 'hospital_map' ? -8.50 : DEFAULT_ORIGIN_X),
          origin_y: data.origin_y ?? (activeMap === 'hospital_map' ? -6.50 : DEFAULT_ORIGIN_Y),
          width: data.width || (activeMap === 'hospital_map' ? 340 : MAP_WIDTH_PX),
          height: data.height || (activeMap === 'hospital_map' ? 260 : MAP_HEIGHT_PX),
        };
        setMeta(nextMeta);
        setZoom(computeFitZoom(nextMeta.width, nextMeta.height));
        panRef.current = { x: 0, y: 0 };
        setPan({ x: 0, y: 0 });
      }
    });

    bridge.getGraphData(activeMap).then((data) => {
      if (mounted) {
        setGraphNodes(data?.nodes || []);
        setGraphEdges(data?.edges || []);
        graphCacheRef.current = { key: null, canvas: null };
      }
    });

    bridge.getNamedPlaces(activeMap).then((res) => {
      if (mounted) {
        setNamedPlaces(res?.ok && Array.isArray(res.places) ? res.places : []);
      }
    });

    return () => { mounted = false; };
  }, [activeMap, computeFitZoom]);

  // Reload only the base map image when activeMap or theme changes
  useEffect(() => {
    let mounted = true;
    const img = new Image();
    img.crossOrigin = 'anonymous';
    img.onload = () => { if (mounted) setMapImage(img); };
    img.onerror = () => {
      bridge.getMapImage(activeMap).then((res) => {
        if (res?.image && mounted) {
          const fb = new Image();
          fb.onload = () => mounted && setMapImage(fb);
          fb.src = `data:image/jpeg;base64,${res.image}`;
        }
      });
    };
    img.src = bridge.getRawMapUrl(activeMap, theme);

    return () => { mounted = false; };
  }, [activeMap, theme]);

  // Generate high-resolution clinical light theme floorplan canvas in-memory
  useEffect(() => {
    if (!mapImage) {
      setLightMapCanvas(null);
      return;
    }
    const canvas = createLightMapCanvas(mapImage, activeMap, mode);
    setLightMapCanvas(canvas);
  }, [mapImage, activeMap, mode]);

  // Synchronize namedPlaces live whenever a place is created, renamed, or deleted
  useEffect(() => {
    const handlePlacesUpdated = (e) => {
      const targetMap = e.detail?.mapName || activeMap;
      if (targetMap === activeMap) {
        if (Array.isArray(e.detail?.places)) {
          setNamedPlaces(e.detail.places);
        } else {
          bridge.getNamedPlaces(activeMap).then((res) => {
            if (res?.ok && Array.isArray(res.places)) {
              setNamedPlaces(res.places);
            }
          });
        }
      }
    };
    const handleShowGraphNodes = () => {
      setShowGraph(true);
    };
    window.addEventListener('amr-places-updated', handlePlacesUpdated);
    window.addEventListener('amr-show-graph-nodes', handleShowGraphNodes);
    return () => {
      window.removeEventListener('amr-places-updated', handlePlacesUpdated);
      window.removeEventListener('amr-show-graph-nodes', handleShowGraphNodes);
    };
  }, [activeMap]);

  // ─────────────────────────────────────────────────────────────────────────
  // 2. Track raw telemetry pose → trail & smooth pose ref
  // ─────────────────────────────────────────────────────────────────────────
  useEffect(() => {
    if (!telemetry?.pose) return;
    const { x, y, yaw } = telemetry.pose;

    // If pose jumps by > 1.5m (simulation restart, AMCL relocalization, or initial spawn), snap immediately
    if (Math.hypot(x - smoothPoseRef.current.x, y - smoothPoseRef.current.y) > 1.5) {
      smoothPoseRef.current = { x, y, yaw };
      trailRef.current = [];
    } else if (rawPoseRef.current.x === 0 && rawPoseRef.current.y === 0) {
      smoothPoseRef.current = { x, y, yaw };
    }
    rawPoseRef.current = { x, y, yaw };

    // Add breadcrumb if robot moved far enough
    const res = meta.resolution || DEFAULT_MAP_RES;
    const ox = meta.origin_x ?? DEFAULT_ORIGIN_X;
    const oy = meta.origin_y ?? DEFAULT_ORIGIN_Y;
    const ht = meta.height || MAP_HEIGHT_PX;
    const px = (x - ox) / res;
    const py = ht - (y - oy) / res;

    const trail = trailRef.current;
    const last = trail[trail.length - 1];
    if (!last || Math.hypot(px - last.px, py - last.py) >= TRAIL_MIN_DIST / res) {
      trail.push({ px, py });
      if (trail.length > TRAIL_MAX_POINTS) trail.shift();
    }
  }, [telemetry, meta]);

  // ─────────────────────────────────────────────────────────────────────────
  // Coordinate helpers
  // ─────────────────────────────────────────────────────────────────────────
  const worldToPixel = useCallback(
    (wx, wy) => ({
      px: (wx - meta.origin_x) / meta.resolution,
      py: meta.height - (wy - meta.origin_y) / meta.resolution,
    }),
    [meta]
  );

  const screenToWorld = useCallback(
    (sx, sy, canvas) => {
      if (!canvas) return null;
      const rect = canvas.getBoundingClientRect();
      const centerOffsetX = canvas.clientWidth / 2 + panRef.current.x;
      const centerOffsetY = canvas.clientHeight / 2 + panRef.current.y;
      const px = (sx - rect.left - centerOffsetX) / zoom + meta.width / 2;
      const py = (sy - rect.top - centerOffsetY) / zoom + meta.height / 2;
      return {
        wx: meta.origin_x + px * meta.resolution,
        wy: meta.origin_y + (meta.height - py) * meta.resolution,
        px, py,
      };
    },
    [meta, zoom]
  );

  // ─────────────────────────────────────────────────────────────────────────
  // 3. 60 FPS Render Loop
  // ─────────────────────────────────────────────────────────────────────────
  useEffect(() => {
    let animId;
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');

    const render = () => {
      const dpr = window.devicePixelRatio || 1;
      const w = canvas.clientWidth;
      const h = canvas.clientHeight;

      if (canvas.width !== w * dpr || canvas.height !== h * dpr) {
        canvas.width = w * dpr;
        canvas.height = h * dpr;
      }

      ctx.save();
      ctx.scale(dpr, dpr);
      const currentTheme = theme || (typeof document !== 'undefined' && document.documentElement.getAttribute('data-theme')) || 'dark';
      const isLight = currentTheme === 'light';
      ctx.fillStyle = isLight ? '#e2eaf4' : '#080c16';
      ctx.fillRect(0, 0, w, h);

      // ── LERP smooth pose ────────────────────────────────────────────────
      const raw = rawPoseRef.current;
      const sp = smoothPoseRef.current;

      sp.x += (raw.x - sp.x) * LERP_FACTOR;
      sp.y += (raw.y - sp.y) * LERP_FACTOR;
      // Yaw LERP with angle wrapping
      let dyaw = raw.yaw - sp.yaw;
      if (dyaw > Math.PI) dyaw -= 2 * Math.PI;
      if (dyaw < -Math.PI) dyaw += 2 * Math.PI;
      sp.yaw += dyaw * LERP_FACTOR;

      const { px: rx, py: ry } = worldToPixel(sp.x, sp.y);

      // ── Auto-follow: adjust panRef so robot stays centred (zero React re-renders)
      if (autoFollow) {
        // Where robot is in screen space (before pan applied)
        const targetPanX = -(rx - meta.width / 2) * zoom;
        const targetPanY = -(ry - meta.height / 2) * zoom;
        // Smooth follow pan
        if (autoFollowPanRef.current === null) {
          autoFollowPanRef.current = { x: targetPanX, y: targetPanY };
        }
        const fp = autoFollowPanRef.current;
        fp.x += (targetPanX - fp.x) * 0.05;
        fp.y += (targetPanY - fp.y) * 0.05;
        panRef.current.x = fp.x;
        panRef.current.y = fp.y;
      } else {
        autoFollowPanRef.current = null;
      }

      // ── Apply pan & zoom ────────────────────────────────────────────────
      ctx.translate(w / 2 + panRef.current.x, h / 2 + panRef.current.y);
      ctx.scale(zoom, zoom);
      ctx.translate(-meta.width / 2, -meta.height / 2);

      const isWhiteFloor = isLight || activeMap === 'hospital_map';

      // ── Layer 1: Base Map Image ─────────────────────────────────────────
      const activeDrawable = (isLight && lightMapCanvas) ? lightMapCanvas : mapImage;

      if (activeDrawable) {
        if (isLight && !lightMapCanvas && activeMap !== 'hospital_map') {
          // Hardware canvas filter fallback if offscreen canvas was delayed
          ctx.filter = 'invert(0.92) hue-rotate(180deg)';
          ctx.drawImage(activeDrawable, 0, 0, meta.width, meta.height);
          ctx.filter = 'none';
        } else {
          ctx.drawImage(activeDrawable, 0, 0, meta.width, meta.height);
        }
      } else {
        // Grid placeholder
        ctx.fillStyle = isWhiteFloor ? '#f1f5fa' : '#0b0f19';
        ctx.fillRect(0, 0, meta.width, meta.height);
        ctx.strokeStyle = isWhiteFloor ? '#cbdced' : '#1a2035';
        ctx.lineWidth = 0.5;
        const gridPx = 1 / meta.resolution; // 1 m grid
        for (let gx = 0; gx < meta.width; gx += gridPx) {
          ctx.beginPath(); ctx.moveTo(gx, 0); ctx.lineTo(gx, meta.height); ctx.stroke();
        }
        for (let gy = 0; gy < meta.height; gy += gridPx) {
          ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(meta.width, gy); ctx.stroke();
        }
      }

      const curTelemetry = telemetryRef.current;
      const curCursorWorld = cursorWorldRef.current;
      const curHoveredNode = hoveredNodeRef.current;
      const curHoveredPlace = hoveredPlaceRef.current;

      // ── Layer 2: Topological Graph Nodes & Edges (HiDPI Offscreen Cached) ──
      if (showGraph && graphNodes.length > 0) {
        const denseScale = graphNodes.length > 800 ? 0.85 : 1.0;
        const zoomBucket = Math.max(0.5, Math.round(zoom * 4) / 4);
        const dprBucket = Math.max(1, Math.round(dpr * 2) / 2);
        const baseR = Math.min(1.05, (4.8 * denseScale) / zoomBucket);
        const hoverR = Math.min(1.8, 6.4 / zoom);
        const selR = Math.min(2.2, 7.2 / zoom);
        const cacheKey = `${activeMap}|${isWhiteFloor ? 'light' : 'dark'}|${graphNodes.length}|${graphEdges.length}|${zoomBucket}|${dprBucket}|${meta.width}x${meta.height}`;

        if (graphCacheRef.current.key !== cacheKey || !graphCacheRef.current.canvas) {
          const maxDim = 4096;
          const mapW = Math.max(1, meta.width || MAP_WIDTH_PX);
          const mapH = Math.max(1, meta.height || MAP_HEIGHT_PX);
          const cacheScale = Math.max(1, Math.min(16, zoomBucket * dprBucket, maxDim / Math.max(mapW, mapH)));
          const offCanvas = graphCacheRef.current.canvas || document.createElement('canvas');
          offCanvas.width = Math.max(1, Math.round(mapW * cacheScale));
          offCanvas.height = Math.max(1, Math.round(mapH * cacheScale));
          const offCtx = offCanvas.getContext('2d');
          offCtx.setTransform(cacheScale, 0, 0, cacheScale, 0, 0);
          offCtx.clearRect(0, 0, mapW, mapH);

          // Static edges batched into local links + ultra-subtle long diagonal chords (deduped undirected)
          if (graphEdges.length > 0) {
            const seenEdges = new Set();
            const localSegs = [];
            const chordSegs = [];
            for (let i = 0; i < graphEdges.length; i++) {
              const e = graphEdges[i];
              const edgeKey = e.from < e.to ? `${e.from}|${e.to}` : `${e.to}|${e.from}`;
              if (seenEdges.has(edgeKey)) continue;
              seenEdges.add(edgeKey);
              const a = graphNodeById.get(e.from);
              const b = graphNodeById.get(e.to);
              if (!a || !b) continue;
              const ax = a.px != null ? a.px : worldToPixel(a.x, a.y).px;
              const ay = a.py != null ? a.py : worldToPixel(a.x, a.y).py;
              const bx = b.px != null ? b.px : worldToPixel(b.x, b.y).px;
              const by = b.py != null ? b.py : worldToPixel(b.x, b.y).py;
              const distM = e.base_cost != null ? e.base_cost : Math.hypot(b.x - a.x, b.y - a.y);
              if (distM > 0.55) {
                chordSegs.push(ax, ay, bx, by);
              } else {
                localSegs.push(ax, ay, bx, by);
              }
            }

            if (chordSegs.length > 0) {
              offCtx.beginPath();
              for (let i = 0; i < chordSegs.length; i += 4) {
                offCtx.moveTo(chordSegs[i], chordSegs[i + 1]);
                offCtx.lineTo(chordSegs[i + 2], chordSegs[i + 3]);
              }
              offCtx.strokeStyle = isWhiteFloor ? 'rgba(2, 132, 199, 0.05)' : 'rgba(0, 212, 255, 0.035)';
              offCtx.lineWidth = Math.min(0.18, 0.65 / zoomBucket);
              offCtx.stroke();
            }

            if (localSegs.length > 0) {
              offCtx.beginPath();
              for (let i = 0; i < localSegs.length; i += 4) {
                offCtx.moveTo(localSegs[i], localSegs[i + 1]);
                offCtx.lineTo(localSegs[i + 2], localSegs[i + 3]);
              }
              offCtx.strokeStyle = isWhiteFloor ? 'rgba(2, 132, 199, 0.14)' : 'rgba(0, 212, 255, 0.10)';
              offCtx.lineWidth = Math.min(0.28, 0.90 / zoomBucket);
              offCtx.stroke();
            }
          }

          // Static nodes batched cleanly with crisp HiDPI rim
          offCtx.beginPath();
          for (let i = 0; i < graphNodes.length; i++) {
            const n = graphNodes[i];
            const npx = n.px != null ? n.px : worldToPixel(n.x, n.y).px;
            const npy = n.py != null ? n.py : worldToPixel(n.x, n.y).py;
            offCtx.moveTo(npx + baseR, npy);
            offCtx.arc(npx, npy, baseR, 0, Math.PI * 2);
          }
          offCtx.fillStyle = isWhiteFloor ? 'rgba(2, 132, 199, 0.80)' : 'rgba(0, 240, 255, 0.58)';
          offCtx.fill();
          offCtx.strokeStyle = isWhiteFloor ? 'rgba(15, 23, 42, 0.25)' : 'rgba(0, 255, 255, 0.35)';
          offCtx.lineWidth = Math.min(0.18, 0.65 / zoomBucket);
          offCtx.stroke();

          graphCacheRef.current = { key: cacheKey, canvas: offCanvas };
        }

        // Single blit for all static graph edges & nodes
        ctx.drawImage(graphCacheRef.current.canvas, 0, 0, meta.width, meta.height);

        // Draw only hovered and selected nodes dynamically
        const curSelected = selectedNodesRef.current;
        if (curHoveredNode && !curSelected.includes(curHoveredNode.id)) {
          const hpx = curHoveredNode.px != null ? curHoveredNode.px : worldToPixel(curHoveredNode.x, curHoveredNode.y).px;
          const hpy = curHoveredNode.py != null ? curHoveredNode.py : worldToPixel(curHoveredNode.x, curHoveredNode.y).py;
          ctx.beginPath();
          ctx.arc(hpx, hpy, hoverR, 0, Math.PI * 2);
          ctx.fillStyle = '#ffaa00';
          ctx.fill();
        }
        for (let i = 0; i < curSelected.length; i++) {
          const sn = graphNodeById.get(curSelected[i]);
          if (!sn) continue;
          const spx = sn.px != null ? sn.px : worldToPixel(sn.x, sn.y).px;
          const spy = sn.py != null ? sn.py : worldToPixel(sn.x, sn.y).py;
          ctx.beginPath();
          ctx.arc(spx, spy, selR, 0, Math.PI * 2);
          ctx.fillStyle = isWhiteFloor ? '#2563eb' : '#00f0ff';
          ctx.fill();
          ctx.strokeStyle = isWhiteFloor ? '#0f172a' : '#ffffff';
          ctx.lineWidth = 1.2 / zoom;
          ctx.stroke();
        }
      }

      // ── Layer 2.5: Named Places / Fleet Stations ────────────────────────
      if (showPlaces && namedPlaces.length > 0) {
        for (const p of namedPlaces) {
          const { px, py } = worldToPixel(p.x, p.y);
          const isHover = curHoveredPlace?.id === p.id;
          const isNavTarget = Boolean(
            curTelemetry?.active_place_nav &&
            (curTelemetry.active_place_nav.target_place === p.name ||
              curTelemetry.active_place_nav.target_node === p.node_id)
          );
          const markerClr = isNavTarget ? '#06b6d4' : (isHover ? '#38bdf8' : '#10b981');

          ctx.save();

          // Pulsing halo ring if actively navigating to this station
          if (isNavTarget) {
            const pRing = 0.5 + 0.5 * Math.sin(pulseRef.current * 2);
            ctx.beginPath();
            ctx.arc(px, py, (7 + pRing * 6) / zoom, 0, Math.PI * 2);
            ctx.strokeStyle = `rgba(6, 182, 212, ${0.4 + pRing * 0.5})`;
            ctx.lineWidth = 2 / zoom;
            ctx.stroke();
          }

          // Station dot
          ctx.beginPath();
          ctx.arc(px, py, (isNavTarget ? 4.5 : isHover ? 4 : 3) / zoom, 0, Math.PI * 2);
          ctx.fillStyle = markerClr;
          ctx.fill();
          ctx.strokeStyle = '#ffffff';
          ctx.lineWidth = 1 / zoom;
          ctx.stroke();

          // Compact station pill label
          const label = p.name.length > 15 ? p.name.slice(0, 14) + '…' : p.name;
          const fontSize = Math.max(8, Math.min(10, 9 / Math.sqrt(zoom)));
          ctx.font = `${isNavTarget ? 'bold ' : ''}${fontSize}px Inter, sans-serif`;
          const textW = ctx.measureText(label).width;
          const pillW = textW + 8 / zoom;
          const pillH = 13 / zoom;
          const pillX = px - pillW / 2;
          const pillY = py - 6 / zoom - pillH;

          const isPillLight = isWhiteFloor;
          ctx.fillStyle = isPillLight ? 'rgba(255, 255, 255, 0.94)' : 'rgba(15, 23, 42, 0.88)';
          ctx.fillRect(pillX, pillY, pillW, pillH);
          ctx.strokeStyle = markerClr;
          ctx.lineWidth = (isNavTarget || isHover ? 1.4 : 0.8) / zoom;
          ctx.strokeRect(pillX, pillY, pillW, pillH);

          ctx.fillStyle = isNavTarget ? (isPillLight ? '#0284c7' : '#38bdf8') : (isPillLight ? '#0f172a' : '#f1f5f9');
          ctx.textAlign = 'center';
          ctx.textBaseline = 'middle';
          ctx.fillText(label, px, pillY + pillH / 2);

          ctx.restore();
        }
      }

      // ── Layer 3: MPPI Dense Path ────────────────────────────────────────
      const pathWpts = curTelemetry?.path || [];
      if (showPath && pathWpts.length >= 2) {
        ctx.save();
        ctx.strokeStyle = 'rgba(244,63,94,0.9)';
        ctx.lineWidth = 2.5 / zoom;
        ctx.shadowColor = 'rgba(244,63,94,0.7)';
        ctx.shadowBlur = 10;
        ctx.setLineDash([4 / zoom, 3 / zoom]);
        ctx.beginPath();
        for (let i = 0; i < pathWpts.length; i++) {
          const { px, py } = worldToPixel(pathWpts[i][0], pathWpts[i][1]);
          i === 0 ? ctx.moveTo(px, py) : ctx.lineTo(px, py);
        }
        ctx.stroke();
        ctx.restore();
      }

      // ── Layer 4: Breadcrumb Trail ───────────────────────────────────────
      const trail = trailRef.current;
      if (showTrail && trail.length >= 2) {
        ctx.save();
        for (let i = 1; i < trail.length; i++) {
          const alpha = i / trail.length;
          ctx.beginPath();
          ctx.strokeStyle = isWhiteFloor ? `rgba(2, 132, 199, ${alpha * 0.75})` : `rgba(0, 212, 255, ${alpha * 0.55})`;
          ctx.lineWidth = (1.5 + alpha * 1.5) / zoom;
          ctx.moveTo(trail[i - 1].px, trail[i - 1].py);
          ctx.lineTo(trail[i].px, trail[i].py);
          ctx.stroke();
        }
        // Trailing glow dot at tail
        const t0 = trail[0];
        ctx.beginPath();
        ctx.arc(t0.px, t0.py, 2 / zoom, 0, Math.PI * 2);
        ctx.fillStyle = isWhiteFloor ? 'rgba(2, 132, 199, 0.4)' : 'rgba(0,212,255,0.3)';
        ctx.fill();
        ctx.restore();
      }

      // ── Layer 5: Live LiDAR Scan Overlay ────────────────────────────────
      const scanPts = curTelemetry?.scan || [];
      if (showScan && scanPts.length > 0) {
        const angMin = curTelemetry?.scan_angle_min ?? -Math.PI;
        const angInc = curTelemetry?.scan_angle_inc ?? ((Math.PI * 2) / scanPts.length);
        ctx.save();
        ctx.fillStyle = isWhiteFloor ? 'rgba(6, 182, 212, 0.9)' : 'rgba(34, 211, 238, 0.9)';
        const ptR = Math.max(0.7, 1.8 / zoom);
        for (let i = 0; i < scanPts.length; i++) {
          const r = scanPts[i];
          if (!r || r <= 0.05 || r > 12.0) continue;
          const worldAng = sp.yaw + angMin + i * angInc;
          const sx = sp.x + r * Math.cos(worldAng);
          const sy = sp.y + r * Math.sin(worldAng);
          const { px: spx, py: spy } = worldToPixel(sx, sy);
          ctx.beginPath();
          ctx.arc(spx, spy, ptR, 0, Math.PI * 2);
          ctx.fill();
        }
        ctx.restore();
      }

      // ── Layer 6: Pulsing Goal Destination Ring ──────────────────────────
      if (lastGoal) {
        const { px: gx, py: gy } = worldToPixel(lastGoal.x, lastGoal.y);
        pulseRef.current += 0.05;
        const pulse = 0.5 + 0.5 * Math.sin(pulseRef.current);

        ctx.save();
        // Outer pulsing ring
        ctx.beginPath();
        ctx.arc(gx, gy, (8 + pulse * 4) / zoom, 0, Math.PI * 2);
        ctx.strokeStyle = isLight
          ? `rgba(5, 150, 105, ${0.45 + pulse * 0.45})`
          : `rgba(0,255,136,${0.4 + pulse * 0.4})`;
        ctx.lineWidth = 2 / zoom;
        ctx.shadowColor = isLight ? 'rgba(5, 150, 105, 0.4)' : 'rgba(0,255,136,0.6)';
        ctx.shadowBlur = 12;
        ctx.stroke();

        // Inner solid ring
        ctx.beginPath();
        ctx.arc(gx, gy, 5 / zoom, 0, Math.PI * 2);
        ctx.strokeStyle = isLight ? '#059669' : '#00ff88';
        ctx.lineWidth = 1.5 / zoom;
        ctx.shadowBlur = 6;
        ctx.stroke();

        // Crosshair
        ctx.strokeStyle = isLight ? 'rgba(5, 150, 105, 0.85)' : 'rgba(0,255,136,0.7)';
        ctx.lineWidth = 1 / zoom;
        ctx.shadowBlur = 0;
        const ch = 12 / zoom;
        ctx.beginPath();
        ctx.moveTo(gx - ch, gy); ctx.lineTo(gx + ch, gy);
        ctx.moveTo(gx, gy - ch); ctx.lineTo(gx, gy + ch);
        ctx.stroke();
        ctx.restore();
      }

      // ── Layer 7: Robot — Headlight Cone ────────────────────────────────
      const robotYaw = sp.yaw;
      const headlightLen = 30 / zoom;  // ~1.5 m in world
      const coneAngle = Math.PI / 5; // 36° half-angle

      ctx.save();
      const coneGrad = ctx.createRadialGradient(rx, ry, 0, rx, ry, headlightLen);
      coneGrad.addColorStop(0, 'rgba(255,255,200,0.25)');
      coneGrad.addColorStop(0.5, 'rgba(255,255,180,0.10)');
      coneGrad.addColorStop(1, 'rgba(255,255,150,0)');
      ctx.fillStyle = coneGrad;
      ctx.beginPath();
      ctx.moveTo(rx, ry);
      // ROS yaw: 0 = east (+x), positive = CCW. Canvas y is flipped.
      const coneDir = -robotYaw; // convert ROS to canvas angle
      ctx.arc(rx, ry, headlightLen, coneDir - coneAngle, coneDir + coneAngle);
      ctx.closePath();
      ctx.fill();
      ctx.restore();

      // ── Layer 8: Robot — Body, Arrow & Status Beacon ───────────────────
      const robotRadiusPx = 0.18 / meta.resolution;

      // Determine status colour from nav_state / motor_fault / estop
      const navState = resolveNavState(curTelemetry);
      const statusClr = NAV_STATE_COLORS[navState] || '#4a5580';

      ctx.save();

      // Safety clearance ring (faint)
      ctx.beginPath();
      ctx.arc(rx, ry, robotRadiusPx, 0, Math.PI * 2);
      ctx.fillStyle = `${statusClr}18`;
      ctx.fill();
      ctx.strokeStyle = `${statusClr}60`;
      ctx.lineWidth = 1 / zoom;
      ctx.stroke();

      // Robot body disc
      ctx.beginPath();
      ctx.arc(rx, ry, robotRadiusPx * 0.65, 0, Math.PI * 2);
      ctx.fillStyle = isWhiteFloor ? 'rgba(2, 132, 199, 0.25)' : 'rgba(0,212,255,0.22)';
      ctx.fill();
      ctx.strokeStyle = isWhiteFloor ? '#0284c7' : '#00d4ff';
      ctx.lineWidth = 1.8 / zoom;
      ctx.shadowColor = isWhiteFloor ? 'rgba(2, 132, 199, 0.4)' : '#00d4ff';
      ctx.shadowBlur = isWhiteFloor ? 8 : 14;
      ctx.stroke();

      // Heading direction arrow
      const arrowLen = robotRadiusPx + 12 / zoom;
      const arrowEnd = {
        x: rx + arrowLen * Math.cos(-robotYaw), // canvas: CW positive
        y: ry + arrowLen * Math.sin(-robotYaw),
      };
      ctx.beginPath();
      ctx.moveTo(rx, ry);
      ctx.lineTo(arrowEnd.x, arrowEnd.y);
      ctx.strokeStyle = statusClr;
      ctx.lineWidth = 2.5 / zoom;
      ctx.shadowColor = statusClr;
      ctx.shadowBlur = 12;
      ctx.stroke();

      // Arrowhead
      const aw = 5 / zoom;
      const ang = Math.atan2(arrowEnd.y - ry, arrowEnd.x - rx);
      ctx.beginPath();
      ctx.moveTo(arrowEnd.x, arrowEnd.y);
      ctx.lineTo(
        arrowEnd.x - aw * Math.cos(ang - 0.5),
        arrowEnd.y - aw * Math.sin(ang - 0.5)
      );
      ctx.lineTo(
        arrowEnd.x - aw * Math.cos(ang + 0.5),
        arrowEnd.y - aw * Math.sin(ang + 0.5)
      );
      ctx.closePath();
      ctx.fillStyle = statusClr;
      ctx.fill();

      // Centre core dot
      ctx.beginPath();
      ctx.arc(rx, ry, 3 / zoom, 0, Math.PI * 2);
      ctx.fillStyle = isWhiteFloor ? '#0f172a' : '#ffffff';
      ctx.shadowBlur = 0;
      ctx.fill();

      // Status beacon pulsing ring (outermost)
      if (navState !== 'IDLE') {
        const bp = 0.5 + 0.5 * Math.sin(pulseRef.current * 1.8);
        ctx.beginPath();
        ctx.arc(rx, ry, robotRadiusPx + (3 + bp * 4) / zoom, 0, Math.PI * 2);
        ctx.strokeStyle = `${statusClr}${Math.round(40 + bp * 60).toString(16)}`;
        ctx.lineWidth = 1.5 / zoom;
        ctx.stroke();
      }

      ctx.restore();

      // ── Layer 9: Dynamic Obstacle & Tactical Avoidance Vector ───────────────────
      const dynObs = curTelemetry?.dynamic_obstacle;
      if (showObstacle && dynObs && dynObs.active && dynObs.x != null && dynObs.y != null) {
        const { px: ox, py: oy } = worldToPixel(dynObs.x, dynObs.y);
        const obsRadiusPx = 0.25 / meta.resolution;      // 0.25m physical radius
        const evadeRadiusPx = 0.85 / meta.resolution;    // 0.85m MPPI tactical evasion zone
        const distToRobot = dynObs.dist_to_robot ?? Math.hypot(dynObs.x - sp.x, dynObs.y - sp.y);
        const isEvading = dynObs.avoidance_status === 'TACTICAL_EVASION' || distToRobot < 0.85;
        const isProximity = dynObs.avoidance_status === 'PROXIMITY_SLOWDOWN' || (distToRobot < 1.5 && !isEvading);

        ctx.save();

        // 1. Proximity / Evasion connection vector between Robot and Obstacle (clean dashed line, no words)
        if (distToRobot < 3.0) {
          ctx.beginPath();
          ctx.setLineDash([3 / zoom, 3 / zoom]);
          ctx.moveTo(rx, ry);
          ctx.lineTo(ox, oy);
          ctx.strokeStyle = isEvading ? 'rgba(239, 68, 68, 0.7)' : (isProximity ? 'rgba(249, 115, 22, 0.6)' : 'rgba(56, 189, 248, 0.4)');
          ctx.lineWidth = (isEvading ? 1.8 : 1.0) / zoom;
          ctx.stroke();
          ctx.setLineDash([]);
        }

        // 2. MPPI Tactical Evasion Buffer Halo (0.85m)
        const pRing = 0.5 + 0.5 * Math.sin(pulseRef.current * 2.5);
        ctx.beginPath();
        ctx.arc(ox, oy, evadeRadiusPx + (isEvading ? pRing * 4 / zoom : 0), 0, Math.PI * 2);
        ctx.fillStyle = isEvading
          ? `rgba(239, 68, 68, ${0.14 + pRing * 0.1})`
          : 'rgba(249, 115, 22, 0.08)';
        ctx.fill();
        ctx.strokeStyle = isEvading ? '#ef4444' : 'rgba(249, 115, 22, 0.6)';
        ctx.lineWidth = (isEvading ? 1.8 : 1.0) / zoom;
        ctx.setLineDash([4 / zoom, 3 / zoom]);
        ctx.stroke();
        ctx.setLineDash([]);

        // 3. Physical Obstacle Body (0.25m cylinder)
        ctx.beginPath();
        ctx.arc(ox, oy, obsRadiusPx, 0, Math.PI * 2);
        const obsGrad = ctx.createRadialGradient(ox, oy, 1 / zoom, ox, oy, obsRadiusPx);
        obsGrad.addColorStop(0, '#fdba74');
        obsGrad.addColorStop(0.7, '#ea580c');
        obsGrad.addColorStop(1, '#9a3412');
        ctx.fillStyle = obsGrad;
        ctx.fill();
        ctx.strokeStyle = '#ffffff';
        ctx.lineWidth = 1.5 / zoom;
        ctx.shadowColor = '#ea580c';
        ctx.shadowBlur = 8;
        ctx.stroke();
        ctx.shadowBlur = 0;

        // 4. Directional heading indicator
        const obsYaw = dynObs.yaw ?? 0;
        const obsAngle = -obsYaw;
        const arrowDist = obsRadiusPx + 8 / zoom;
        ctx.beginPath();
        ctx.moveTo(ox, oy);
        ctx.lineTo(ox + arrowDist * Math.cos(obsAngle), oy + arrowDist * Math.sin(obsAngle));
        ctx.strokeStyle = '#ffffff';
        ctx.lineWidth = 2 / zoom;
        ctx.stroke();

        ctx.restore();
      }

      // ── Layer 10: Drop Obstacle / Set Initial Pose Reticle Preview ────────
      if (isSetPoseMode && curCursorWorld) {
        const drag = setPoseDragRef.current;
        const anchor = drag || { wx: curCursorWorld.x, wy: curCursorWorld.y };
        const { px: apx, py: apy } = worldToPixel(anchor.wx, anchor.wy);
        ctx.save();
        ctx.beginPath();
        ctx.arc(apx, apy, 6 / zoom, 0, Math.PI * 2);
        ctx.fillStyle = 'rgba(16, 185, 129, 0.45)';
        ctx.fill();
        ctx.strokeStyle = '#10b981';
        ctx.lineWidth = 1.6 / zoom;
        ctx.stroke();
        if (drag) {
          const { px: cpx, py: cpy } = worldToPixel(curCursorWorld.x, curCursorWorld.y);
          ctx.beginPath();
          ctx.moveTo(apx, apy);
          ctx.lineTo(cpx, cpy);
          ctx.strokeStyle = '#34d399';
          ctx.lineWidth = 2.2 / zoom;
          ctx.stroke();
        }
        ctx.restore();
      } else if (isDropObstacleMode && curCursorWorld) {
        const { px: cpx, py: cpy } = worldToPixel(curCursorWorld.x, curCursorWorld.y);
        const previewRadius = 0.25 / meta.resolution;
        const evadePreview = 0.85 / meta.resolution;
        ctx.save();
        ctx.beginPath();
        ctx.arc(cpx, cpy, evadePreview, 0, Math.PI * 2);
        ctx.strokeStyle = 'rgba(249, 115, 22, 0.6)';
        ctx.lineWidth = 1.2 / zoom;
        ctx.setLineDash([3 / zoom, 3 / zoom]);
        ctx.stroke();

        ctx.beginPath();
        ctx.arc(cpx, cpy, previewRadius, 0, Math.PI * 2);
        ctx.fillStyle = 'rgba(234, 88, 12, 0.45)';
        ctx.fill();
        ctx.strokeStyle = '#f97316';
        ctx.lineWidth = 1.5 / zoom;
        ctx.stroke();
        ctx.restore();
      }

      ctx.restore(); // undo pan/zoom transform

      animId = requestAnimationFrame(render);
    };

    animId = requestAnimationFrame(render);
    return () => cancelAnimationFrame(animId);
  }, [
    mapImage, lightMapCanvas, theme, mode, activeMap, meta, zoom,
    showPlaces, showGraph, showPath, showTrail, showScan,
    showObstacle, isDropObstacleMode, isSetPoseMode,
    graphNodes, graphEdges, graphNodeById, namedPlaces,
    lastGoal, autoFollow, worldToPixel,
  ]);

  // ─────────────────────────────────────────────────────────────────────────
  // Pan & Zoom event handlers
  // ─────────────────────────────────────────────────────────────────────────
  const handleWheel = (e) => {
    e.preventDefault();
    setZoom(prev => Math.min(Math.max(prev * (e.deltaY < 0 ? 1.15 : 0.87), 0.5), 10));
  };

  const handleMouseDown = (e) => {
    if (isSetPoseMode && e.button === 0 && !e.shiftKey && !e.altKey) {
      const world = screenToWorld(e.clientX, e.clientY, canvasRef.current);
      if (world) {
        setPoseDragRef.current = { wx: world.wx, wy: world.wy };
      }
      return;
    }
    if (e.button === 1 || e.button === 2 || e.shiftKey || e.altKey) {
      e.preventDefault();
      isDraggingRef.current = true;
      dragStartRef.current = { x: e.clientX, y: e.clientY };
      panStartRef.current = { ...panRef.current };
    }
  };

  const handleMouseMove = (e) => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    if (isDraggingRef.current) {
      panRef.current = {
        x: panStartRef.current.x + e.clientX - dragStartRef.current.x,
        y: panStartRef.current.y + e.clientY - dragStartRef.current.y,
      };
      return;
    }
    const world = screenToWorld(e.clientX, e.clientY, canvas);
    if (world) {
      cursorWorldRef.current = { x: world.wx, y: world.wy };
      setCursorWorld({ x: world.wx, y: world.wy });

      // Check hovered station / place
      if (showPlaces && namedPlaces.length > 0) {
        let nearestPlace = null, minPlaceDist = 14 / zoom;
        for (const p of namedPlaces) {
          const { px, py } = worldToPixel(p.x, p.y);
          const d = Math.hypot(px - world.px, py - world.py);
          if (d < minPlaceDist) { minPlaceDist = d; nearestPlace = p; }
        }
        if ((nearestPlace?.id ?? null) !== (hoveredPlaceRef.current?.id ?? null)) {
          setHoveredPlace(nearestPlace);
        }
      } else if (hoveredPlaceRef.current !== null) {
        setHoveredPlace(null);
      }

      // Check hovered node
      if (showGraph && graphNodes.length > 0) {
        let nearest = null, minDist = Math.max(2.2, 8 / zoom);
        for (const n of graphNodes) {
          const d = Math.hypot(n.px - world.px, n.py - world.py);
          if (d < minDist) { minDist = d; nearest = n; }
        }
        if ((nearest?.id ?? null) !== (hoveredNodeRef.current?.id ?? null)) {
          setHoveredNode(nearest);
        }
      } else if (hoveredNodeRef.current !== null) {
        setHoveredNode(null);
      }
    }
  };

  const handleMouseUp = async (e) => {
    if (isSetPoseMode && setPoseDragRef.current && e.button === 0) {
      const start = setPoseDragRef.current;
      setPoseDragRef.current = null;
      suppressNextClickRef.current = true;
      setTimeout(() => { suppressNextClickRef.current = false; }, 100);
      const end = screenToWorld(e.clientX, e.clientY, canvasRef.current);
      const dx = end ? (end.wx - start.wx) : 0;
      const dy = end ? (end.wy - start.wy) : 0;
      const theta = Math.hypot(dx, dy) > 0.12 ? Math.atan2(dy, dx) : (telemetryRef.current?.pose?.yaw ?? 0.0);
      setIsSetPoseMode(false);
      setGoalFeedback(`Setting AMCL Pose (${start.wx.toFixed(2)}, ${start.wy.toFixed(2)})...`);
      const ok = await bridge.sendInitialPose(start.wx, start.wy, theta);
      setGoalFeedback(ok ? `Initial pose sent → (${start.wx.toFixed(2)}, ${start.wy.toFixed(2)}, ${(theta * 180 / Math.PI).toFixed(0)}°)` : 'Initial pose failed');
      setTimeout(() => setGoalFeedback(null), 3000);
      return;
    }
    if (isDraggingRef.current) {
      if (e.button === 0) {
        suppressNextClickRef.current = true;
        setTimeout(() => { suppressNextClickRef.current = false; }, 100);
      }
      isDraggingRef.current = false;
      setPan({ ...panRef.current });
    }
  };

  const handleMouseLeave = () => {
    if (isDraggingRef.current) {
      isDraggingRef.current = false;
      setPan({ ...panRef.current });
    }
    setPoseDragRef.current = null;
    cursorWorldRef.current = null;
    setCursorWorld(null);
    setHoveredPlace(null);
    setHoveredNode(null);
  };

  const handleClick = async (e) => {
    if (suppressNextClickRef.current) {
      suppressNextClickRef.current = false;
      return;
    }
    if (isDraggingRef.current || isSetPoseMode || e.button !== 0) return;
    const canvas = canvasRef.current;
    const world = screenToWorld(e.clientX, e.clientY, canvas);
    if (!world) return;

    // Handle Drop Obstacle Mode
    if (isDropObstacleMode) {
      setGoalFeedback(`Dropping Dynamic Obstacle at (${world.wx.toFixed(2)}, ${world.wy.toFixed(2)})...`);
      try {
        const res = await bridge.spawnObstacle(world.wx, world.wy);
        if (res?.ok) {
          setGoalFeedback(`Dynamic Obstacle placed at (${world.wx.toFixed(2)}, ${world.wy.toFixed(2)})`);
          window.dispatchEvent(new CustomEvent('amr-obstacle-placed', { detail: { x: world.wx, y: world.wy } }));
        } else {
          setGoalFeedback(`Obstacle placement failed: ${res?.error || res?.msg || 'rejected'}`);
        }
      } catch (err) {
        setGoalFeedback(`Error placing obstacle: ${err.message}`);
      }
      setIsDropObstacleMode(false);
      setTimeout(() => setGoalFeedback(null), 3000);
      return;
    }

    // Prioritize clicking a station pin
    if (showPlaces && hoveredPlace) {
      window.dispatchEvent(new CustomEvent('amr-node-clicked', { detail: { id: hoveredPlace.node_id, x: hoveredPlace.x, y: hoveredPlace.y, name: hoveredPlace.name } }));
      onSelectNode?.(hoveredPlace.node_id);
      setGoalFeedback(`Station selected: ${hoveredPlace.name} (${hoveredPlace.node_id})`);
      setTimeout(() => setGoalFeedback(null), 2500);
      return;
    }

    if (showGraph && hoveredNode) {
      window.dispatchEvent(new CustomEvent('amr-node-clicked', { detail: hoveredNode }));
      onSelectNode?.(hoveredNode.id);
      setGoalFeedback(`Added Waypoint ${hoveredNode.id}`);
      setTimeout(() => setGoalFeedback(null), 2500);
      return;
    }

    const curState = resolveNavState(telemetryRef.current);
    const curLocStatus = telemetryRef.current?.localization_status?.status;
    if (
      curState === 'ESTOP' ||
      curState === 'MOTOR_STALL' ||
      curState === 'OBSTACLE_BLOCKED' ||
      curState === 'WHEEL_SLIP' ||
      curState === 'MAP_MISMATCH' ||
      curLocStatus === 'MAP_MISMATCH' ||
      curLocStatus === 'MAP_MISSING' ||
      curLocStatus === 'SCAN_MISSING'
    ) {
      setGoalFeedback(`🛑 ${curState !== 'IDLE' ? curState : curLocStatus} active — clear fault or re-localize before dispatching goals`);
      setTimeout(() => setGoalFeedback(null), 3000);
      return;
    }

    setLastGoal({ x: world.wx, y: world.wy });
    setGoalFeedback(`Dispatching goal (${world.wx.toFixed(2)}, ${world.wy.toFixed(2)})…`);
    try {
      const ok = await bridge.sendGoal(world.wx, world.wy);
      if (!ok) {
        setLastGoal(null);
      }
      setGoalFeedback(ok ? `Goal active → (${world.wx.toFixed(2)}, ${world.wy.toFixed(2)})` : 'Goal rejected');
    } catch (err) {
      setLastGoal(null);
      setGoalFeedback(`Goal rejected: ${err?.message || 'network error'}`);
    }
    setTimeout(() => setGoalFeedback(null), 3000);
  };

  const handleResetView = () => {
    setZoom(computeFitZoom(meta.width, meta.height));
    panRef.current = { x: 0, y: 0 };
    setPan({ x: 0, y: 0 });
  };

  const handleAutoRelocalize = async (e) => {
    e.stopPropagation();
    setIsRelocalizing(true);
    setGoalFeedback('Running zero-prior scan-matching auto-localization...');
    const res = await bridge.triggerAutoRelocalization();
    setIsRelocalizing(false);
    setGoalFeedback(res?.ok ? '✅ Auto-relocalized onto map!' : `⚠️ ${res?.error || 'Auto-relocalize unavailable'}`);
    setTimeout(() => setGoalFeedback(null), 3500);
  };

  // ─────────────────────────────────────────────────────────────────────────
  // Render
  // ─────────────────────────────────────────────────────────────────────────
  const effectiveNavState = resolveNavState(telemetry);
  const locStatus = telemetry?.localization_status?.status;
  const isCriticalFault =
    effectiveNavState === 'ESTOP' ||
    effectiveNavState === 'MOTOR_STALL' ||
    effectiveNavState === 'OBSTACLE_BLOCKED' ||
    effectiveNavState === 'MAP_MISMATCH' ||
    locStatus === 'MAP_MISMATCH';
  const isWarnState =
    effectiveNavState === 'WHEEL_SLIP' ||
    effectiveNavState === 'YIELDING' ||
    effectiveNavState === 'PREEMPTED';
  const isRecoveryState =
    effectiveNavState === 'RECOVERY' ||
    effectiveNavState === 'RECOVERING';
  const isDetourState =
    effectiveNavState === 'DETOURING' ||
    effectiveNavState === 'RE_ROUTING';
  const viewportAlertClass = isCriticalFault
    ? 'map-viewport--critical'
    : isRecoveryState
      ? 'map-viewport--recovery'
      : isWarnState
        ? 'map-viewport--warn'
        : '';
  const alertSeverity = isCriticalFault
    ? 'critical'
    : isRecoveryState
      ? 'recovery'
      : isWarnState
        ? 'warn'
        : isDetourState
          ? 'info'
          : null;
  const alertMessage =
    effectiveNavState === 'ESTOP'
      ? '🛑 E-STOP ACTIVE — Robot halted'
      : effectiveNavState === 'MOTOR_STALL'
        ? `🛑 MOTOR_STALL (${telemetry?.motor_fault?.side || 'drive'} wheel) — Clear E-STOP to reset`
        : effectiveNavState === 'OBSTACLE_BLOCKED'
          ? '🛑 OBSTACLE_BLOCKED — Path blocked & recovery exhausted'
          : effectiveNavState === 'MAP_MISMATCH' || locStatus === 'MAP_MISMATCH'
            ? '🛑 MAP_MISMATCH — LiDAR scan does not match floorplan'
            : effectiveNavState === 'WHEEL_SLIP'
              ? '⚠️ WHEEL_SLIP HALT — Encoder/LiDAR mismatch'
              : effectiveNavState === 'RECOVERY' || effectiveNavState === 'RECOVERING'
                ? `🔄 ${effectiveNavState} — LiDAR-guarded recovery maneuver`
                : effectiveNavState === 'DETOURING'
                  ? '↪️ DETOURING — Dynamic obstacle bypass active'
                  : effectiveNavState === 'RE_ROUTING'
                    ? '🧭 RE_ROUTING — Recomputing global path'
                    : effectiveNavState === 'YIELDING'
                      ? '⚠️ YIELDING — Slowing/holding for dynamic obstacle'
                      : effectiveNavState === 'PREEMPTED'
                        ? '⚡ PREEMPTED — Goal superseded'
                        : null;

  return (
    <div
      ref={containerRef}
      className={`map-viewport ${viewportAlertClass}`}
      onContextMenu={(e) => e.preventDefault()}
      onMouseDown={handleMouseDown}
      onMouseMove={handleMouseMove}
      onMouseUp={handleMouseUp}
      onMouseLeave={handleMouseLeave}
      onWheel={handleWheel}
      onClick={handleClick}
      style={{
        position: 'relative',
        width: '100%',
        height: '100%',
        overflow: 'hidden',
        borderRadius: 12,
        cursor: isDraggingRef.current ? 'grabbing' : hoveredNode ? 'pointer' : 'crosshair',
      }}
    >
      <canvas ref={canvasRef} style={{ width: '100%', height: '100%', display: 'block' }} />

      {/* ── Top HUD bar ── */}
      <div className="map-hud-top">
        <div className="hud-badge" style={{ display: 'flex', alignItems: 'center', gap: 7 }}>
          <span
            className="hud-dot"
            style={{
              background: NAV_STATE_COLORS[effectiveNavState] || 'var(--accent-cyan)',
              boxShadow: `0 0 8px ${NAV_STATE_COLORS[effectiveNavState] || 'var(--accent-cyan)'}`,
            }}
          />
          <span>Live Map · 60 FPS</span>
          <span
            style={{
              background: '#0284c7',
              color: '#ffffff',
              padding: '1px 7px',
              borderRadius: 4,
              fontSize: 10,
              fontWeight: 700,
              letterSpacing: '0.04em',
              textTransform: 'uppercase',
            }}
          >
            {activeMap}
          </span>
        </div>

        <div className="hud-controls">
          <button
            className={`btn-toggle ${showPlaces ? 'active' : ''}`}
            onClick={(e) => { e.stopPropagation(); setShowPlaces(p => !p); }}
            title="Toggle named stations / places"
          >
            🏷️ Places {namedPlaces.length > 0 && `(${namedPlaces.length})`}
          </button>
          <button
            className={`btn-toggle ${autoFollow ? 'active' : ''}`}
            onClick={(e) => { e.stopPropagation(); setAutoFollow(f => !f); }}
            title="Auto-follow: keep robot centred in viewport"
          >
            🎥 Follow
          </button>
          <button
            className={`btn-toggle ${showTrail ? 'active' : ''}`}
            onClick={(e) => { e.stopPropagation(); setShowTrail(t => !t); }}
            title="Toggle breadcrumb motion trail"
          >
            ✦ Trail
          </button>
          <button
            className={`btn-toggle ${showGraph ? 'active' : ''}`}
            onClick={(e) => { e.stopPropagation(); setShowGraph(g => !g); }}
            title="Toggle topological waypoint nodes"
          >
            🗺️ Nodes {graphNodes.length > 0 && `(${graphNodes.length})`}
          </button>
          <button
            className={`btn-toggle ${showPath ? 'active' : ''}`}
            onClick={(e) => { e.stopPropagation(); setShowPath(p => !p); }}
            title="Toggle planned MPPI path"
          >
            〰️ Path
          </button>
          <button
            className={`btn-toggle ${showScan ? 'active' : ''}`}
            onClick={(e) => { e.stopPropagation(); setShowScan(s => !s); }}
            title="Toggle live LiDAR /scan overlay"
          >
            📡 Scan
          </button>
          <button
            className={`btn-toggle ${isSetPoseMode ? 'active' : ''}`}
            onClick={(e) => {
              e.stopPropagation();
              setIsDropObstacleMode(false);
              setIsSetPoseMode(m => !m);
            }}
            style={isSetPoseMode ? { background: '#059669', borderColor: '#10b981', color: '#fff', fontWeight: 700 } : {}}
            title="Set AMCL Pose: click and drag on map to set robot position & heading"
          >
            📍 Set Pose
          </button>
          {mode === 'hardware' && (
            <button
              className="btn-toggle"
              disabled={isRelocalizing}
              onClick={handleAutoRelocalize}
              style={{ borderColor: 'rgba(16, 185, 129, 0.5)', color: '#34d399', fontWeight: 700 }}
              title="Trigger zero-prior global scan-matching auto-relocalization"
            >
              {isRelocalizing ? '⏳ Loc...' : '🎯 Auto-Loc'}
            </button>
          )}
          {mode !== 'hardware' && (
            <button
              className={`btn-toggle ${isDropObstacleMode ? 'active' : ''}`}
              onClick={(e) => {
                e.stopPropagation();
                setIsSetPoseMode(false);
                setIsDropObstacleMode(m => !m);
              }}
              style={isDropObstacleMode ? { background: '#ea580c', borderColor: '#f97316', color: '#fff', fontWeight: 700 } : {}}
              title="Drop Dynamic Obstacle: click button, then click anywhere on map"
            >
              🚧 Drop Obstacle
            </button>
          )}
        </div>
      </div>

      {/* ── Nav/Fault State Alert Banner ── */}
      {alertSeverity && alertMessage && !isSetPoseMode && !isDropObstacleMode && (
        <div
          className={`map-state-alert-banner map-state-alert-banner--${alertSeverity}`}
          onClick={(e) => e.stopPropagation()}
        >
          <span>{alertMessage}</span>
          {(isCriticalFault || effectiveNavState === 'WHEEL_SLIP') && (
            <button
              type="button"
              className="btn btn--xs btn--ghost"
              onClick={() => bridge.clearEstop()}
              style={{
                padding: '2px 7px',
                fontSize: 10,
                fontWeight: 700,
                background: 'rgba(255,255,255,0.16)',
                color: '#ffffff',
                borderColor: 'rgba(255,255,255,0.35)',
              }}
            >
              Clear Fault
            </button>
          )}
        </div>
      )}

      {/* ── Set Initial Pose Active Banner ── */}
      {isSetPoseMode && (
        <div
          onClick={(e) => e.stopPropagation()}
          onMouseDown={(e) => e.stopPropagation()}
          onMouseUp={(e) => e.stopPropagation()}
          style={{
            position: 'absolute',
            top: 48,
            left: '50%',
            transform: 'translateX(-50%)',
            zIndex: 35,
            background: 'rgba(5, 150, 105, 0.95)',
            color: '#ffffff',
            padding: '7px 16px',
            borderRadius: 24,
            fontSize: 12,
            fontWeight: 700,
            letterSpacing: '0.04em',
            boxShadow: '0 4px 20px rgba(16, 185, 129, 0.5)',
            display: 'flex',
            alignItems: 'center',
            gap: 10,
            pointerEvents: 'auto',
          }}
        >
          <span>📍 CLICK &amp; DRAG ON MAP TO SET AMCL INITIAL POSE</span>
          <span style={{ fontSize: 10, opacity: 0.85 }}>(ESC to cancel)</span>
          <button
            onClick={(e) => { e.stopPropagation(); setIsSetPoseMode(false); setPoseDragRef.current = null; }}
            style={{
              background: 'rgba(0,0,0,0.3)',
              border: 'none',
              color: '#fff',
              borderRadius: '50%',
              width: 18,
              height: 18,
              cursor: 'pointer',
              fontSize: 10,
              display: 'flex',
              alignItems: 'center',
              justifyContent: 'center',
            }}
          >
            ✕
          </button>
        </div>
      )}

      {/* ── Drop Obstacle Active Banner ── */}
      {isDropObstacleMode && (
        <div
          onClick={(e) => e.stopPropagation()}
          onMouseDown={(e) => e.stopPropagation()}
          onMouseUp={(e) => e.stopPropagation()}
          style={{
            position: 'absolute',
            top: 48,
            left: '50%',
            transform: 'translateX(-50%)',
            zIndex: 35,
            background: 'rgba(234, 88, 12, 0.95)',
            color: '#ffffff',
            padding: '7px 16px',
            borderRadius: 24,
            fontSize: 12,
            fontWeight: 700,
            letterSpacing: '0.04em',
            boxShadow: '0 4px 20px rgba(234, 88, 12, 0.6)',
            display: 'flex',
            alignItems: 'center',
            gap: 10,
            backdropFilter: 'blur(4px)',
            pointerEvents: 'auto',
          }}
        >
          <span>🎯 CLICK MAP TO DROP DYNAMIC OBSTACLE</span>
          <span style={{ fontSize: 10, opacity: 0.8 }}>(ESC to cancel)</span>
          <button
            onClick={(e) => { e.stopPropagation(); setIsDropObstacleMode(false); }}
            style={{
              background: 'rgba(0,0,0,0.3)',
              border: 'none',
              color: '#fff',
              borderRadius: '50%',
              width: 18,
              height: 18,
              cursor: 'pointer',
              fontSize: 10,
              display: 'flex',
              alignItems: 'center',
              justifyContent: 'center',
            }}
          >
            ✕
          </button>
        </div>
      )}

      {/* ── Zoom controls ── */}
      <div className="map-hud-zoom">
        <button className="btn-icon" onClick={(e) => { e.stopPropagation(); setZoom(z => Math.min(z * 1.25, 10)); }}>+</button>
        <button className="btn-icon" onClick={(e) => { e.stopPropagation(); setZoom(z => Math.max(z * 0.8, 0.5)); }}>−</button>
        <button className="btn-icon btn-reset" onClick={(e) => { e.stopPropagation(); handleResetView(); }} title="Reset View">⊙</button>
      </div>

      {/* ── Bottom HUD ── */}
      <div className="map-hud-bottom">
        <div className="hud-coords">
          {hoveredPlace ? (
            <span style={{ color: '#10b981', fontWeight: 600 }}>
              🏷️ Station: {hoveredPlace.name} ({hoveredPlace.node_id}) · ({hoveredPlace.x.toFixed(2)}, {hoveredPlace.y.toFixed(2)}) m
            </span>
          ) : hoveredNode ? (
            <span style={{ color: '#00f0ff', fontWeight: 600 }}>
              📍 Node {hoveredNode.id}: ({hoveredNode.x.toFixed(2)}, {hoveredNode.y.toFixed(2)}) m
            </span>
          ) : cursorWorld ? (
            <span>Cursor: ({cursorWorld.x.toFixed(2)}, {cursorWorld.y.toFixed(2)}) m</span>
          ) : (
            <span>
              Robot: ({(telemetry?.pose?.x ?? 0).toFixed(2)}, {(telemetry?.pose?.y ?? 0).toFixed(2)}) m
              &nbsp;·&nbsp;{((telemetry?.pose?.yaw ?? 0) * 180 / Math.PI).toFixed(1)}°
            </span>
          )}
        </div>
        <div className="hud-hint">
          {showPlaces && hoveredPlace
            ? 'Click station pin to add to mission waypoints'
            : showGraph
              ? 'Click node to queue waypoint · Click floor to navigate · Shift+Drag to pan'
              : 'Click floor to navigate · Shift+Drag to pan · Scroll to zoom'}
        </div>
      </div>

      {/* ── Goal feedback toast ── */}
      {goalFeedback && (
        <div className="map-feedback-toast">{goalFeedback}</div>
      )}
    </div>
  );
}
