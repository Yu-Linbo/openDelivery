const initialFrontendPort = Number(window.location.port || 0);
let API_BASE_URL =
  window.API_BASE_URL ||
  window.location.protocol +
    "//" +
    window.location.hostname +
    ":" +
    (initialFrontendPort > 0 ? initialFrontendPort + 1 : 8001);

const menuButtons = Array.from(document.querySelectorAll(".menu-item"));
const layoutEl = document.querySelector(".layout");
const contentEl = document.querySelector(".content");
const btnSidebarCollapse = document.getElementById("btn-sidebar-collapse");
const btnSidebarReveal = document.getElementById("btn-sidebar-reveal");
const robotPresenceAnchor = document.getElementById("robot-presence-anchor");
const btnRobotPresence = document.getElementById("btn-robot-presence");
const robotPresencePanel = document.getElementById("robot-presence-panel");
const robotPresenceList = document.getElementById("robot-presence-list");
const robotPresenceEmpty = document.getElementById("robot-presence-empty");
const robotPresenceSummary = document.getElementById("robot-presence-summary");
const robotPresenceNewId = document.getElementById("robot-presence-new-id");
const btnRobotPresenceBringupNew = document.getElementById("btn-robot-presence-bringup-new");
const robotPresenceNewMsg = document.getElementById("robot-presence-new-msg");
const robotQuickDock = document.getElementById("robot-quick-dock");
const robotDetailPanel = document.getElementById("robot-detail-panel");
const robotDetailName = document.getElementById("robot-detail-name");
const robotDetailSubtitle = document.getElementById("robot-detail-subtitle");
const robotDetailTabs = document.getElementById("robot-detail-tabs");
const robotDetailBody = document.getElementById("robot-detail-body");
const btnRobotDetailClose = document.getElementById("btn-robot-detail-close");
const views = {
  monitor: document.getElementById("view-monitor"),
  gazebo: document.getElementById("view-gazebo"),
  ros: document.getElementById("view-ros"),
  settings: document.getElementById("view-settings"),
  logs: document.getElementById("view-logs"),
};

function setSidebarHidden(hidden) {
  if (!layoutEl) {
    return;
  }
  layoutEl.classList.toggle("sidebar-hidden", hidden);
  try {
    localStorage.setItem("openDelivery_sidebar_hidden_v1", hidden ? "1" : "0");
  } catch {
    /* ignore */
  }
}

if (layoutEl) {
  let saved = false;
  try { saved = localStorage.getItem("openDelivery_sidebar_hidden_v1") === "1"; } catch { /* storage may be disabled */ }
  layoutEl.classList.toggle("sidebar-hidden", saved);
}

if (btnSidebarCollapse) {
  btnSidebarCollapse.addEventListener("click", () => setSidebarHidden(true));
}
if (btnSidebarReveal) {
  btnSidebarReveal.addEventListener("click", () => setSidebarHidden(false));
}

const floorSelect = document.getElementById("floor-select");
const gridToggle = document.getElementById("grid-toggle");
const mapStatus = document.getElementById("map-status");
const mapMeta = document.getElementById("map-meta");
const robotStatus = document.getElementById("robot-status");
const mapWrapper = document.querySelector(".map-wrapper");
const canvas = document.getElementById("map-canvas");
const ctx = canvas.getContext("2d");

/** Coalesce high-frequency pose/sensor updates to one paint per animation frame (reduces map flicker). */
let mapPaintRaf = 0;
function scheduleMapPaint() {
  if (mapPaintRaf) {
    return;
  }
  mapPaintRaf = requestAnimationFrame(() => {
    mapPaintRaf = 0;
    renderScene();
    refreshMetaPanel();
  });
}

const settingsForm = document.getElementById("settings-form");
const settingsMessage = document.getElementById("settings-message");
const settingsRobotId = document.getElementById("settings-robot-id");
const settingsBindingStatus = document.getElementById("settings-binding-status");
const logBagList = document.getElementById("log-bag-list");
const logBagFileList = document.getElementById("log-bag-file-list");
const logBagFileHint = document.getElementById("log-bag-file-hint");
const logBagStatus = document.getElementById("log-bag-status");
const logBagSelectionSummary = document.getElementById("log-bag-selection-summary");
const logBagRobotSelect = document.getElementById("log-bag-robot-select");
const logBagSelectAll = document.getElementById("log-bag-select-all");
const btnRefreshLogBags = document.getElementById("btn-refresh-log-bags");
const btnDownloadLogBag = document.getElementById("btn-download-log-bag");
const btnPlayLogBag = document.getElementById("btn-play-log-bag");
const btnDeleteLogBag = document.getElementById("btn-delete-log-bag");
const MAX_RENDERED_LOG_BAGS = 300;
const MAX_RENDERED_LOG_FILES = 300;
const bagReplayBackdrop = document.getElementById("bag-replay-backdrop");
const bagReplayDialog = document.getElementById("bag-replay-dialog");
const bagReplaySubtitle = document.getElementById("bag-replay-subtitle");
const bagReplayCanvasWrap = document.getElementById("bag-replay-canvas-wrap");
const bagReplayCanvas = document.getElementById("bag-replay-canvas");
const bagReplayLoading = document.getElementById("bag-replay-loading");
const bagReplayFrontCamera = document.getElementById("bag-replay-front-camera");
const bagReplayFrontCameraEmpty = document.getElementById("bag-replay-front-camera-empty");
const bagReplayFrontCameraMeta = document.getElementById("bag-replay-front-camera-meta");
const bagReplayFrontDownCamera = document.getElementById("bag-replay-front-down-camera");
const bagReplayFrontDownCameraEmpty = document.getElementById("bag-replay-front-down-camera-empty");
const bagReplayFrontDownCameraMeta = document.getElementById("bag-replay-front-down-camera-meta");
const bagReplayMapFollow = document.getElementById("bag-replay-map-follow");
const bagReplayMapStatus = document.getElementById("bag-replay-map-status");
const bagReplaySemanticToggle = document.getElementById("bag-replay-semantic-toggle");
const bagReplayPointsToggle = document.getElementById("bag-replay-points-toggle");
const bagReplayScanToggle = document.getElementById("bag-replay-scan-toggle");
const bagReplayPathToggle = document.getElementById("bag-replay-path-toggle");
const btnBagReplayResetView = document.getElementById("btn-bag-replay-reset-view");
const btnBagReplayClose = document.getElementById("btn-bag-replay-close");
const btnBagReplayToggle = document.getElementById("btn-bag-replay-toggle");
const bagReplayProgress = document.getElementById("bag-replay-progress");
const bagReplayImageMarkers = document.getElementById("bag-replay-image-markers");
const bagReplayCurrentTime = document.getElementById("bag-replay-current-time");
const bagReplayDuration = document.getElementById("bag-replay-duration");
const bagReplaySpeed = document.getElementById("bag-replay-speed");
const bagReplayStateTime = document.getElementById("bag-replay-state-time");
const bagReplayRobot = document.getElementById("bag-replay-robot");
const bagReplayCurrentBag = document.getElementById("bag-replay-current-bag");
const bagReplayCurrentMap = document.getElementById("bag-replay-current-map");
const bagReplayPose = document.getElementById("bag-replay-pose");
const bagReplayVelocity = document.getElementById("bag-replay-velocity");
const bagReplayRobotStatus = document.getElementById("bag-replay-robot-status");
const bagReplayTaskId = document.getElementById("bag-replay-task-id");
const bagReplayTaskStatus = document.getElementById("bag-replay-task-status");
const bagReplayTaskProgress = document.getElementById("bag-replay-task-progress");
const bagReplayControlStatus = document.getElementById("bag-replay-control-status");
const bagReplayLocalization = document.getElementById("bag-replay-localization");
const bagReplayPosition = document.getElementById("bag-replay-position");
const bagReplaySummary = document.getElementById("bag-replay-summary");
const bagReplaySkipped = document.getElementById("bag-replay-skipped");
const bagReplayTopics = document.getElementById("bag-replay-topics");
const btnResetView = document.getElementById("btn-reset-view");
const scan2dToggle = document.getElementById("scan-2d-toggle");
const plannedPathToggle = document.getElementById("planned-path-toggle");
const semanticMapToggle = document.getElementById("semantic-map-toggle");
const customPointsToggle = document.getElementById("custom-points-toggle");
const waypointName = document.getElementById("waypoint-name");
const waypointType = document.getElementById("waypoint-type");
const btnWaypointPick = document.getElementById("btn-waypoint-pick");
const btnWaypointSave = document.getElementById("btn-waypoint-save");
const mapWaypointList = document.getElementById("map-waypoint-list");
const waypointMessage = document.getElementById("waypoint-message");
const waypointX = document.getElementById("waypoint-x");
const waypointY = document.getElementById("waypoint-y");
const waypointYaw = document.getElementById("waypoint-yaw");
const mapEditorLayer = document.getElementById("map-editor-layer");
const mapEditorTool = document.getElementById("map-editor-tool");
const mapEditorBrush = document.getElementById("map-editor-brush");
const mapEditorRasterValue = document.getElementById("map-editor-raster-value");
const mapEditorSemanticLabel = document.getElementById("map-editor-semantic-label");
const mapEditorSemanticSwatch = document.getElementById("map-editor-semantic-swatch");
const mapEditorSemanticName = document.getElementById("map-editor-semantic-name");
const btnMapEditorOpen = document.getElementById("btn-map-editor-open");
const mapEditorDialog = document.getElementById("map-editor-dialog");
const mapEditorBackdrop = document.getElementById("map-editor-backdrop");
const btnMapEditorClose = document.getElementById("btn-map-editor-close");
const mapEditorFloor = document.getElementById("map-editor-floor");
const btnMapEditorUndo = document.getElementById("btn-map-editor-undo");
const btnMapEditorCancel = document.getElementById("btn-map-editor-cancel");
const btnMapEditorToggle = document.getElementById("btn-map-editor-toggle");
const btnMapEditorSave = document.getElementById("btn-map-editor-save");
const mapEditorMessage = document.getElementById("map-editor-message");
const teleopLinear = document.getElementById("teleop-linear");
const teleopAngular = document.getElementById("teleop-angular");
const teleopMessage = document.getElementById("teleop-message");
const relocRobotId = document.getElementById("reloc-robot-id");
const relocX = document.getElementById("reloc-x");
const relocY = document.getElementById("reloc-y");
const relocYaw = document.getElementById("reloc-yaw");
const relocMessage = document.getElementById("reloc-message");
const btnRelocMapOnly = document.getElementById("btn-reloc-map-only");
const btnRelocPoseOnly = document.getElementById("btn-reloc-pose-only");
const btnRelocBoth = document.getElementById("btn-reloc-both");
const btnRelocRecord = document.getElementById("btn-reloc-record");
const btnRelocFillPose = document.getElementById("btn-reloc-fill-pose");
const relocPickToggle = document.getElementById("reloc-pick-toggle");
const btnRelocPickGoal = document.getElementById("btn-reloc-pick-goal");
const btnRelocSkipHeading = document.getElementById("btn-reloc-skip-heading");
const btnRelocClearPick = document.getElementById("btn-reloc-clear-pick");
const mapNameInput = document.getElementById("map-name-input");
const btnSaveMap = document.getElementById("btn-save-map");
const rosNodesSummary = document.getElementById("ros-nodes-summary");
const rosNodesError = document.getElementById("ros-nodes-error");
const rosRobotGroups = document.getElementById("ros-robot-groups");
const btnRosNodesRefresh = document.getElementById("btn-ros-nodes-refresh");

const LOGS_KEY = "robotLogs";
const MONITOR_CHECKBOXES_KEY = "openDelivery_monitor_checkboxes_v1";
const FLOOR_PREF_KEY = "openDelivery_active_floor_v1";
const MAP_NAME_PREF_KEY = "openDelivery_map_name_v1";
const ACTIVE_VIEW_KEY = "openDelivery_active_view_v1";
const MAPPING_SUFFIX = "_mapping";
const ROBOT_ICON_PATH = "./icons/robot.svg";

const ZOOM_MIN = 0.15;
const ZOOM_MAX = 8;

let floors = [];
let activeFloor = null;
let activePgm = null;
let activeMeta = null;
/** @type {HTMLCanvasElement | null} */
let mapBitmap = null;
let semanticBitmap = null;
let semanticEditCanvas = null;
let mapPoints = [];
let savedMapPoints = [];
let semanticLegend = [];
let mapEditorActive = false;
let mapEditorDirty = false;
const mapEditorDirtyLayers = new Set();
const mapEditorUndoStack = [];
const MAP_EDITOR_UNDO_LIMIT = 12;
const MAP_EDITOR_UNDO_MAX_BYTES = 64 * 1024 * 1024;
let mapEditorUndoBytes = 0;
let mapEditorPainting = false;
let mapEditorResumeAfterPick = false;
let mapEditorMovedPointId = "";
let relocRobotOptionsSignature = "";
let gazeboModelOptionsSignature = "";

/** Latest snapshot from backend: { timestamp, source, robots: [...] } */
let latestSnapshot = null;
let webBootstrapData = null;

/** Rows from `GET /api/robot/status/cache` (merged with pose for 离线 robots). */
let robotStatusCacheItems = [];
let robotPresencePanelOpen = false;
let robotPresenceCacheTimer = null;
let robotPresenceListMarkup = "";
let robotQuickDockMarkup = "";
let selectedPresenceRobotId = "";
let selectedDetailRobotId = "";
let robotDetailActiveTab = "overview";
let robotDetailPayload = null;
let robotDetailPollTimer = null;
let robotDetailRefreshInFlight = false;

/** Per-robot: idle | starting | sim_online（仿真上线流程） */
const simBringupPhaseByRobot = {};
/** 刷新后短暂保留 sim_online；每次渲染会 prune：无 robot_status 心跳则清为 idle，避免离线仍显示「仿真离线」 */
const SIM_BRINGUP_PHASE_STORAGE_KEY = "openDelivery_sim_bringup_phase_v1";

function loadSimBringupPhasesFromSession() {
  try {
    const raw = sessionStorage.getItem(SIM_BRINGUP_PHASE_STORAGE_KEY);
    const o = raw ? JSON.parse(raw) : {};
    if (!o || typeof o !== "object") {
      return;
    }
    Object.keys(o).forEach((id) => {
      if (o[id] === "sim_online") {
        simBringupPhaseByRobot[id] = "sim_online";
      }
    });
  } catch {
    /* ignore */
  }
}

function persistSimBringupPhasesToSession() {
  try {
    const o = {};
    Object.keys(simBringupPhaseByRobot).forEach((id) => {
      if (simBringupPhaseByRobot[id] === "sim_online") {
        o[id] = "sim_online";
      }
    });
    sessionStorage.setItem(SIM_BRINGUP_PHASE_STORAGE_KEY, JSON.stringify(o));
  } catch {
    /* ignore */
  }
}

/** 已无 robot_status 心跳时清掉 sim_online（含 session 残留），避免离线仍显示「仿真离线」 */
function pruneStaleSimOnlinePhaseIfNeeded(rid) {
  if (!rid || simShutdownBusyByRobot[rid]) {
    return false;
  }
  if (simBringupPhaseByRobot[rid] !== "sim_online") {
    return false;
  }
  const rows = mergePresenceRows();
  const row = rows.find((x) => x.id === rid);
  if (!row || !row.online) {
    simBringupPhaseByRobot[rid] = "idle";
    return true;
  }
  return false;
}

/** 全局仅允许一台机器人处于「上线中」 */
let simBringupGlobalStartingId = "";
const simShutdownBusyByRobot = {};
/** 防止重复点击导致并发 startup 请求 */
const simBringupInFlightByRobot = {};
/** 仿真离线成功后，按钮短暂显示「离线」直到该时间戳（ms） */
const simPostOfflineButtonUntilByRobot = {};

/** Per-robot overlays from REST (map frame) */
const latestScanByRobot = {};
const latestPathByRobot = {};
let sensorPollTimer = null;
let sensorPollInFlight = false;
let sensorPollGeneration = 0;
const sensorPollControllers = new Set();
let scanStream = null;
let scanStreamActive = false;
let scanStreamRetryAt = 0;

/** Live OccupancyGrid polling for floor like robot1_mapping → GET /api/mapping/live?robot_id= */
let mapLiveTimer = null;
let mapLiveInitializedView = false;
let mapLiveInFlight = false;
/** @type {string | null} */
let activeMappingRobotId = null;
let rosNodesPollTimer = null;
let settingsRobotOptionsSignature = "";
let settingsLoadSequence = 0;
let floorLoadSequence = 0;

let robotIconLoaded = false;
const robotIcon = new Image();
robotIcon.onload = () => {
  robotIconLoaded = true;
  renderScene();
};
robotIcon.onerror = () => {
  robotIconLoaded = false;
};
robotIcon.src = ROBOT_ICON_PATH;

/** View in CSS pixels: uniform scale (px per map pixel), top-left of map on canvas */
let viewScale = 1;
let viewPanX = 0;
let viewPanY = 0;

let isDragging = false;
let dragLastX = 0;
let dragLastY = 0;

/** 地图选位姿：0 定点，1 定朝向 */
let relocPickStep = 0;
/** 当前地图选点用途：重定位或导航目标。 */
let relocPickAction = "relocalize";
/** @type {{ x: number, y: number } | null} */
let relocPickAnchorWorld = null;
let relocPickHoverSx = null;
let relocPickHoverSy = null;

function activateView(target, persist = true) {
  const next = views[target] ? target : "monitor";
  if (contentEl) {
    contentEl.classList.toggle("content--monitor", next === "monitor");
  }
  menuButtons.forEach((b) => b.classList.toggle("active", b.dataset.view === next));
  Object.entries(views).forEach(([key, pane]) => {
    if (pane) {
      pane.classList.toggle("active", key === next);
    }
  });
  if (persist) {
    try {
      localStorage.setItem(ACTIVE_VIEW_KEY, next);
    } catch {
      /* ignore */
    }
  }
  if (window.location.hash !== `#${next}`) {
    history.replaceState(null, "", `#${next}`);
  }
}

function getInitialView() {
  const hashView = window.location.hash.replace(/^#/, "").trim();
  if (views[hashView]) {
    return hashView;
  }
  try {
    const savedView = localStorage.getItem(ACTIVE_VIEW_KEY);
    if (savedView && views[savedView]) {
      return savedView;
    }
  } catch {
    /* ignore */
  }
  return "monitor";
}

menuButtons.forEach((btn) => {
  btn.addEventListener("click", () => {
    activateView(btn.dataset.view);
  });
});

window.addEventListener("hashchange", () => {
  activateView(window.location.hash.replace(/^#/, "").trim(), false);
});

activateView(getInitialView(), false);

function isMappingFloor(f) {
  return typeof f === "string" && f.endsWith(MAPPING_SUFFIX);
}

function robotIdFromMappingFloor(f) {
  if (!isMappingFloor(f)) {
    return "";
  }
  return f.slice(0, -MAPPING_SUFFIX.length);
}

function updateMappingToolbar() {
  const row = document.getElementById("mapping-toolbar-row");
  if (!row) {
    return;
  }
  row.classList.toggle("is-active", isMappingFloor(activeFloor));
}

function addFloorOptions() {
  floorSelect.innerHTML = "";
  floors.forEach((floor) => {
    const option = document.createElement("option");
    option.value = floor;
    option.textContent = isMappingFloor(floor) ? `${floor} · 建图中` : floor;
    floorSelect.appendChild(option);
  });
}

async function fetchJson(path, options = undefined) {
  const res = await fetch(path, options);
  if (!res.ok) {
    let detail = "";
    try {
      const body = await res.json();
      detail = String((body && body.error) || "").trim();
    } catch {
      /* response was not JSON */
    }
    throw new Error(detail || `请求失败: ${path} (${res.status})`);
  }
  return res.json();
}

async function canReachApi(baseUrl, timeoutMs = 1200) {
  const ctrl = new AbortController();
  const timer = setTimeout(() => ctrl.abort(), timeoutMs);
  try {
    const res = await fetch(`${baseUrl}/api/floors`, { signal: ctrl.signal });
    return res.ok;
  } catch {
    return false;
  } finally {
    clearTimeout(timer);
  }
}

async function resolveApiBaseUrl() {
  if (window.API_BASE_URL) {
    API_BASE_URL = window.API_BASE_URL;
    return;
  }
  if (await canReachApi(API_BASE_URL)) {
    return;
  }

  const hosts = [
    window.location.hostname,
    "127.0.0.1",
    "localhost",
  ].filter(Boolean);
  const originPort = Number(window.location.port || 0);
  const candidatePorts = [8001, 8002, 8003, originPort + 1, originPort + 2].filter(
    (p) => Number.isInteger(p) && p > 0
  );
  const seen = new Set();
  for (const host of hosts) {
    for (const p of candidatePorts) {
      const base = `${window.location.protocol}//${host}:${p}`;
      if (seen.has(base)) {
        continue;
      }
      seen.add(base);
      if (await canReachApi(base)) {
        API_BASE_URL = base;
        return;
      }
    }
  }
}

async function fetchWebBootstrap() {
  webBootstrapData = await fetchJson(`${API_BASE_URL}/api/web/bootstrap`, {
    cache: "no-store",
  });
  if (Array.isArray(webBootstrapData.floors)) {
    floors = webBootstrapData.floors;
  }
  const cache = webBootstrapData.robot_status_cache;
  if (cache && Array.isArray(cache.items)) {
    robotStatusCacheItems = cache.items;
  }
  if (webBootstrapData.pose && typeof webBootstrapData.pose === "object") {
    latestSnapshot = webBootstrapData.pose;
  }
  return webBootstrapData;
}

async function postRobotCommand(payload) {
  const res = await fetch(`${API_BASE_URL}/api/robot/command`, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  let data = {};
  try {
    data = await res.json();
  } catch {
    /* ignore */
  }
  if (!res.ok) {
    throw new Error(data.error || `请求失败 (${res.status})`);
  }
  return data;
}

async function postRobotGoto(robotId, x, y, yaw, floorId = "") {
  const ctrl = new AbortController();
  const timer = setTimeout(() => ctrl.abort(), 30000);
  let res;
  let data = {};
  try {
    res = await fetch(`${API_BASE_URL}/api/robot/motion/goto`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ robot_id: robotId, x, y, yaw, floor_id: floorId }),
      signal: ctrl.signal,
    });
    try {
      data = await res.json();
    } catch {
      /* ignore */
    }
  } catch (err) {
    if (err && err.name === "AbortError") {
      throw new Error("导航请求超时，请检查导航 action server");
    }
    throw new Error("无法连接 Web 后端，请检查 Web 栈");
  } finally {
    clearTimeout(timer);
  }
  if (!res.ok) {
    throw new Error(data.error || `请求失败 (${res.status})`);
  }
  return data;
}

async function postGazeboSetModelState(payload) {
  const res = await fetch(`${API_BASE_URL}/api/gazebo/set_model_state`, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  let data = {};
  try {
    data = await res.json();
  } catch {
    /* ignore */
  }
  if (!res.ok) {
    throw new Error(data.error || `请求失败 (${res.status})`);
  }
  return data;
}

async function fetchJsonOptional(path, options = undefined) {
  const res = await fetch(path, options);
  if (res.status === 404) {
    return null;
  }
  if (!res.ok) {
    return null;
  }
  const payload = await res.json();
  return payload && payload.available === false ? null : payload;
}

async function fetchFloors(force = false) {
  if (!force && Array.isArray(floors) && floors.length > 0) {
    return;
  }
  const ts = Date.now();
  const data = await fetchJson(`${API_BASE_URL}/api/floors?_=${ts}`, {
    cache: "no-store",
  });
  floors = Array.isArray(data.floors) ? data.floors : [];
}

async function refreshFloorOptionsPreserveSelection() {
  const prev = floorSelect ? String(floorSelect.value || "") : "";
  await fetchFloors(true);
  addFloorOptions();
  if (floorSelect) {
    if (prev && floors.includes(prev)) {
      floorSelect.value = prev;
    } else if (activeFloor && floors.includes(activeFloor)) {
      floorSelect.value = activeFloor;
    }
  }
}

function parseYaml(text) {
  const lines = text.split("\n");
  const map = {};
  lines.forEach((line) => {
    const idx = line.indexOf(":");
    if (idx <= 0) {
      return;
    }
    const key = line.slice(0, idx).trim();
    const raw = line.slice(idx + 1).trim();
    map[key] = raw;
  });
  return map;
}

function parseOrigin(originText) {
  if (!originText) {
    return [0, 0, 0];
  }
  const normalized = originText.replace(/\[|\]/g, "");
  const items = normalized.split(",").map((s) => Number(s.trim()));
  if (items.length < 2 || Number.isNaN(items[0]) || Number.isNaN(items[1])) {
    return [0, 0, 0];
  }
  return [items[0], items[1], items[2] || 0];
}

function getMapOriginPose() {
  if (!activeMeta) {
    return { x: 0, y: 0, yaw: 0 };
  }
  const [ox, oy, legacyThird] = parseOrigin(activeMeta.origin);
  // YAML origin[2] is yaw; live mapping stores yaw in origin_yaw.
  const explicitYaw = Number(activeMeta.origin_yaw);
  const yaw =
    Number.isFinite(explicitYaw) && !Number.isNaN(explicitYaw) ? explicitYaw : Number(legacyThird || 0);
  return { x: ox, y: oy, yaw: Number.isFinite(yaw) ? yaw : 0 };
}

function getCanvasCssSize() {
  const w = canvas.clientWidth || mapWrapper.clientWidth || 900;
  const h = canvas.clientHeight || 560;
  return { w, h };
}

let mapResizeDebounceTimer = null;
function resizeCanvasToDisplay() {
  if (!mapWrapper) {
    return;
  }
  const { w, h } = (() => {
    const rect = mapWrapper.getBoundingClientRect();
    const width = Math.max(320, Math.floor(rect.width));
    const height = Math.max(400, Math.floor(rect.height));
    return { w: width, h: height };
  })();

  const dpr = window.devicePixelRatio || 1;
  const nextW = Math.floor(w * dpr);
  const nextH = Math.floor(h * dpr);
  // Changing canvas width/height clears the buffer; skip if layout size unchanged to avoid visible flash.
  if (
    canvas.width === nextW &&
    canvas.height === nextH &&
    canvas.style.width === `${w}px` &&
    canvas.style.height === `${h}px`
  ) {
    return;
  }
  canvas.width = nextW;
  canvas.height = nextH;
  canvas.style.width = `${w}px`;
  canvas.style.height = `${h}px`;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  renderScene();
}

function scheduleResizeCanvasToDisplay() {
  if (mapResizeDebounceTimer) {
    clearTimeout(mapResizeDebounceTimer);
  }
  mapResizeDebounceTimer = setTimeout(() => {
    mapResizeDebounceTimer = null;
    resizeCanvasToDisplay();
  }, 80);
}

/**
 * Build grayscale bitmap from PGM once per floor (avoids per-frame distortion / heavy work).
 */
function buildMapBitmap(pgm, options = {}) {
  const { flipY = false } = options;
  const { width, height, maxVal, data } = pgm;
  const c = document.createElement("canvas");
  c.width = width;
  c.height = height;
  const cctx = c.getContext("2d");
  const imageData = cctx.createImageData(width, height);
  for (let y = 0; y < height; y += 1) {
    for (let x = 0; x < width; x += 1) {
      const srcY = flipY ? height - 1 - y : y;
      const src = srcY * width + x;
      const v = Math.round((data[src] / maxVal) * 255);
      const p = (y * width + x) * 4;
      imageData.data[p] = v;
      imageData.data[p + 1] = v;
      imageData.data[p + 2] = v;
      imageData.data[p + 3] = 255;
    }
  }
  cctx.putImageData(imageData, 0, 0);
  return c;
}

function buildSemanticBitmapFromDataUrl(dataUrl) {
  return new Promise((resolve, reject) => {
    if (!dataUrl) { resolve(null); return; }
    const image = new Image();
    image.onload = () => {
      const c = document.createElement("canvas");
      c.width = image.naturalWidth;
      c.height = image.naturalHeight;
      c.getContext("2d").drawImage(image, 0, 0);
      resolve(c);
    };
    image.onerror = () => reject(new Error("语义地图图片加载失败"));
    image.src = dataUrl;
  });
}

function createBlankSemanticCanvas() {
  if (!activePgm) return null;
  const c = document.createElement("canvas");
  c.width = activePgm.width;
  c.height = activePgm.height;
  const cctx = c.getContext("2d");
  cctx.fillStyle = "#ffffff";
  cctx.fillRect(0, 0, c.width, c.height);
  return c;
}

function cloneMapPointRows(rows) {
  return (Array.isArray(rows) ? rows : []).map((point) => ({ ...point }));
}

function cloneCanvasElement(source) {
  if (!source) return null;
  const clone = document.createElement("canvas");
  clone.width = source.width;
  clone.height = source.height;
  clone.getContext("2d").drawImage(source, 0, 0);
  return clone;
}

function captureCanvasSnapshot(source) {
  if (!source) return null;
  const image = source.getContext("2d").getImageData(0, 0, source.width, source.height);
  return { width: source.width, height: source.height, data: new Uint8ClampedArray(image.data) };
}

function restoreCanvasSnapshot(target, snapshot) {
  if (!snapshot) return target;
  const canvasTarget = target && target.width === snapshot.width && target.height === snapshot.height
    ? target
    : document.createElement("canvas");
  canvasTarget.width = snapshot.width;
  canvasTarget.height = snapshot.height;
  const targetCtx = canvasTarget.getContext("2d");
  const image = targetCtx.createImageData(snapshot.width, snapshot.height);
  image.data.set(snapshot.data);
  targetCtx.putImageData(image, 0, 0);
  return canvasTarget;
}

function clearMapEditorUndoHistory() {
  mapEditorUndoStack.length = 0;
  mapEditorUndoBytes = 0;
  syncMapEditorUi();
}

function pushMapEditorUndoSnapshot(layer) {
  if (!layer) return;
  const snapshot = { layer, dirtyLayers: Array.from(mapEditorDirtyLayers), byteSize: 0 };
  if (layer === "points") {
    snapshot.points = cloneMapPointRows(mapPoints);
    snapshot.byteSize = Math.max(1024, JSON.stringify(snapshot.points).length * 2);
  } else {
    const source = layer === "semantic" ? semanticEditCanvas : mapBitmap;
    snapshot.canvas = captureCanvasSnapshot(source);
    if (!snapshot.canvas) return;
    snapshot.byteSize = snapshot.canvas.data.byteLength;
  }
  mapEditorUndoStack.push(snapshot);
  mapEditorUndoBytes += snapshot.byteSize;
  while (mapEditorUndoStack.length > 1 && (mapEditorUndoStack.length > MAP_EDITOR_UNDO_LIMIT || mapEditorUndoBytes > MAP_EDITOR_UNDO_MAX_BYTES)) {
    const removed = mapEditorUndoStack.shift();
    mapEditorUndoBytes -= removed.byteSize || 0;
  }
  syncMapEditorUi();
}

function undoMapEditorChange() {
  const snapshot = mapEditorUndoStack.pop();
  if (!snapshot) {
    if (mapEditorMessage) mapEditorMessage.textContent = "没有可撤销的修改";
    return;
  }
  mapEditorUndoBytes = Math.max(0, mapEditorUndoBytes - (snapshot.byteSize || 0));
  if (snapshot.layer === "points") {
    mapPoints = cloneMapPointRows(snapshot.points);
    renderMapWaypointList();
  } else if (snapshot.layer === "semantic") {
    semanticEditCanvas = restoreCanvasSnapshot(semanticEditCanvas, snapshot.canvas);
  } else {
    mapBitmap = restoreCanvasSnapshot(mapBitmap, snapshot.canvas);
  }
  mapEditorDirtyLayers.clear();
  snapshot.dirtyLayers.forEach((layer) => mapEditorDirtyLayers.add(layer));
  mapEditorDirty = mapEditorDirtyLayers.size > 0;
  syncMapEditorUi();
  renderScene();
  if (mapEditorMessage) mapEditorMessage.textContent = "已撤销上一步修改";
}

function discardMapEditorChanges() {
  if (!mapEditorDirty || !activePgm) return;
  if (!window.confirm("确定放弃当前地图的全部未保存修改吗？")) return;
  mapBitmap = buildMapBitmap(activePgm);
  semanticEditCanvas = semanticBitmap ? cloneCanvasElement(semanticBitmap) : createBlankSemanticCanvas();
  mapPoints = cloneMapPointRows(savedMapPoints);
  mapEditorDirtyLayers.clear();
  mapEditorDirty = false;
  clearMapEditorUndoHistory();
  renderMapWaypointList();
  renderScene();
  if (mapEditorMessage) mapEditorMessage.textContent = "已取消全部未保存修改";
}

async function loadActiveMapAssets(floor = activeFloor, sequence = floorLoadSequence) {
  semanticBitmap = null;
  semanticEditCanvas = null;
  mapPoints = [];
  savedMapPoints = [];
  clearMapEditorUndoHistory();
  semanticLegend = [];
  if (!activeFloor || isMappingFloor(activeFloor)) {
    renderMapWaypointList();
    return;
  }
  const assets = await fetchJson(`${API_BASE_URL}/api/maps/${encodeURIComponent(floor)}/assets`, { cache: "no-store" });
  const bitmap = await buildSemanticBitmapFromDataUrl(assets.semantic_png || "");
  if (sequence !== floorLoadSequence || floor !== activeFloor) return;
  mapPoints = cloneMapPointRows(Array.isArray(assets.points) ? assets.points : []);
  savedMapPoints = cloneMapPointRows(mapPoints);
  const labels = assets.semantic_legend && Array.isArray(assets.semantic_legend.labels)
    ? assets.semantic_legend.labels : [];
  semanticLegend = labels;
  semanticBitmap = bitmap;
  semanticEditCanvas = semanticBitmap ? cloneCanvasElement(semanticBitmap) : createBlankSemanticCanvas();
  clearMapEditorUndoHistory();
  renderSemanticLabelOptions();
  renderMapWaypointList();
}

function normalizeSemanticColor(value) {
  const color = String(value || "").trim();
  return color.length === 7 && /^#[0-9a-fA-F]{6}/.test(color) ? color.toLowerCase() : "#ffffff";
}

function semanticTextColor(color) {
  const normalized = normalizeSemanticColor(color).slice(1);
  const r = parseInt(normalized.slice(0, 2), 16);
  const g = parseInt(normalized.slice(2, 4), 16);
  const b = parseInt(normalized.slice(4, 6), 16);
  return (r * 299 + g * 587 + b * 114) / 1000 > 150 ? "#0f172a" : "#f8fafc";
}

function updateSemanticLabelPreview() {
  if (!mapEditorSemanticLabel) return;
  const option = mapEditorSemanticLabel.selectedOptions && mapEditorSemanticLabel.selectedOptions[0];
  const color = normalizeSemanticColor(mapEditorSemanticLabel.value);
  const name = option && option.dataset.semanticName ? option.dataset.semanticName : "未命名语义";
  if (mapEditorSemanticSwatch) mapEditorSemanticSwatch.style.backgroundColor = color;
  if (mapEditorSemanticName) mapEditorSemanticName.textContent = name + " · " + color;
  mapEditorSemanticLabel.style.borderColor = color;
}

function renderSemanticLabelOptions() {
  if (!mapEditorSemanticLabel) return;
  const fallback = [
    { id: "background", name: "背景/未标注", color: "#ffffff" },
    { id: "obstacle", name: "障碍/墙体", color: "#000000" },
    { id: "elevator", name: "电梯区域", color: "#6c5ce7" },
    { id: "corridor", name: "走廊", color: "#f39c12" },
  ];
  const labels = semanticLegend.length ? semanticLegend : fallback;
  mapEditorSemanticLabel.innerHTML = "";
  labels.forEach((label, index) => {
    const option = document.createElement("option");
    const color = normalizeSemanticColor(label.color);
    const name = String(label.name || label.id || ("语义标签 " + (index + 1)));
    option.value = color;
    option.textContent = name + " · " + color;
    option.dataset.semanticName = name;
    option.style.backgroundColor = color;
    option.style.color = semanticTextColor(color);
    mapEditorSemanticLabel.appendChild(option);
  });
  updateSemanticLabelPreview();
}

function pointTypeLabel(type) {
  return type === "elevator" || type === "elevator_inside" ? "电梯内点" : type === "elevator_waiting" ? "电梯等待点" : type === "standby" ? "待机点" : type === "relocalization" ? "重定位点" : "自定义点位";
}

function visibleMapPoints() {
  const editingPoints = mapEditorActive && mapEditorLayer && mapEditorLayer.value === "points";
  const showAllPoints = customPointsToggle && customPointsToggle.checked;
  return editingPoints || showAllPoints ? mapPoints : [];
}

function syncMapEditorUi() {
  const dialogOpen = Boolean(mapEditorDialog && !mapEditorDialog.hidden);
  if (mapEditorBackdrop) mapEditorBackdrop.hidden = !dialogOpen;
  if (btnMapEditorOpen) {
    btnMapEditorOpen.textContent = mapEditorDirty ? "地图编辑 · 未保存" : "地图编辑";
    btnMapEditorOpen.classList.toggle("has-unsaved", mapEditorDirty);
    btnMapEditorOpen.setAttribute("aria-expanded", String(dialogOpen));
  }
  if (mapEditorFloor) mapEditorFloor.textContent = activeFloor && !isMappingFloor(activeFloor) ? activeFloor : "未选择已保存地图";
  if (mapWrapper) mapWrapper.classList.toggle("map-edit-mode", mapEditorActive);
  if (btnMapEditorToggle) btnMapEditorToggle.textContent = mapEditorActive ? "暂停编辑" : "继续编辑";
  if (btnMapEditorUndo) btnMapEditorUndo.disabled = mapEditorUndoStack.length === 0;
  if (btnMapEditorCancel) btnMapEditorCancel.disabled = !mapEditorDirty;
  if (btnMapEditorSave) btnMapEditorSave.disabled = !mapEditorDirty;
}

function setMapEditorActive(active) {
  mapEditorActive = Boolean(active && activePgm && !isMappingFloor(activeFloor));
  mapEditorPainting = false;
  mapEditorMovedPointId = "";
  syncMapEditorUi();
  renderScene();
}

function setMapEditorDialogOpen(open) {
  if (!mapEditorDialog) return false;
  if (open && (!activePgm || isMappingFloor(activeFloor))) {
    if (mapStatus) mapStatus.textContent = "地图编辑仅支持已保存地图，请先选择地图";
    return false;
  }
  mapEditorDialog.hidden = !open;
  if (!open && relocPickAction === "waypoint") {
    mapEditorResumeAfterPick = false;
    relocPickAction = "relocalize";
    resetRelocPickState("");
    if (relocPickToggle) {
      relocPickToggle.checked = false;
      syncRelocPickCursorClass();
    }
  }
  setMapEditorActive(open);
  syncMapEditorUi();
  if (open && mapEditorLayer) mapEditorLayer.focus();
  return true;
}

function markMapEditorDirty(layer) {
  if (layer) mapEditorDirtyLayers.add(layer);
  mapEditorDirty = mapEditorDirtyLayers.size > 0;
  syncMapEditorUi();
}

function clearMapEditorDirty(layer) {
  if (layer) mapEditorDirtyLayers.delete(layer);
  else mapEditorDirtyLayers.clear();
  mapEditorDirty = mapEditorDirtyLayers.size > 0;
  syncMapEditorUi();
}

function drawMapPointsOverlay() {
  visibleMapPoints().forEach((point) => {
    const pix = worldToMapPixels(point);
    if (!pix) return;
    const { sx, sy } = mapPixelToScreen(pix.mapX, pix.mapY);
    const color = point.type === "elevator" || point.type === "elevator_inside" ? "#a78bfa" : point.type === "elevator_waiting" ? "#f472b6" : point.type === "standby" ? "#22c55e" : point.type === "relocalization" ? "#38bdf8" : "#fb923c";
    ctx.save();
    ctx.fillStyle = color;
    ctx.strokeStyle = "#0f172a";
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(sx, sy, point.type === "custom" || point.type === "relocalization" ? 5 : 7, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    const label = String(window.OpenDeliveryI18n?.pointName(point) || point.name || point.id);
    const labelX = sx + 9;
    const labelBaseline = sy - 7;
    ctx.font = '11px "Fira Code", monospace';
    const labelWidth = Math.ceil(ctx.measureText(label).width) + 10;
    const labelTop = labelBaseline - 12;
    ctx.fillStyle = "rgba(15, 23, 42, 0.88)";
    ctx.strokeStyle = color;
    ctx.lineWidth = 1;
    ctx.beginPath();
    if (typeof ctx.roundRect === "function") ctx.roundRect(labelX - 5, labelTop, labelWidth, 17, 5);
    else ctx.rect(labelX - 5, labelTop, labelWidth, 17);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = "#f8fafc";
    ctx.fillText(label, labelX, labelBaseline);
    ctx.restore();
  });
}

function renderMapWaypointList() {
  if (!mapWaypointList) return;
  if (!mapPoints.length) { mapWaypointList.innerHTML = '<span class="reloc-message-block">本地图暂无点位</span>'; return; }
  mapWaypointList.innerHTML = mapPoints.map((point) => `<div class="map-waypoint-item"><span><strong>${escapeHtml(window.OpenDeliveryI18n?.pointName(point) || point.name || point.id)}</strong>${escapeHtml(pointTypeLabel(point.type))} · ${Number(point.x).toFixed(2)}, ${Number(point.y).toFixed(2)}</span><button type="button" data-delete-map-point="${escapeHtml(point.id)}">删除</button></div>`).join("");
}

async function saveMapPoints() {
  if (!activeFloor || isMappingFloor(activeFloor)) throw new Error("请先选择已保存地图");
  const out = await fetchJson(`${API_BASE_URL}/api/maps/${encodeURIComponent(activeFloor)}/assets/points`, {
    method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ points: mapPoints }),
  });
  mapPoints = cloneMapPointRows(Array.isArray(out.points) ? out.points : mapPoints);
  savedMapPoints = cloneMapPointRows(mapPoints);
  clearMapEditorDirty("points");
  renderMapWaypointList(); renderScene();
  return out;
}

function nextMapPointId(name) {
  const base = String(name || "point").trim().toLowerCase().replace(/[^a-z0-9_-]+/g, "_").replace(/^_+|_+$/g, "") || "point";
  let id = base, n = 2;
  while (mapPoints.some((point) => point.id === id)) { id = `${base}_${n}`; n += 1; }
  return id;
}

function resetViewToFit() {
  if (!activePgm || !mapBitmap) {
    return;
  }
  const { w, h } = getCanvasCssSize();
  const mw = activePgm.width;
  const mh = activePgm.height;
  const margin = 0.98;
  viewScale = Math.min((w / mw) * margin, (h / mh) * margin);
  viewPanX = (w - mw * viewScale) / 2;
  viewPanY = (h - mh * viewScale) / 2;
}

function clampViewScale() {
  viewScale = Math.min(ZOOM_MAX, Math.max(ZOOM_MIN, viewScale));
}

/** Map image pixel (origin top-left, y down) from world pose */
function worldToMapPixels(pose) {
  if (!activePgm || !activeMeta || !pose) {
    return null;
  }
  const resolution = Number(activeMeta.resolution);
  if (!resolution || Number.isNaN(resolution)) {
    return null;
  }
  const { x: ox, y: oy, yaw } = getMapOriginPose();
  const dx = Number(pose.x) - ox;
  const dy = Number(pose.y) - oy;
  const cosYaw = Math.cos(yaw);
  const sinYaw = Math.sin(yaw);
  // p_grid = R(-yaw) * (p_map - origin)
  const gx = (cosYaw * dx + sinYaw * dy) / resolution;
  const gy = (-sinYaw * dx + cosYaw * dy) / resolution;
  const mapX = gx;
  const mapY = activePgm.height - gy;
  return { mapX, mapY };
}

/** 地图像素 (左上原点、y 向下) → 世界坐标 (与 worldToMapPixels 互逆) */
function mapPixelsToWorld(mapX, mapY) {
  if (!activePgm || !activeMeta) {
    return null;
  }
  const resolution = Number(activeMeta.resolution);
  if (!resolution || Number.isNaN(resolution)) {
    return null;
  }
  const { x: ox, y: oy, yaw } = getMapOriginPose();
  const gx = mapX * resolution;
  const gy = (activePgm.height - mapY) * resolution;
  const cosYaw = Math.cos(yaw);
  const sinYaw = Math.sin(yaw);
  // p_map = R(yaw) * p_grid + origin
  const x = ox + cosYaw * gx - sinYaw * gy;
  const y = oy + sinYaw * gx + cosYaw * gy;
  return { x, y };
}

function mapPixelToScreen(mapX, mapY) {
  return {
    sx: viewPanX + mapX * viewScale,
    sy: viewPanY + mapY * viewScale,
  };
}

function screenToMapPixel(sx, sy) {
  return {
    mapX: (sx - viewPanX) / viewScale,
    mapY: (sy - viewPanY) / viewScale,
  };
}

function drawGridScreen() {
  if (!gridToggle.checked || !activePgm) {
    return;
  }
  const mw = activePgm.width;
  const mh = activePgm.height;
  const { w, h } = getCanvasCssSize();
  const resolution = Number(activeMeta && activeMeta.resolution);
  if (!Number.isFinite(resolution) || resolution <= 0) {
    return;
  }

  ctx.save();
  ctx.lineWidth = 1;
  const gridMapPx = 0.5 / resolution;

  const x0 = Math.max(0, viewPanX);
  const y0 = Math.max(0, viewPanY);
  const x1 = Math.min(w, viewPanX + mw * viewScale);
  const y1 = Math.min(h, viewPanY + mh * viewScale);

  const startMx = Math.floor(screenToMapPixel(x0, y0).mapX / gridMapPx) * gridMapPx;
  const startMy = Math.floor(screenToMapPixel(x0, y0).mapY / gridMapPx) * gridMapPx;

  for (let mx = startMx; mx <= mw; mx += gridMapPx) {
    const { sx } = mapPixelToScreen(mx, 0);
    if (sx < x0 - 1 || sx > x1 + 1) {
      continue;
    }
    ctx.strokeStyle = Math.round(mx / gridMapPx) % 2 === 0 ? "rgba(34, 197, 94, 0.38)" : "rgba(34, 197, 94, 0.22)";
    ctx.beginPath();
    ctx.moveTo(sx, y0);
    ctx.lineTo(sx, y1);
    ctx.stroke();
  }
  for (let my = startMy; my <= mh; my += gridMapPx) {
    const { sy } = mapPixelToScreen(0, my);
    if (sy < y0 - 1 || sy > y1 + 1) {
      continue;
    }
    ctx.strokeStyle = Math.round(my / gridMapPx) % 2 === 0 ? "rgba(34, 197, 94, 0.38)" : "rgba(34, 197, 94, 0.22)";
    ctx.beginPath();
    ctx.moveTo(x0, sy);
    ctx.lineTo(x1, sy);
    ctx.stroke();
  }
  ctx.restore();
}

function drawRobotAtScreen(sx, sy, yaw, name, localization) {
  const isLost = localization === "lost";
  ctx.save();
  ctx.translate(sx, sy);
  ctx.rotate(-(yaw || 0));
  // robot.svg 美术坐标与地图 yaw 差 90°，顺时针补正（canvas 正角为顺时针）
  ctx.rotate(Math.PI / 2);
  if (isLost) {
    ctx.globalAlpha = 0.55;
  }
  if (robotIconLoaded) {
    const size = 28;
    ctx.drawImage(robotIcon, -size / 2, -size / 2, size, size);
  } else {
    ctx.fillStyle = "#ef4444";
    ctx.strokeStyle = "#fecaca";
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(10, 0);
    ctx.lineTo(-8, -6);
    ctx.lineTo(-4, 0);
    ctx.lineTo(-8, 6);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
  }
  ctx.restore();
  ctx.globalAlpha = 1;

  if (name) {
    ctx.save();
    ctx.font = "12px 'Fira Code', 'Noto Sans SC', sans-serif";
    ctx.textAlign = "center";
    ctx.textBaseline = "bottom";
    const labelY = sy - 20;
    const text = isLost ? `${String(name)} · 丢失` : String(name);
    const metrics = ctx.measureText(text);
    const pad = 4;
    const tw = metrics.width + pad * 2;
    const th = 18;
    const lx = sx - tw / 2;
    const ly = labelY - th + 4;
    ctx.fillStyle = "rgba(15, 23, 42, 0.88)";
    ctx.strokeStyle = isLost ? "rgba(251, 191, 36, 0.75)" : "rgba(34, 197, 94, 0.5)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    if (typeof ctx.roundRect === "function") {
      ctx.roundRect(lx, ly, tw, th, 4);
    } else {
      ctx.rect(lx, ly, tw, th);
    }
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = "#e5e7eb";
    ctx.fillText(text, sx, labelY - 2);
    ctx.restore();
  }
}

function saveMonitorCheckboxPrefs() {
  try {
    localStorage.setItem(
      MONITOR_CHECKBOXES_KEY,
      JSON.stringify({
        grid: !!(gridToggle && gridToggle.checked),
        scan2d: !!(scan2dToggle && scan2dToggle.checked),
        plannedPath: !!(plannedPathToggle && plannedPathToggle.checked),
        semanticMap: !!(semanticMapToggle && semanticMapToggle.checked),
        customPoints: !!(customPointsToggle && customPointsToggle.checked),
        relocPick: !!(relocPickToggle && relocPickToggle.checked),
      })
    );
  } catch {
    /* quota / private mode */
  }
}

function loadAndApplyMonitorCheckboxPrefs() {
  try {
    const raw = localStorage.getItem(MONITOR_CHECKBOXES_KEY);
    if (!raw) {
      return;
    }
    const p = JSON.parse(raw);
    if (!p || typeof p !== "object") {
      return;
    }
    if (gridToggle && typeof p.grid === "boolean") {
      gridToggle.checked = p.grid;
    }
    if (scan2dToggle && typeof p.scan2d === "boolean") {
      scan2dToggle.checked = p.scan2d;
    }
    if (plannedPathToggle && typeof p.plannedPath === "boolean") {
      plannedPathToggle.checked = p.plannedPath;
    }
    if (semanticMapToggle && typeof p.semanticMap === "boolean") { semanticMapToggle.checked = p.semanticMap; }
    if (customPointsToggle && typeof p.customPoints === "boolean") { customPointsToggle.checked = p.customPoints; }
    if (relocPickToggle && typeof p.relocPick === "boolean") {
      relocPickToggle.checked = p.relocPick;
    }
  } catch {
    /* ignore */
  }
  syncRelocPickCursorClass();
}

function saveFloorPreference(floor) {
  if (!floor) {
    return;
  }
  try {
    localStorage.setItem(FLOOR_PREF_KEY, String(floor));
  } catch {
    /* ignore */
  }
}

function loadMapNamePreference() {
  try {
    return localStorage.getItem(MAP_NAME_PREF_KEY) || "";
  } catch {
    return "";
  }
}

function saveMapNamePreference(v) {
  try {
    localStorage.setItem(MAP_NAME_PREF_KEY, v);
  } catch {
    /* ignore */
  }
}

async function fetchRosNodesStatus() {
  // Debug view: backend aggregates node list + lifecycle capability.
  const ctrl = new AbortController();
  const timer = setTimeout(() => ctrl.abort(), 8000);
  try {
    const res = await fetch(`${API_BASE_URL}/api/ros/debug/nodes`, { signal: ctrl.signal });
    if (res.status === 404) {
      return null;
    }
    if (!res.ok) {
      return null;
    }
    return await res.json();
  } catch {
    return null;
  } finally {
    clearTimeout(timer);
  }
}

async function transitionLifecycle(robotId, component, transition) {
  const res = await fetch(`${API_BASE_URL}/api/ros/lifecycle/transition`, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ robot_id: robotId, component, transition }),
  });
  let payload = {};
  try {
    payload = await res.json();
  } catch {
    /* ignore */
  }
  if (!res.ok) {
    throw new Error(payload.error || `请求失败 (${res.status})`);
  }
  return payload;
}

async function setNodeLifecycle(nodeName, transition) {
  const res = await fetch(`${API_BASE_URL}/api/ros/debug/nodes/lifecycle_set`, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ node_name: nodeName, transition }),
  });
  let payload = {};
  try {
    payload = await res.json();
  } catch {
    /* ignore */
  }
  if (!res.ok) {
    throw new Error(payload.error || `请求失败 (${res.status})`);
  }
  return payload;
}

async function killDiscoveredRosNode(nodeName) {
  const res = await fetch(`${API_BASE_URL}/api/ros/nodes/discovered/kill`, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ node_name: nodeName }),
  });
  let payload = {};
  try {
    payload = await res.json();
  } catch {
    /* ignore */
  }
  if (!res.ok) {
    throw new Error(payload.error || `请求失败 (${res.status})`);
  }
  return payload;
}

async function startupSelectedRobot(robotId, simMode = "sim") {
  const res = await fetch(`${API_BASE_URL}/api/ros/lifecycle/startup`, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ robot_id: robotId, sim_mode: simMode }),
  });
  let payload = {};
  try {
    payload = await res.json();
  } catch {
    /* ignore */
  }
  if (!res.ok) {
    throw new Error(payload.error || `请求失败 (${res.status})`);
  }
  return payload;
}

async function shutdownSelectedRobot(robotId) {
  const res = await fetch(`${API_BASE_URL}/api/ros/lifecycle/shutdown`, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ robot_id: robotId }),
  });
  let payload = {};
  try {
    payload = await res.json();
  } catch {
    /* ignore */
  }
  if (!res.ok) {
    throw new Error(payload.error || `请求失败 (${res.status})`);
  }
  return payload;
}

async function cancelSimBringupForRobot(robotId) {
  const rid = String(robotId || "").trim();
  if (!rid) {
    return;
  }
  try {
    await fetch(`${API_BASE_URL}/api/ros/lifecycle/startup-cancel`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ robot_id: rid }),
    });
  } catch {
    /* ignore */
  }
}

async function runSimBringupForRobot(rid) {
  if (!rid) {
    return;
  }
  if (simBringupInFlightByRobot[rid]) {
    return;
  }
  if (pruneStaleSimOnlinePhaseIfNeeded(rid)) {
    persistSimBringupPhasesToSession();
  }
  simBringupInFlightByRobot[rid] = true;
  delete simPostOfflineButtonUntilByRobot[rid];
  simBringupPhaseByRobot[rid] = "starting";
  simBringupGlobalStartingId = rid;
  renderRobotPresencePanel();
  try {
    await startupSelectedRobot(rid, "sim");
    // Backend may mark robot_status as mapping quickly; refresh floor labels early.
    try {
      await refreshFloorOptionsPreserveSelection();
    } catch {
      /* ignore */
    }
    // API 仅触发 sim_bringup.sh；按钮保持「仿真上线...」直到 /{id}/robot_status 心跳在线（见 renderRobotPresencePanel）
    const deadline = Date.now() + 120000;
    while (Date.now() < deadline) {
      await fetchRobotStatusCache();
      try {
        latestSnapshot = await fetchJson(`${API_BASE_URL}/api/robot/pose`);
      } catch {
        /* ignore */
      }
      renderRobotPresencePanel();
      const rows = mergePresenceRows();
      const row = rows.find((x) => x.id === rid);
      if (row && row.online) {
        try {
          await refreshFloorOptionsPreserveSelection();
        } catch {
          /* ignore */
        }
        appendLog(`仿真 ${rid}：已收到 /${rid}/robot_status`);
        break;
      }
      if (simBringupPhaseByRobot[rid] !== "starting") {
        break;
      }
      await new Promise((resolve) => setTimeout(resolve, 400));
    }
    if (simBringupPhaseByRobot[rid] === "starting") {
      simBringupPhaseByRobot[rid] = "idle";
      await cancelSimBringupForRobot(rid);
      appendLog(
        `仿真 ${rid}：120s 内未收到 robot_status，已恢复按钮；请查看 backend/logs/managed_${rid}.log 与 sim_bringup.sh 日志`
      );
    }
  } catch (e) {
    simBringupPhaseByRobot[rid] = "idle";
    await cancelSimBringupForRobot(rid);
    throw e;
  } finally {
    simBringupInFlightByRobot[rid] = false;
    simBringupGlobalStartingId = "";
    renderRobotPresencePanel();
    refreshRosNodesStatus().catch(() => {});
  }
}

function renderRosNodesStatus(data) {
  if (!rosRobotGroups || !rosNodesSummary) {
    return;
  }

  if (!data) {
    rosNodesSummary.textContent = "状态: 无法连接后端";
    rosRobotGroups.innerHTML = "";
    return;
  }

  const nodes = Array.isArray(data.nodes) ? data.nodes : [];
  const packageLabel = {
    simulate: "仿真",
    slam: "slam",
    system: "system",
    nav2: "navigation",
    web_backend: "web_backend",
    other: "other",
  };
  const classifyRobot = (nodeName) => {
    const raw = String(nodeName || "");
    const legacyRecorder = raw.match(/^\/robot_log_recorder_(robot[0-9a-z_-]*)$/i);
    if (legacyRecorder) return legacyRecorder[1];
    if (raw === "/open_delivery_web_tf_bridge") return "web_backend";
    if (raw.startsWith("/drawn_model/topdown_camera/")) return "simulation";
    const m = raw.match(/^\/([^/]+)\//);
    if (!m) {
      return /\/(gazebo|spawn_entity|robot_state_publisher|joint_state_publisher)$/.test(raw)
        ? "simulation"
        : "system";
    }
    const rid = String(m[1] || "").trim();
    if (/^robot[0-9a-z_-]*$/i.test(rid)) return rid;
    return "system";
  };
  const classifyPackage = (nodeName) => {
    const n = String(nodeName || "");
    if (n === "/open_delivery_web_tf_bridge") {
      return "web_backend";
    }
    // System ownership takes precedence over the physical child namespace.
    if (/\/(heartbeat|health_monitor|task_manager|semantic_location_query|map_server|robot_log_recorder(?:_robot[0-9a-z_-]*)?|log_bag)$/.test(n)) {
      return "system";
    }
    if (
      n.includes("/navigation/") ||
      /\/(bt_navigator|planner_server|controller_server|recoveries_server|waypoint_follower|behavior_server|smoother_server|velocity_smoother)$/.test(n) ||
      n.includes("/costmap")
    ) {
      return "nav2";
    }
    if (
      n.includes("/simulate/") ||
      n.startsWith("/drawn_model/topdown_camera/") ||
      /\/(gazebo|spawn_entity|robot_state_publisher|joint_state_publisher|diff_drive_controller|laser_controller|imu_plugin|camera_controller)$/.test(n)
    ) {
      return "simulate";
    }
    if (n.includes("/slam/")) {
      return "slam";
    }
    return "other";
  };
  const isAuxiliaryNode = (nodeName) =>
    /\/(transform_listener_impl_[^/]+|[^/]+_rclcpp_node|tf_listener|tf_static_listener)$/.test(
      String(nodeName || "")
    );

  const robotMap = new Map();
  nodes.forEach((n) => {
    const name = String(n && n.name ? n.name : "").trim();
    if (!name) return;
    const rid = classifyRobot(name);
    const pkg = classifyPackage(name);
    if (!robotMap.has(rid)) {
      robotMap.set(rid, { id: rid, packages: new Map(), count: 0 });
    }
    const group = robotMap.get(rid);
    if (!group.packages.has(pkg)) group.packages.set(pkg, []);
    group.packages.get(pkg).push(n);
    group.count += 1;
  });
  const robotGroups = Array.from(robotMap.values()).sort((a, b) => a.id.localeCompare(b.id));
  rosNodesSummary.textContent = `机器人组: ${robotGroups.length} · 节点总数: ${nodes.length}`;

  const renderNodeCard = (n) => {
    const name = String(n && n.name ? n.name : "");
    const lifecycle = n && n.lifecycle ? n.lifecycle : {};
    const lcAvailable = !!lifecycle.available;
    const lcState = String(lifecycle.state || (lcAvailable ? "unknown" : "missing"));
    const statusClass = n && n.running ? "running" : "stopped";
    const transitions = Array.isArray(n && n.lifecycle_transitions) ? n.lifecycle_transitions : [];
    const lcButtons = transitions
      .map(
        (transition) =>
          `<button type="button" data-node-lifecycle="1" data-node-name="${escapeHtml(
            name
          )}" data-transition="${escapeHtml(transition)}"${lcAvailable ? "" : " disabled"}>${escapeHtml(
            transition
          )}</button>`
      )
      .join("");
    const killDisabled = !(n && n.can_kill);
    const lifecycleMeta = transitions.length
      ? `<div class="ros-node-meta">Lifecycle: <code>${escapeHtml(lcState)}</code> ${
          lcAvailable ? "" : "（不可用）"
        }</div>`
      : `<div class="ros-node-meta">Lifecycle: <code>n/a</code>（该模块暂不开放）</div>`;
    const lifecycleActions = transitions.length
      ? `<div class="ros-node-actions">
          ${lcButtons || '<button type="button" disabled>lifecycle 不可用</button>'}
        </div>`
      : "";
    const auxiliaryClass = isAuxiliaryNode(name) ? " ros-node-card--auxiliary" : "";
    return `
      <article class="ros-node-card ${n && n.running ? "" : "ros-node-card--missing"}${auxiliaryClass}">
        <div class="ros-node-head">
          <div class="ros-node-head__titles">
            <strong><code>${escapeHtml(name)}</code></strong>
          </div>
          <span class="ros-node-badge ${statusClass}">${n && n.running ? "运行中" : "未运行"}</span>
        </div>
        ${lifecycleMeta}
        <div class="ros-node-controls">
          ${lifecycleActions}
          <div class="ros-node-actions">
            <button type="button" data-node-kill="1" data-node-name="${escapeHtml(name)}"${
      killDisabled ? " disabled" : ""
    }>kill</button>
          </div>
        </div>
      </article>
    `;
  };

  rosRobotGroups.innerHTML = robotGroups
    .map((group) => {
      const pkgOrder = ["simulate", "slam", "system", "nav2", "web_backend", "other"];
      const pkgBlocks = pkgOrder
        .filter((kind) => group.packages.has(kind))
        .map((kind) => {
          const items = group.packages.get(kind) || [];
          return `
            <div class="ros-package-block">
              <div class="ros-package-title">${escapeHtml(packageLabel[kind] || kind)} · ${items.length}</div>
              <div class="ros-nodes-list">
                ${items.map(renderNodeCard).join("")}
              </div>
            </div>
          `;
        })
        .join("");
      return `
        <section class="ros-robot-group">
          <div class="ros-section-title">
            ${escapeHtml(group.id)}
            <span class="ros-section-trace"> · ${group.count} nodes</span>
          </div>
          ${pkgBlocks || '<div class="ros-node-meta">暂无节点</div>'}
        </section>
      `;
    })
    .join("");
}

function setRosNodeButtonsDisabled(disabled) {
  if (rosRobotGroups) {
    rosRobotGroups.querySelectorAll("button[data-node-lifecycle], button[data-node-kill]").forEach((b) => {
      b.disabled = disabled;
    });
  }
  if (btnRosNodesRefresh) {
    btnRosNodesRefresh.disabled = disabled;
  }
}

async function refreshRosNodesStatus() {
  const data = await fetchRosNodesStatus();
  renderRosNodesStatus(data);
  if (rosNodesError) {
    rosNodesError.textContent = data && data.last_error ? String(data.last_error) : "";
  }
}

function initRosNodesPage() {
  if (!rosRobotGroups) {
    return;
  }
  if (btnRosNodesRefresh) {
    btnRosNodesRefresh.addEventListener("click", () => {
      refreshRosNodesStatus().catch((err) => {
        if (rosNodesError) {
          rosNodesError.textContent = err.message || String(err);
        }
      });
    });
  }
  rosRobotGroups.addEventListener("click", async (ev) => {
    const lifeBtn = ev.target.closest("button[data-node-lifecycle]");
    const killBtn = ev.target.closest("button[data-node-kill]");
    if (!lifeBtn && !killBtn) return;
    setRosNodeButtonsDisabled(true);
    if (rosNodesError) {
      rosNodesError.textContent = "";
    }
    try {
      if (lifeBtn) {
        const nodeName = String(lifeBtn.dataset.nodeName || "").trim();
        const transition = String(lifeBtn.dataset.transition || "").trim();
        if (!nodeName || !transition) return;
        await setNodeLifecycle(nodeName, transition);
        appendLog(`${nodeName} -> ${transition} 成功`);
      } else if (killBtn) {
        const nodeName = String(killBtn.dataset.nodeName || "").trim();
        if (!nodeName) return;
        await killDiscoveredRosNode(nodeName);
        appendLog(`kill ${nodeName} 成功`);
      }
    } catch (err) {
      if (rosNodesError) {
        rosNodesError.textContent = err.message || String(err);
      }
      appendLog(`ROS 调试操作失败: ${err.message || err}`);
    } finally {
      setRosNodeButtonsDisabled(false);
      refreshRosNodesStatus().catch(() => {});
    }
  });
  refreshRosNodesStatus().catch(() => {});
  if (rosNodesPollTimer) {
    clearInterval(rosNodesPollTimer);
  }
  rosNodesPollTimer = setInterval(() => {
    refreshRosNodesStatus().catch(() => {});
  }, 2500);
}

function loadFloorPreference() {
  try {
    const v = localStorage.getItem(FLOOR_PREF_KEY);
    return v ? String(v).trim() : "";
  } catch {
    return "";
  }
}

function syncRelocPickCursorClass() {
  if (!mapWrapper || !relocPickToggle) {
    return;
  }
  mapWrapper.classList.toggle("pick-mode", relocPickToggle.checked);
}

/** 一次选点流程结束：清状态、取消「地图选位姿」勾选 */
function exitRelocPickModeAfterDone(message) {
  relocPickStep = 0;
  relocPickAnchorWorld = null;
  relocPickHoverSx = null;
  relocPickHoverSy = null;
  relocPickAction = "relocalize";
  if (mapEditorResumeAfterPick) {
    mapEditorResumeAfterPick = false;
    setMapEditorActive(true);
  }
  if (relocMessage && message) {
    relocMessage.textContent = message;
  }
  if (relocPickToggle) {
    relocPickToggle.checked = false;
    syncRelocPickCursorClass();
  }
  saveMonitorCheckboxPrefs();
  renderScene();
}

function resetRelocPickState(hint) {
  relocPickStep = 0;
  relocPickAnchorWorld = null;
  relocPickHoverSx = null;
  relocPickHoverSy = null;
  if (relocMessage && hint) {
    relocMessage.textContent = hint;
  }
  renderScene();
}

async function publishPickedNavigationGoal(goal) {
  const rid = relocRobotId && relocRobotId.value ? relocRobotId.value.trim() : "";
  if (!rid) {
    if (relocMessage) {
      relocMessage.textContent = "请填写机器人 ID，未下发导航目标";
    }
    return;
  }
  if (relocMessage) {
    relocMessage.textContent = `正在向 ${rid} 下发导航目标…`;
  }
  try {
    const result = await postRobotGoto(rid, goal.x, goal.y, goal.yaw, activeFloor || "");
    if (relocMessage) {
      relocMessage.textContent = `任务 ${result.task_id || ""} 已提交给 ${rid}`.trim();
    }
    appendLog(`下发导航目标 → ${rid} (${goal.x.toFixed(2)}, ${goal.y.toFixed(2)}, ${goal.yaw.toFixed(2)})`);
  } catch (err) {
    if (relocMessage) {
      relocMessage.textContent = err.message || String(err);
    }
  }
}

function finishRelocMapPick(yaw) {
  const action = relocPickAction;
  const anchor = relocPickAnchorWorld;
  if (action === "waypoint" && anchor) {
    if (relocYaw) relocYaw.value = String(Number(yaw.toFixed(4)));
    if (waypointX) waypointX.value = String(Number(anchor.x.toFixed(3)));
    if (waypointY) waypointY.value = String(Number(anchor.y.toFixed(3)));
    if (waypointYaw) waypointYaw.value = String(Number(yaw.toFixed(4)));
    exitRelocPickModeAfterDone("点位位置已填入，填写名称后保存");
    if (waypointMessage) waypointMessage.textContent = "点位位置已填入，填写名称后保存";
    return;
  }
  if (action === "goto" && anchor) {
    const goal = { x: anchor.x, y: anchor.y, yaw };
    exitRelocPickModeAfterDone("目标点已设置，正在下发导航…");
    publishPickedNavigationGoal(goal);
    return;
  }
  exitRelocPickModeAfterDone("已设置朝向，可下发重定位");
}

/**
 * @returns {boolean} 是否已处理（阻止地图拖拽）
 */
function handleRelocMapClick(ev) {
  if (!relocPickToggle || !relocPickToggle.checked || !activePgm || !activeMeta) {
    return false;
  }
  const rect = canvas.getBoundingClientRect();
  const sx = ev.clientX - rect.left;
  const sy = ev.clientY - rect.top;
  const { w, h } = getCanvasCssSize();
  if (sx < 0 || sy < 0 || sx > w || sy > h) {
    return false;
  }
  const { mapX, mapY } = screenToMapPixel(sx, sy);
  const mw = activePgm.width;
  const mh = activePgm.height;
  if (mapX < 0 || mapX > mw || mapY < 0 || mapY > mh) {
    return false;
  }
  const world = mapPixelsToWorld(mapX, mapY);
  if (!world) {
    return false;
  }

  if (relocPickStep === 0) {
    relocPickAnchorWorld = { x: world.x, y: world.y };
    relocPickStep = 1;
    if (relocX) {
      relocX.value = String(Number(world.x.toFixed(3)));
    }
    if (relocY) {
      relocY.value = String(Number(world.y.toFixed(3)));
    }
    if (relocPickAction === "waypoint") {
      if (waypointX) waypointX.value = String(Number(world.x.toFixed(3)));
      if (waypointY) waypointY.value = String(Number(world.y.toFixed(3)));
    }
    if (relocMessage) {
      relocMessage.textContent =
        relocPickAction === "goto"
          ? "已定导航目标位置，再点击地图设置朝向（或「跳过朝向」）"
          : relocPickAction === "waypoint"
            ? "已定点位位置，再点击地图设置朝向（或「跳过朝向」）"
            : "已定点，再点击地图设置朝向（或「跳过朝向」）";
    }
    renderScene();
    return true;
  }

  const yaw = Math.atan2(world.y - relocPickAnchorWorld.y, world.x - relocPickAnchorWorld.x);
  if (relocYaw) {
    relocYaw.value = String(Number(yaw.toFixed(4)));
  }
  finishRelocMapPick(yaw);
  return true;
}

function drawRelocPickOverlay() {
  if (!activePgm || relocPickStep !== 1 || !relocPickAnchorWorld) {
    return;
  }
  const pix = worldToMapPixels({ x: relocPickAnchorWorld.x, y: relocPickAnchorWorld.y });
  if (!pix) {
    return;
  }
  const { sx, sy } = mapPixelToScreen(pix.mapX, pix.mapY);
  ctx.save();
  ctx.fillStyle = "rgba(250, 204, 21, 0.95)";
  ctx.strokeStyle = "#f59e0b";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(sx, sy, 7, 0, Math.PI * 2);
  ctx.fill();
  ctx.stroke();
  if (relocPickHoverSx != null && relocPickHoverSy != null) {
    ctx.strokeStyle = "rgba(251, 191, 36, 0.95)";
    ctx.lineWidth = 2.5;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    ctx.moveTo(sx, sy);
    ctx.lineTo(relocPickHoverSx, relocPickHoverSy);
    ctx.stroke();
    ctx.setLineDash([]);
  }
  ctx.restore();
}

function drawPlannedPathOnMap(points) {
  if (!activePgm || !points || points.length === 0) {
    return;
  }
  ctx.save();
  ctx.strokeStyle = "rgba(56, 189, 248, 0.98)";
  ctx.fillStyle = "#38bdf8";
  ctx.lineWidth = 3;
  ctx.lineJoin = "round";
  ctx.shadowColor = "rgba(56, 189, 248, 0.65)";
  ctx.shadowBlur = 5;
  ctx.beginPath();
  let started = false;
  let lastScreen = null;
  points.forEach((pt) => {
    if (!pt || pt.length < 2) {
      return;
    }
    const pix = worldToMapPixels({ x: pt[0], y: pt[1] });
    if (!pix) {
      return;
    }
    const { sx, sy } = mapPixelToScreen(pix.mapX, pix.mapY);
    lastScreen = { sx, sy };
    if (!started) {
      ctx.moveTo(sx, sy);
      started = true;
    } else {
      ctx.lineTo(sx, sy);
    }
  });
  if (started) {
    ctx.stroke();
  }
  if (lastScreen) {
    ctx.beginPath();
    ctx.arc(lastScreen.sx, lastScreen.sy, 4, 0, Math.PI * 2);
    ctx.fill();
  }
  ctx.restore();
}

function drawScan2dOnMap(data, robot) {
  if (!activePgm || !data || !data.hits || data.hits.length === 0) {
    return;
  }
  const robotPose = robot && robot.pose ? robot.pose : { x: 0, y: 0, yaw: 0 };
  const robotBaseCoordinates = data.coordinates === "robot_base";
  const robotYaw = Number(robotPose && robotPose.yaw) || 0;
  const cosYaw = Math.cos(robotYaw);
  const sinYaw = Math.sin(robotYaw);
  ctx.save();
  // New bridge payloads are already in map coordinates. Keep robot_base support
  // for older payloads; without localization its fallback pose is (0, 0, 0).
  const ptRadius = Math.max(1.25, Math.min(3.5, viewScale * 0.2));
  ctx.fillStyle = "#ef4444";
  data.hits.forEach((hit) => {
    if (!hit || hit.length < 2) {
      return;
    }
    const world = robotBaseCoordinates
      ? {
          x: robotPose.x + cosYaw * hit[0] - sinYaw * hit[1],
          y: robotPose.y + sinYaw * hit[0] + cosYaw * hit[1],
        }
      : { x: hit[0], y: hit[1] };
    const pix = worldToMapPixels(world);
    if (!pix) {
      return;
    }
    const { sx, sy } = mapPixelToScreen(pix.mapX, pix.mapY);
    ctx.beginPath();
    ctx.arc(sx, sy, ptRadius, 0, Math.PI * 2);
    ctx.fill();
  });
  ctx.restore();
}

/** Floor id from pose snapshot (`active_floor`); bridge merges RobotStatus topics like /robot1/robot_status. */
function snapshotRobotFloor(r) {
  if (!r) return "";
  const a = r.active_floor;
  if (a != null && String(a).trim() !== "") return String(a).trim();
  const legacy = r.current_map;
  if (legacy != null && String(legacy).trim() !== "") return String(legacy).trim();
  return "";
}

function escapeHtml(s) {
  return String(s)
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;");
}

/** 在线优先用话题实时值，否则用持久化缓存（robot_status / task_status 展示用） */
function pickPresenceStatusField(r, liveKey, persistedKey) {
  const live = String((r && r[liveKey]) || "").trim();
  const persisted = String((r && r[persistedKey]) || "").trim();
  if (r && r.online && live) {
    return { value: live, src: "实时" };
  }
  if (persisted) {
    return { value: persisted, src: "持久化" };
  }
  if (live) {
    return { value: live, src: "实时" };
  }
  return { value: "—", src: "" };
}

function renderPresenceStatusBlock(r) {
  const rs = pickPresenceStatusField(r, "liveRobotStatus", "persistedRobotStatus");
  const ts = pickPresenceStatusField(r, "liveTaskStatus", "persistedTaskStatus");
  const src = (x) =>
    x.src ? `<span class="robot-presence-status__src">${escapeHtml(x.src)}</span>` : "";
  const progress = typeof r.taskProgress === "number" ? r.taskProgress : -1;
  const progressHtml =
    progress >= 0 && progress <= 1
      ? `<div class="robot-presence-status__row">
      <span class="robot-presence-status__k">progress</span>
      <span class="robot-presence-status__v">
        <span class="task-progress-bar" title="${Math.round(progress * 100)}%">
          <span class="task-progress-bar__fill" style="width:${Math.round(progress * 100)}%"></span>
        </span>
        <span class="task-progress-bar__label">${Math.round(progress * 100)}%</span>
      </span>
    </div>`
      : "";
  return `<div class="robot-presence-status" aria-label="robot_status 与 task_status">
    <div class="robot-presence-status__row">
      <span class="robot-presence-status__k">robot_status</span>
      <span class="robot-presence-status__v"><code>${escapeHtml(rs.value)}</code>${src(rs)}</span>
    </div>
    <div class="robot-presence-status__row">
      <span class="robot-presence-status__k">task_status</span>
      <span class="robot-presence-status__v"><code>${escapeHtml(ts.value)}</code>${src(ts)}</span>
    </div>
    ${progressHtml}
  </div>`;
}

function normalizeNewPresenceRobotId(raw) {
  let s = String(raw || "").trim();
  s = s.replace(/^\/+|\/+$/g, "");
  return s;
}

async function fetchRobotStatusCache() {
  try {
    const data = await fetchJson(`${API_BASE_URL}/api/robot/status/cache`);
    const items = data && Array.isArray(data.items) ? data.items : [];
    robotStatusCacheItems = items;
  } catch {
    robotStatusCacheItems = [];
  } finally {
    syncGazeboModelSelect();
    syncSettingsRobotSelect();
  }
}

function mergePresenceRows() {
  if (robotStatusCacheItems.length > 0 && robotStatusCacheItems.some((x) => x && x.id)) {
    const rows = robotStatusCacheItems
      .map((it) => {
        const id = String((it && it.id) || "").trim();
        if (!id) return null;
        return {
          id,
          name: String((it && it.name) || id),
          model: String((it && it.robot_model) || "").trim(),
          floor: String((it && it.floor) || ""),
          online: !!(it && it.online),
          persistedCurrentMap: String((it && it.persisted_current_map) || "").trim(),
          persistedRobotStatus: String((it && it.persisted_robot_status) || "").trim(),
          persistedTaskStatus: String((it && it.persisted_task_status) || "").trim(),
          liveRobotStatus: String((it && it.live_robot_status) || "").trim(),
          liveTaskStatus: String((it && it.live_task_status) || "").trim(),
          persistedIsSim: !!(it && it.persisted_is_simulation),
          simButton: it && it.sim_button ? it.sim_button : null,
          taskProgress: typeof (it && it.task_progress) === "number" ? it.task_progress : -1,
        };
      })
      .filter(Boolean);
    rows.sort((a, b) => a.id.localeCompare(b.id));
    return rows;
  }
  const live =
    latestSnapshot && Array.isArray(latestSnapshot.robots) ? latestSnapshot.robots : [];
  const liveById = new Map(live.map((r) => [String(r.id), r]));
  const ids = new Set(liveById.keys());
  robotStatusCacheItems.forEach((it) => {
    const id = String(it.robot_id || "").trim();
    if (id) ids.add(id);
  });
  const rows = [];
  ids.forEach((id) => {
    const liveR = liveById.get(id);
    const cache = robotStatusCacheItems.find((x) => String(x.robot_id) === id);
    let online = false;
    if (liveR) {
      online = liveR.heartbeat_online !== false;
    }
    const name = (liveR && (liveR.name || liveR.id)) || (cache && cache.robot_name) || id;
    const model = String((liveR && liveR.robot_model) || (cache && cache.robot_model) || "").trim();
    const floor =
      (liveR && snapshotRobotFloor(liveR)) ||
      (cache && String(cache.current_map || "").trim()) ||
      "";
    const persistedRobotStatus = cache ? String(cache.robot_status || "").trim() : "";
    const persistedTaskStatus = cache ? String(cache.task_status || "").trim() : "";
    const persistedCurrentMap = cache ? String(cache.current_map || "").trim() : "";
    const persistedIsSim = !!(cache && cache.is_simulation);
    const liveRobotStatus = liveR ? String(liveR.robot_status || "").trim() : "";
    const liveTaskStatus = liveR ? String(liveR.task_status || "").trim() : "";
    const taskProgress =
      liveR && typeof liveR.task_progress === "number" ? liveR.task_progress : -1;
    rows.push({
      id,
      name,
      model,
      floor,
      online,
      persistedCurrentMap,
      persistedRobotStatus,
      persistedTaskStatus,
      liveRobotStatus,
      liveTaskStatus,
      persistedIsSim,
      taskProgress,
    });
  });
  rows.sort((a, b) => a.id.localeCompare(b.id));
  return rows;
}

function updateRobotPresenceTriggerSummary() {
  if (!robotPresenceSummary) {
    return;
  }
  const rows = mergePresenceRows();
  const onlineN = rows.filter((r) => r.online).length;
  const total = rows.length;
  if (total === 0) {
    robotPresenceSummary.textContent = "暂无数据 · 点击展开";
    return;
  }
  robotPresenceSummary.textContent = `${onlineN} 在线 · ${total - onlineN} 离线`;
}

function renderRobotPresencePanel() {
  if (!robotPresenceList || !robotPresenceEmpty) {
    return;
  }
  const rows = mergePresenceRows();
  const onlineN = rows.filter((r) => r.online).length;
  const total = rows.length;
  if (robotPresenceSummary) {
    robotPresenceSummary.textContent =
      total === 0 ? "无数据" : `${onlineN} 在线 · ${total - onlineN} 离线`;
  }

  if (rows.length === 0) {
    if (robotPresenceListMarkup !== "") {
      robotPresenceList.innerHTML = "";
      robotPresenceListMarkup = "";
    }
    robotPresenceEmpty.hidden = false;
    return;
  }
  robotPresenceEmpty.hidden = true;
  const nowMs = Date.now();
  Object.keys(simPostOfflineButtonUntilByRobot).forEach((k) => {
    if (simPostOfflineButtonUntilByRobot[k] <= nowMs) {
      delete simPostOfflineButtonUntilByRobot[k];
    }
  });
  rows.forEach((r) => {
    if (r.simButton) {
      return;
    }
    const id = r.id;
    if (r.online) {
      delete simPostOfflineButtonUntilByRobot[id];
    }
    if (simBringupPhaseByRobot[id] === "starting" && r.online) {
      simBringupPhaseByRobot[id] = "sim_online";
      if (simBringupGlobalStartingId === id) {
        simBringupGlobalStartingId = "";
      }
    }
    // sessionStorage 可能残留 sim_online；当前已无 /…/robot_status 时不应再显示「仿真离线」
    pruneStaleSimOnlinePhaseIfNeeded(id);
  });
  const nextMarkup = rows
    .map((r) => {
      const selectedCls = selectedPresenceRobotId === r.id ? " robot-presence-item--selected" : "";
      const badge = r.online
        ? '<span class="robot-presence-badge robot-presence-badge--online">在线</span>'
        : '<span class="robot-presence-badge robot-presence-badge--offline">离线</span>';
      const floorLine = r.floor
        ? `<div class="robot-presence-list__meta">地图: ${escapeHtml(r.floor)}</div>`
        : "";
      const lastCurrentMapLine = r.persistedCurrentMap
        ? `<div class="robot-presence-list__lastmap"><span class="robot-presence-lastmap__k">上次 current_map</span> <code>${escapeHtml(
            r.persistedCurrentMap
          )}</code></div>`
        : "";
      const simTag = r.persistedIsSim
        ? '<span class="robot-presence-sim-tag" title="持久化记录曾标记为仿真">上次仿真</span>'
        : "";
      const statusBlock = renderPresenceStatusBlock(r);
      const phase = simBringupPhaseByRobot[r.id] || "idle";
      let simLabel = "仿真上线";
      let simAction = "bringup";
      let simDisabled = false;
      let simTitle = "";
      let simExtraClass = "";
      if (simBringupInFlightByRobot[r.id] || phase === "starting") {
        simLabel = "仿真上线...";
        simAction = "pending";
        simDisabled = true;
      } else if (r.simButton) {
        const sb = r.simButton || {};
        simLabel = String(sb.label || simLabel);
        simAction = String(sb.action || simAction);
        simDisabled = !!sb.disabled;
        simTitle = String(sb.title || "");
        simExtraClass = sb.extra_class ? ` ${String(sb.extra_class)}` : "";
      } else if (phase === "sim_online") {
        simExtraClass = " btn-sim-bringup--offline";
        if (simShutdownBusyByRobot[r.id]) {
          simLabel = "仿真离线...";
          simAction = "pending";
          simDisabled = true;
        } else {
          simLabel = "仿真离线";
          simAction = "shutdown";
          simDisabled = false;
        }
      } else if (phase === "idle" && r.online) {
        simLabel = "已在线";
        simAction = "pending";
        simDisabled = true;
        simTitle = "已检测到 /…/robot_status，避免重复仿真上线";
      } else if (
        phase === "idle" &&
        !r.online &&
        simPostOfflineButtonUntilByRobot[r.id] &&
        nowMs < simPostOfflineButtonUntilByRobot[r.id]
      ) {
        simLabel = "离线";
        simAction = "pending";
        simDisabled = true;
        simExtraClass = " btn-sim-bringup--offline";
      } else if (phase === "idle" && !r.online && simBringupGlobalStartingId && simBringupGlobalStartingId !== r.id) {
        simDisabled = true;
        simTitle = "另一台机器人正在仿真上线中";
      }
      const simBtn = `<button type="button" class="btn-sim-bringup${simExtraClass}" data-sim-bringup="1" data-sim-action="${simAction}" data-robot-id="${escapeHtml(
        r.id
      )}"${simDisabled ? " disabled" : ""}${simTitle ? ` title="${escapeHtml(simTitle)}"` : ""}>${escapeHtml(
        simLabel
      )}</button>`;
      return `<li class="${selectedCls.trim()}" data-presence-robot-id="${escapeHtml(r.id)}">
        <div>
          <div class="robot-presence-list__id">${escapeHtml(r.name)}${simTag}</div>
          <div class="robot-presence-list__meta">${escapeHtml(r.id)}</div>
          ${floorLine}
          ${lastCurrentMapLine}
          ${statusBlock}
        </div>
        <div class="robot-presence-row__tail">
          ${badge}
          ${simBtn}
        </div>
      </li>`;
    })
    .join("");
  if (nextMarkup !== robotPresenceListMarkup) {
    robotPresenceList.innerHTML = nextMarkup;
    robotPresenceListMarkup = nextMarkup;
  }
  persistSimBringupPhasesToSession();
  renderRobotQuickDock();
}

function setRobotPresenceOpen(open) {
  robotPresencePanelOpen = open;
  if (!robotPresencePanel || !btnRobotPresence) {
    return;
  }
  robotPresencePanel.hidden = !open;
  btnRobotPresence.setAttribute("aria-expanded", open ? "true" : "false");
  if (robotPresenceCacheTimer) {
    clearInterval(robotPresenceCacheTimer);
    robotPresenceCacheTimer = null;
  }
  if (open) {
    if (robotPresenceNewMsg) {
      robotPresenceNewMsg.textContent = "";
    }
    fetchRobotStatusCache()
      .then(() => {
        renderRobotPresencePanel();
      })
      .catch(() => {
        renderRobotPresencePanel();
      });
    robotPresenceCacheTimer = setInterval(() => {
      fetchRobotStatusCache()
        .then(renderRobotPresencePanel)
        .catch(() => {});
    }, 4000);
  } else {
    updateRobotPresenceTriggerSummary();
  }
}

function initRobotPresenceUi() {
  if (btnRobotPresence && robotPresencePanel) {
    btnRobotPresence.addEventListener("click", (ev) => {
      ev.stopPropagation();
      setRobotPresenceOpen(!robotPresencePanelOpen);
    });
  }
  document.addEventListener("click", (ev) => {
    if (!robotPresencePanelOpen || !robotPresenceAnchor) {
      return;
    }
    if (robotPresenceAnchor.contains(ev.target)) {
      return;
    }
    setRobotPresenceOpen(false);
  });
  document.addEventListener("keydown", (ev) => {
    if (ev.key === "Escape" && robotPresencePanelOpen) {
      setRobotPresenceOpen(false);
    }
  });
  updateRobotPresenceTriggerSummary();
  if (btnRobotPresenceBringupNew && robotPresenceNewId) {
    robotPresenceNewId.addEventListener("keydown", (ev) => {
      if (ev.key === "Enter") {
        ev.preventDefault();
        btnRobotPresenceBringupNew.click();
      }
    });
    btnRobotPresenceBringupNew.addEventListener("click", async (ev) => {
      ev.preventDefault();
      ev.stopPropagation();
      const rid = normalizeNewPresenceRobotId(robotPresenceNewId.value);
      if (!rid) {
        if (robotPresenceNewMsg) {
          robotPresenceNewMsg.textContent = "请填写机器人 ID";
        }
        return;
      }
      if (!/^[\w-]+$/.test(rid)) {
        if (robotPresenceNewMsg) {
          robotPresenceNewMsg.textContent = "仅允许字母、数字、下划线与连字符";
        }
        return;
      }
      const rows = mergePresenceRows();
      if (rows.some((x) => x.id === rid)) {
        if (robotPresenceNewMsg) {
          robotPresenceNewMsg.textContent = "该 ID 已在上方列表中，请用对应行的按钮";
        }
        return;
      }
      if (robotPresenceNewMsg) {
        robotPresenceNewMsg.textContent = `正在上线 ${rid}…`;
      }
      btnRobotPresenceBringupNew.disabled = true;
      try {
        await runSimBringupForRobot(rid);
        if (robotPresenceNewMsg) {
          robotPresenceNewMsg.textContent = "已下发启动脚本，等待 /…/robot_status";
        }
        robotPresenceNewId.value = "";
        await fetchRobotStatusCache();
        try {
          latestSnapshot = await fetchJson(`${API_BASE_URL}/api/robot/pose`);
        } catch {
          /* ignore */
        }
        renderRobotPresencePanel();
        updateRobotStatus();
        scheduleMapPaint();
      } catch (err) {
        if (robotPresenceNewMsg) {
          robotPresenceNewMsg.textContent = err.message || String(err);
        }
        appendLog(`新机器人仿真上线失败: ${err.message || err}`);
      } finally {
        btnRobotPresenceBringupNew.disabled = false;
      }
    });
  }
  if (robotPresenceList) {
    // Pose SSE can refresh the panel many times per second. Trigger the action
    // on the primary pointer press so a concurrent status render cannot replace
    // the button between pointerdown and the browser-generated click event.
    robotPresenceList.addEventListener("pointerdown", (ev) => {
      if ((ev.button != null && ev.button !== 0) || ev.isPrimary === false) {
        return;
      }
      const target = ev.target instanceof Element ? ev.target : null;
      const simBtn = target && target.closest("button[data-sim-bringup]");
      if (!simBtn || simBtn.disabled || simBtn.dataset.simAction === "pending") {
        return;
      }
      ev.preventDefault();
      ev.stopPropagation();
      simBtn.focus({ preventScroll: true });
      simBtn.click();
    });
    robotPresenceList.addEventListener("click", async (ev) => {
      const simBtn = ev.target.closest("button[data-sim-bringup]");
      if (simBtn) {
        ev.preventDefault();
        ev.stopPropagation();
        const rid = String(simBtn.dataset.robotId || "").trim();
        const action = String(simBtn.dataset.simAction || "").trim();
        if (!rid || simBtn.disabled) {
          return;
        }
        if (action === "pending") {
          return;
        }
        if (action === "shutdown") {
          if (simShutdownBusyByRobot[rid]) {
            return;
          }
          simShutdownBusyByRobot[rid] = true;
          renderRobotPresencePanel();
          try {
            await shutdownSelectedRobot(rid);
            simBringupPhaseByRobot[rid] = "idle";
            simPostOfflineButtonUntilByRobot[rid] = Date.now() + 4000;
            appendLog(`仿真离线 ${rid} 完成`);
          } catch (err) {
            appendLog(`仿真离线失败: ${err.message || err}`);
          } finally {
            simShutdownBusyByRobot[rid] = false;
            renderRobotPresencePanel();
            refreshRosNodesStatus().catch(() => {});
          }
          return;
        }
        if (action === "bringup") {
          try {
            await runSimBringupForRobot(rid);
          } catch (err) {
            appendLog(`仿真上线失败: ${err.message || err}`);
            renderRobotPresencePanel();
          }
        }
        return;
      }
      const li = ev.target.closest("li[data-presence-robot-id]");
      if (!li) {
        return;
      }
      selectedPresenceRobotId = String(li.dataset.presenceRobotId || "").trim();
      renderRobotPresencePanel();
    });
  }
}

function getRobotsOnCurrentMap() {
  if (!latestSnapshot || !Array.isArray(latestSnapshot.robots) || !activeFloor) {
    return [];
  }
  if (isMappingFloor(activeFloor)) {
    const rid = robotIdFromMappingFloor(activeFloor);
    if (!rid) {
      return [];
    }
    return latestSnapshot.robots.filter((r) => r && r.id === rid);
  }
  return latestSnapshot.robots.filter((r) => snapshotRobotFloor(r) === activeFloor);
}

function renderScene() {
  const { w, h } = getCanvasCssSize();
  ctx.fillStyle = "#020617";
  ctx.fillRect(0, 0, w, h);

  if (!mapBitmap || !activePgm) {
    return;
  }

  const mw = activePgm.width;
  const mh = activePgm.height;

  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(mapBitmap, viewPanX, viewPanY, mw * viewScale, mh * viewScale);
  const editingSemantic = mapEditorActive && mapEditorLayer && mapEditorLayer.value === "semantic";
  const sem = editingSemantic ? semanticEditCanvas : semanticBitmap;
  if (sem && ((semanticMapToggle && semanticMapToggle.checked) || editingSemantic)) {
    ctx.save(); ctx.globalAlpha = 0.38; ctx.drawImage(sem, viewPanX, viewPanY, mw * viewScale, mh * viewScale); ctx.restore();
  }

  drawGridScreen();

  const robotsHere = getRobotsOnCurrentMap();
  if (plannedPathToggle && plannedPathToggle.checked) {
    robotsHere.forEach((r) => {
      const pathData = latestPathByRobot[r.id];
      if (pathData && pathData.points && pathData.points.length) {
        drawPlannedPathOnMap(pathData.points);
      }
    });
  }
  if (scan2dToggle && scan2dToggle.checked) {
    robotsHere.forEach((r) => {
      const sd = latestScanByRobot[r.id];
      if (sd && sd.hits && sd.hits.length) {
        drawScan2dOnMap(sd, r);
      }
    });
  }

  drawMapPointsOverlay();

  robotsHere.forEach((r) => {
    const pixels = worldToMapPixels(r.pose);
    if (!pixels) {
      return;
    }
    const { mapX, mapY } = pixels;
    if (mapX < 0 || mapX > mw || mapY < 0 || mapY > mh) {
      return;
    }
    const { sx, sy } = mapPixelToScreen(mapX, mapY);
    drawRobotAtScreen(
      sx,
      sy,
      r.pose && r.pose.yaw,
      r.name || r.id || "robot",
      r.localization
    );
  });

  drawRelocPickOverlay();
}

function collectOnlineRobotOptions() {
  const online = mergePresenceRows().filter((row) => row.online);
  const fallback = latestSnapshot && Array.isArray(latestSnapshot.robots)
    ? latestSnapshot.robots.filter((row) => row && row.heartbeat_online !== false).map((row) => ({ id: row.id, name: row.name || row.id, model: row.robot_model || "" })) : [];
  const rows = online.length ? online : fallback;
  const clean = [], seen = new Set();
  rows.forEach((row) => { const id = String(row.id || "").trim(); if (id && !seen.has(id)) { seen.add(id); clean.push({ id, model:String(row.model||"").trim() }); } });
  return clean;
}

function syncOnlineRobotSelect() {
  if (!relocRobotId) return;
  const previous = relocRobotId.value;
  const clean = collectOnlineRobotOptions();
  const seen = new Set(clean.map((row) => row.id));
  const signature = JSON.stringify(clean);
  if (signature === relocRobotOptionsSignature) return;
  relocRobotOptionsSignature = signature;
  relocRobotId.innerHTML = "";
  clean.forEach((row) => {
    const option = document.createElement("option"); option.value = row.id; option.textContent = row.model?`${row.id}(${row.model})`:row.id; relocRobotId.appendChild(option);
  });
  if (!clean.length) { relocRobotId.innerHTML = '<option value="">暂无在线机器人</option>'; relocRobotId.disabled = true; }
  else { relocRobotId.disabled = false; relocRobotId.value = seen.has(previous) ? previous : clean[0].id; }
}

function syncGazeboModelSelect() {
  const select = document.getElementById("gazebo-model-name");
  const moveButton = document.getElementById("btn-gazebo-set-model-state");
  if (!select) return;
  const previous = select.value;
  const clean = collectOnlineRobotOptions();
  const signature = JSON.stringify(clean);
  if (signature === gazeboModelOptionsSignature) return;
  gazeboModelOptionsSignature = signature;
  select.replaceChildren();
  clean.forEach((row) => {
    const option = document.createElement("option");
    option.value = row.id;
    option.textContent = row.model ? `${row.id} (${row.model})` : row.id;
    select.appendChild(option);
  });
  if (!clean.length) {
    const option = document.createElement("option");
    option.value = "";
    option.textContent = "暂无在线机器人";
    select.appendChild(option);
    select.disabled = true;
    if (moveButton) moveButton.disabled = true;
    return;
  }
  select.disabled = false;
  select.value = clean.some((row) => row.id === previous) ? previous : clean[0].id;
  if (moveButton) moveButton.disabled = false;
}

function updateRobotStatus() {
  try {
    syncOnlineRobotSelect();
    syncGazeboModelSelect();
    if (!robotStatus) {
      return;
    }
    const here = getRobotsOnCurrentMap();
    if (!activeFloor) {
      robotStatus.textContent = "定位: 未选择地图";
      return;
    }
    if (isMappingFloor(activeFloor)) {
      const rid = robotIdFromMappingFloor(activeFloor);
      const topic = rid ? `/${rid}/mapping` : "";
      if (here.length === 0) {
        robotStatus.textContent = `建图 ${activeFloor} · ${topic} · 无该机器人位姿`;
      } else {
        const parts = here.map((r) => {
          const p = r.pose || {};
          const nm = r.name || r.id;
          const loc = r.localization === "lost" ? "丢失" : "OK";
          return `${nm} [${loc}] (${p.x?.toFixed?.(2) ?? "?"},${p.y?.toFixed?.(2) ?? "?"})`;
        });
        robotStatus.textContent = `建图 (${here.length}): ${parts.join(" · ")}`;
      }
      return;
    }
    if (!latestSnapshot) {
      robotStatus.textContent = `地图 ${activeFloor} · 无实时数据`;
      return;
    }
    if (here.length === 0) {
      robotStatus.textContent = `地图 ${activeFloor} · 当前无机器人定位`;
      return;
    }
    const parts = here.map((r) => {
      const p = r.pose || {};
      const nm = r.name || r.id;
      const loc = r.localization === "lost" ? "丢失" : "OK";
      return `${nm} [${loc}] (${p.x?.toFixed?.(2) ?? "?"},${p.y?.toFixed?.(2) ?? "?"})`;
    });
    robotStatus.textContent = `本图定位 (${here.length}): ${parts.join(" · ")}`;
  } finally {
    updateRobotPresenceTriggerSummary();
    renderRobotQuickDock();
    if (robotPresencePanelOpen) {
      renderRobotPresencePanel();
    }
  }
}

function fillRelocPoseFromScreenRobot() {
  if (!relocX || !relocY || !relocYaw) {
    return;
  }
  const here = getRobotsOnCurrentMap();
  const rid = relocRobotId?.value?.trim();
  const r =
    here.find((bot) => bot.id === rid) ||
    here[0] ||
    (latestSnapshot?.robots || []).find((bot) => bot.id === rid) ||
    (latestSnapshot?.robots || [])[0];
  if (!r?.pose) {
    if (relocMessage) {
      relocMessage.textContent = "无可用位姿，请手填 x/y/yaw";
    }
    return;
  }
  const p = r.pose;
  relocX.value = String(p.x ?? 0);
  relocY.value = String(p.y ?? 0);
  relocYaw.value = String(p.yaw ?? 0);
  if (relocMessage) {
    relocMessage.textContent = `已填入 ${r.name || r.id} 位姿`;
  }
}

function refreshMetaPanel() {
  if (!activePgm || !activeMeta) {
    return;
  }
  const here = getRobotsOnCurrentMap();
  mapMeta.textContent = JSON.stringify(
    {
      floor: activeFloor,
      source: isMappingFloor(activeFloor)
        ? `mapping-live-/${robotIdFromMappingFloor(activeFloor) || "?"}/mapping`
        : "backend-api",
      width: activePgm.width,
      height: activePgm.height,
      resolution: activeMeta.resolution,
      origin: activeMeta.origin,
      occupied_thresh: activeMeta.occupied_thresh,
      free_thresh: activeMeta.free_thresh,
      robots_on_this_map: here.map((r) => ({
        id: r.id,
        name: r.name,
      })),
      view: { scale: Number(viewScale.toFixed(4)), panX: viewPanX, panY: viewPanY },
    },
    null,
    2
  );
}

async function loadFloorMap(floor) {
  const sequence = ++floorLoadSequence;
  stopMapLivePolling();
  activeMappingRobotId = null;
  updateMappingToolbar();
  if (isMappingFloor(floor)) {
    if (mapEditorDialog) mapEditorDialog.hidden = true;
    mapEditorActive = false;
    mapEditorPainting = false;
    mapEditorResumeAfterPick = false;
    clearMapEditorDirty();
    syncMapEditorUi();
    const rid = robotIdFromMappingFloor(floor);
    if (!rid) {
      mapStatus.textContent = "无效的建图楼层名";
      return;
    }
    mapStatus.textContent = `正在连接 /${rid}/mapping …`;
    activePgm = null;
    activeMeta = null;
    semanticBitmap = null;
    semanticEditCanvas = null;
    mapPoints = [];
    mapBitmap = null;
    activeFloor = floor;
    activeMappingRobotId = rid;
    syncMapEditorUi();
    if (relocRobotId && !relocRobotId.dataset.userEdited) {
      relocRobotId.value = rid;
    }
    startMapLivePolling();
    updateMappingToolbar();
    updateRobotStatus();
    renderScene();
    appendLog(`建图视图: ${floor} → /${rid}/mapping`);
    return;
  }
  mapStatus.textContent = `正在加载 ${floor}...`;
  try {
    const mapData = await fetchJson(`${API_BASE_URL}/api/maps/${encodeURIComponent(floor)}`);
    if (sequence !== floorLoadSequence) return;
    const pgm = mapData.pgm;
    const yamlText = mapData.yaml;
    if (!pgm || typeof yamlText !== "string") {
      throw new Error("后端返回的地图数据格式不正确");
    }
    activeFloor = floor;
    if (mapEditorDialog) mapEditorDialog.hidden = true;
    mapEditorActive = false;
    mapEditorPainting = false;
    mapEditorResumeAfterPick = false;
    clearMapEditorDirty();
    syncMapEditorUi();
    activePgm = pgm;
    activeMeta = parseYaml(yamlText);
    mapBitmap = buildMapBitmap(pgm);
    await loadActiveMapAssets(floor, sequence);
    if (sequence !== floorLoadSequence) return;
    resetViewToFit();
    renderScene();
    updateRobotStatus();
    refreshMetaPanel();
    updateMappingToolbar();
    mapStatus.textContent = `${floor} 加载完成 · 滚轮缩放 · 拖拽平移`;
  } catch (err) {
    if (sequence !== floorLoadSequence) return;
    mapStatus.textContent = `加载失败: ${err.message}`;
    mapBitmap = null;
    activePgm = null;
    const { w, h } = getCanvasCssSize();
    ctx.fillStyle = "#020617";
    ctx.fillRect(0, 0, w, h);
    updateMappingToolbar();
  }
}

async function fetchPoseOnce() {
  try {
    latestSnapshot = await fetchJson(`${API_BASE_URL}/api/robot/pose`);
    updateRobotStatus();
    scheduleMapPaint();
  } catch (err) {
    latestSnapshot = null;
    updateRobotStatus();
  }
}

function startPoseStream() {
  const eventSource = new EventSource(`${API_BASE_URL}/api/robot/pose/stream`);
  eventSource.onmessage = (event) => {
    latestSnapshot = JSON.parse(event.data);
    updateRobotStatus();
    scheduleMapPaint();
  };
  eventSource.onerror = () => {
    eventSource.close();
    setInterval(fetchPoseOnce, 1000);
  };
}

function onWheel(ev) {
  ev.preventDefault();
  if (!activePgm || !mapBitmap) {
    return;
  }
  const rect = canvas.getBoundingClientRect();
  const sx = ev.clientX - rect.left;
  const sy = ev.clientY - rect.top;
  const factor = ev.deltaY < 0 ? 1.12 : 1 / 1.12;
  const oldScale = viewScale;
  viewScale *= factor;
  clampViewScale();
  const { mapX, mapY } = screenToMapPixel(sx, sy);
  viewPanX = sx - mapX * viewScale;
  viewPanY = sy - mapY * viewScale;
  if (oldScale !== viewScale) {
    renderScene();
    refreshMetaPanel();
  }
}

function canvasEventMapPixel(ev) {
  const rect = canvas.getBoundingClientRect();
  return screenToMapPixel(ev.clientX - rect.left, ev.clientY - rect.top);
}

function nearestMapPoint(mapX, mapY, radiusPx = 14) {
  let best = null, bestD = radiusPx / Math.max(viewScale, 0.01);
  mapPoints.forEach((point) => {
    const pix = worldToMapPixels(point); if (!pix) return;
    const d = Math.hypot(pix.mapX - mapX, pix.mapY - mapY);
    if (d <= bestD) { bestD = d; best = point; }
  });
  return best;
}

function paintMapEditorAt(ev, recordUndo = false) {
  if (!mapEditorActive || !activePgm || ev.shiftKey) return false;
  const { mapX, mapY } = canvasEventMapPixel(ev);
  if (mapX < 0 || mapY < 0 || mapX >= activePgm.width || mapY >= activePgm.height) return true;
  const layer = mapEditorLayer.value;
  const tool = mapEditorTool.value;
  if (layer === "points") {
    if (tool === "add") {
      const name = String(waypointName && waypointName.value || "").trim();
      const world = mapPixelsToWorld(mapX, mapY);
      if (!name || !world) {
        if (mapEditorMessage) mapEditorMessage.textContent = "请先在设置点位中填写名称和语义类型，再点击地图";
        return true;
      }
      if (recordUndo) pushMapEditorUndoSnapshot("points");
      mapPoints.push({ id: nextMapPointId(name), name, type: waypointType.value, x: world.x, y: world.y, yaw: Number(waypointYaw && waypointYaw.value || 0) || 0 });
      waypointName.value = "";
      markMapEditorDirty("points"); renderMapWaypointList(); renderScene();
      if (mapEditorMessage) mapEditorMessage.textContent = "点位已添加，点击保存地图修改后落盘";
      return true;
    }
    const point = nearestMapPoint(mapX, mapY);
    if (tool === "delete" && point) {
      if (recordUndo) pushMapEditorUndoSnapshot("points");
      mapPoints = mapPoints.filter((row) => row.id !== point.id); markMapEditorDirty("points"); renderMapWaypointList(); renderScene();
    } else if (tool === "move") {
      if (!mapEditorMovedPointId && point) {
        if (recordUndo) pushMapEditorUndoSnapshot("points");
        mapEditorMovedPointId = point.id;
      }
      const moving = mapPoints.find((row) => row.id === mapEditorMovedPointId);
      const world = mapPixelsToWorld(mapX, mapY);
      if (moving && world) { moving.x = world.x; moving.y = world.y; markMapEditorDirty("points"); renderScene(); }
    }
    return true;
  }
  const c = layer === "semantic" ? (semanticEditCanvas || (semanticEditCanvas = createBlankSemanticCanvas())) : mapBitmap;
  if (!c) return true;
  if (recordUndo) pushMapEditorUndoSnapshot(layer);
  const cctx = c.getContext("2d");
  const radius = Math.max(1, Number(mapEditorBrush.value || 4));
  cctx.save(); cctx.beginPath(); cctx.arc(mapX, mapY, radius, 0, Math.PI * 2);
  if (layer === "raster") {
    const val = tool === "erase" ? 254 : Number(mapEditorRasterValue.value || 0);
    cctx.fillStyle = `rgb(${val},${val},${val})`;
  } else {
    cctx.fillStyle = tool === "erase" ? "#ffffff" : (mapEditorSemanticLabel.value || "#ffffff");
  }
  cctx.fill(); cctx.restore(); markMapEditorDirty(layer); renderScene(); return true;
}

function canvasToPgmDataUrl(c) {
  const cctx = c.getContext("2d");
  const img = cctx.getImageData(0, 0, c.width, c.height).data;
  const header = `P5\n${c.width} ${c.height}\n255\n`;
  const bytes = new Uint8Array(header.length + c.width * c.height);
  for (let i = 0; i < header.length; i += 1) bytes[i] = header.charCodeAt(i);
  for (let i = 0; i < c.width * c.height; i += 1) bytes[header.length + i] = img[i * 4];
  let binary = ""; const chunk = 0x8000;
  for (let i = 0; i < bytes.length; i += chunk) binary += String.fromCharCode(...bytes.subarray(i, i + chunk));
  return "data:image/x-portable-graymap;base64," + btoa(binary);
}

async function saveActiveMapEditor() {
  const layers = mapEditorDirtyLayers.size ? Array.from(mapEditorDirtyLayers) : [mapEditorLayer.value];
  for (const layer of layers) {
    if (layer === "points") {
      await saveMapPoints();
    } else if (layer === "raster") {
      await fetchJson(`${API_BASE_URL}/api/maps/${encodeURIComponent(activeFloor)}/assets/raster`, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ pgm_data: canvasToPgmDataUrl(mapBitmap) }) });
      activePgm = { ...activePgm, data: Array.from(mapBitmap.getContext("2d").getImageData(0, 0, mapBitmap.width, mapBitmap.height).data).filter((_, i) => i % 4 === 0) };
      clearMapEditorDirty("raster");
    } else if (layer === "semantic") {
      const out = semanticEditCanvas || createBlankSemanticCanvas();
      await fetchJson(`${API_BASE_URL}/api/maps/${encodeURIComponent(activeFloor)}/assets/semantic`, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ png_data: out.toDataURL("image/png") }) });
      semanticBitmap = cloneCanvasElement(out);
      clearMapEditorDirty("semantic");
    }
  }
  mapEditorDirty = mapEditorDirtyLayers.size > 0;
  if (!mapEditorDirty) clearMapEditorUndoHistory();
  syncMapEditorUi();
}

function onMouseDown(ev) {
  if (ev.button !== 0) {
    return;
  }
  if (mapEditorActive && !ev.shiftKey && paintMapEditorAt(ev, true)) { mapEditorPainting = true; return; }
  const pickOn = relocPickToggle && relocPickToggle.checked;
  if (pickOn && activePgm && !ev.shiftKey && handleRelocMapClick(ev)) {
    return;
  }
  isDragging = true;
  dragLastX = ev.clientX;
  dragLastY = ev.clientY;
  canvas.style.cursor = "grabbing";
}

function onMouseMove(ev) {
  if (
    relocPickToggle &&
    relocPickToggle.checked &&
    relocPickStep === 1 &&
    relocPickAnchorWorld
  ) {
    const rect = canvas.getBoundingClientRect();
    const sx = ev.clientX - rect.left;
    const sy = ev.clientY - rect.top;
    const { w, h } = getCanvasCssSize();
    if (sx >= 0 && sy >= 0 && sx <= w && sy <= h) {
      if (relocPickHoverSx !== sx || relocPickHoverSy !== sy) {
        relocPickHoverSx = sx;
        relocPickHoverSy = sy;
        renderScene();
      }
    }
  }
  if (mapEditorPainting && mapEditorActive) { paintMapEditorAt(ev); return; }
  if (!isDragging) {
    return;
  }
  const dx = ev.clientX - dragLastX;
  const dy = ev.clientY - dragLastY;
  dragLastX = ev.clientX;
  dragLastY = ev.clientY;
  viewPanX += dx;
  viewPanY += dy;
  renderScene();
  refreshMetaPanel();
}

function onMouseUp() {
  const movedPoint = mapEditorMovedPointId;
  mapEditorPainting = false;
  mapEditorMovedPointId = "";
  if (movedPoint) renderMapWaypointList();
  isDragging = false;
  canvas.style.cursor = "";
}

function stopSensorPolling() {
  sensorPollGeneration += 1;
  sensorPollControllers.forEach((controller) => controller.abort());
  sensorPollControllers.clear();
  sensorPollInFlight = false;
  if (sensorPollTimer) {
    clearInterval(sensorPollTimer);
    sensorPollTimer = null;
  }
}

function stopScanStream() {
  if (scanStream) {
    scanStream.close();
    scanStream = null;
  }
  scanStreamActive = false;
}

function startScanStream() {
  if (
    scanStream ||
    Date.now() < scanStreamRetryAt ||
    !(scan2dToggle && scan2dToggle.checked)
  ) {
    return;
  }
  const eventSource = new EventSource(`${API_BASE_URL}/api/robot/scan/stream`);
  scanStream = eventSource;
  eventSource.onopen = () => {
    scanStreamActive = true;
    scanStreamRetryAt = 0;
  };
  eventSource.onmessage = (event) => {
    if (!(scan2dToggle && scan2dToggle.checked)) {
      return;
    }
    let payload;
    try {
      payload = JSON.parse(event.data);
    } catch {
      return;
    }
    const scans =
      payload && payload.scans && typeof payload.scans === "object" ? payload.scans : {};
    Object.entries(scans).forEach(([robotId, data]) => {
      if (data && data.available && Array.isArray(data.hits)) {
        latestScanByRobot[robotId] = data;
      } else {
        delete latestScanByRobot[robotId];
      }
    });
    scheduleMapPaint();
  };
  eventSource.onerror = () => {
    if (scanStream === eventSource) {
      scanStreamRetryAt = Date.now() + 5000;
      stopScanStream();
      if (scan2dToggle && scan2dToggle.checked) {
        startSensorPolling();
      }
    }
  };
}

function stopMapLivePolling() {
  if (mapLiveTimer) {
    clearInterval(mapLiveTimer);
    mapLiveTimer = null;
  }
  mapLiveInitializedView = false;
}

async function applyLiveMappingFrame() {
  if (mapLiveInFlight) {
    return;
  }
  const rid = activeMappingRobotId;
  if (!rid) {
    return;
  }
  mapLiveInFlight = true;
  try {
    const url = `${API_BASE_URL}/api/mapping/live?robot_id=${encodeURIComponent(rid)}`;
    const data = await fetchJsonOptional(url);
    if (rid !== activeMappingRobotId || !isMappingFloor(activeFloor)) return;
    if (!data || !data.available) {
      mapStatus.textContent =
        (data && data.reason) ||
        `等待 /${rid}/mapping（需向该 topic 发布 OccupancyGrid，且 ROS 桥运行中）…`;
      return;
    }
    const raw = atob(data.data_b64);
    const bytes = new Uint8Array(raw.length);
    for (let i = 0; i < raw.length; i += 1) {
      bytes[i] = raw.charCodeAt(i);
    }
    const pgm = {
      width: data.width,
      height: data.height,
      maxVal: 255,
      data: Array.from(bytes),
    };
    activePgm = pgm;
    activeMeta = {
      resolution: String(data.resolution),
      // Keep origin text format for existing renderer helpers; yaw is stored separately.
      origin: `[${data.origin[0]}, ${data.origin[1]}, 0]`,
      origin_yaw: String(data.origin_yaw || 0),
      occupied_thresh: "0.65",
      free_thresh: "0.196",
    };
    // OccupancyGrid data are row-major from grid (0,0) at lower-left; flip Y once
    // during rasterization so world<->pixel conversion matches saved-map behavior.
    mapBitmap = buildMapBitmap(pgm, { flipY: true });
    if (!mapLiveInitializedView) {
      resetViewToFit();
      mapLiveInitializedView = true;
    }
    renderScene();
    refreshMetaPanel();
    mapStatus.textContent = `建图 ${rid} ${data.width}×${data.height} · res ${data.resolution} m/cell`;
  } finally {
    mapLiveInFlight = false;
  }
}

function startMapLivePolling() {
  stopMapLivePolling();
  mapLiveInitializedView = false;
  applyLiveMappingFrame().catch(() => {});
  mapLiveTimer = setInterval(() => {
    applyLiveMappingFrame().catch(() => {});
  }, 400);
}

async function postSaveMap(mapName, robotIdForMapping = "") {
  const body = { map_name: mapName };
  const rid = String(robotIdForMapping || "").trim();
  if (rid) {
    body.robot_id = rid;
  }
  const res = await fetch(`${API_BASE_URL}/api/mapping/save`, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  let payload = {};
  try {
    payload = await res.json();
  } catch {
    /* ignore */
  }
  if (!res.ok) {
    throw new Error(payload.error || `保存失败 (${res.status})`);
  }
  return payload;
}

async function pollRobotSensor(robotId, sensor, generation) {
  const controller = new AbortController();
  sensorPollControllers.add(controller);
  const timeout = setTimeout(() => controller.abort(), 5000);
  try {
    const data = await fetchJsonOptional(`${API_BASE_URL}/api/robot/${encodeURIComponent(robotId)}/${sensor}`, {
      cache: "no-store", signal: controller.signal,
    });
    if (generation !== sensorPollGeneration) return;
    const cache = sensor === "planned_path" ? latestPathByRobot : latestScanByRobot;
    if (data) cache[robotId] = data;
    else delete cache[robotId];
    scheduleMapPaint();
  } catch {
    // A dropped sample must not stop later paths, scans or other robots.
  } finally {
    clearTimeout(timeout);
    sensorPollControllers.delete(controller);
  }
}

function startSensorPolling() {
  stopSensorPolling();
  const generation = sensorPollGeneration;
  const wantScan = scan2dToggle && scan2dToggle.checked;
  const wantPath = plannedPathToggle && plannedPathToggle.checked;
  if (wantScan) startScanStream();
  else stopScanStream();
  if (!wantScan && !wantPath) return;
  const poll = async () => {
    if (generation !== sensorPollGeneration || sensorPollInFlight) return;
    sensorPollInFlight = true;
    try {
      const requests = [];
      getRobotsOnCurrentMap().forEach((robot) => {
        if (plannedPathToggle?.checked) requests.push(pollRobotSensor(robot.id, "planned_path", generation));
        if (scan2dToggle?.checked && !scanStreamActive) requests.push(pollRobotSensor(robot.id, "scan_2d", generation));
      });
      await Promise.allSettled(requests);
    } finally {
      if (generation === sensorPollGeneration) sensorPollInFlight = false;
    }
  };
  poll();
  sensorPollTimer = setInterval(poll, 250);
}

function bindMapInteractions() {
  canvas.addEventListener("wheel", onWheel, { passive: false });
  canvas.addEventListener("mousedown", onMouseDown);
  window.addEventListener("mousemove", onMouseMove);
  window.addEventListener("mouseup", onMouseUp);
  canvas.addEventListener("mouseleave", onMouseUp);
}

function setSettingsFormDisabled(disabled) {
  if (!settingsForm) return;
  Array.from(settingsForm.elements).forEach((element) => { element.disabled = !!disabled; });
}

function settingsValuesFromEnvelope(envelope) {
  const value = envelope && envelope.settings ? envelope.settings : {};
  return {
    maxLinearSpeed: Number(value.max_linear_speed ?? 0.18),
    maxAngularSpeed: Number(value.max_angular_speed ?? 0.6),
    inflationRadius: Number(value.inflation_radius ?? 0.55),
  };
}

function fillSettingsForm(envelope) {
  if (!settingsForm) return;
  const values = settingsValuesFromEnvelope(envelope);
  settingsForm.elements.maxLinearSpeed.value = values.maxLinearSpeed;
  settingsForm.elements.maxAngularSpeed.value = values.maxAngularSpeed;
  settingsForm.elements.inflationRadius.value = values.inflationRadius;
}

function showSettingsBinding(envelope, runtime = null) {
  if (!settingsBindingStatus) return;
  const rid = String((envelope && envelope.robot_id) || (settingsRobotId && settingsRobotId.value) || "");
  const state = String((runtime && runtime.state) || (envelope && envelope.last_apply && envelope.last_apply.state) || "saved");
  const onlineText = envelope && envelope.online ? "在线" : "离线";
  const sourceText = envelope && envelope.source === "saved" ? "已绑定持久配置" : "当前使用系统默认值";
  const runtimeMessage = String((runtime && runtime.message) || "").trim();
  settingsBindingStatus.dataset.state = state;
  settingsBindingStatus.textContent = runtimeMessage || `${rid} · ${onlineText} · ${sourceText}；保存后重启仍然有效。`;
}

async function loadSettingsForRobot(robotId) {
  const sequence = ++settingsLoadSequence;
  const rid = String(robotId || "").trim();
  if (!rid || !settingsForm) {
    setSettingsFormDisabled(true);
    if (settingsBindingStatus) settingsBindingStatus.textContent = "请选择机器人。配置不会再保存在当前浏览器中。";
    return;
  }
  let loaded = false;
  setSettingsFormDisabled(true);
  if (settingsMessage) settingsMessage.textContent = "正在读取机器人配置…";
  try {
    const envelope = await fetchJson(`${API_BASE_URL}/api/robot/settings?robot_id=${encodeURIComponent(rid)}`, { cache: "no-store" });
    if (sequence !== settingsLoadSequence || !settingsRobotId || settingsRobotId.value !== rid) return;
    fillSettingsForm(envelope);
    showSettingsBinding(envelope);
    loaded = true;
    if (settingsMessage) settingsMessage.textContent = envelope.source === "saved" ? "已从服务器读取该机器人配置。" : "该机器人尚无单独配置，显示系统默认值。";
  } catch (err) {
    if (sequence !== settingsLoadSequence) return;
    if (settingsMessage) settingsMessage.textContent = `读取失败：${err.message || err}`;
  } finally {
    if (loaded && sequence === settingsLoadSequence && settingsRobotId && settingsRobotId.value === rid) setSettingsFormDisabled(false);
  }
}

function syncSettingsRobotSelect() {
  if (!settingsRobotId) return;
  const previous = settingsRobotId.value;
  const robots = mergePresenceRows();
  const signature = JSON.stringify(robots.map((row) => [row.id, row.model, row.online]));
  if (signature === settingsRobotOptionsSignature) return;
  settingsRobotOptionsSignature = signature;
  settingsRobotId.replaceChildren();
  robots.forEach((row) => {
    const option = document.createElement("option");
    option.value = row.id;
    option.textContent = `${row.id}${row.model ? ` (${row.model})` : ""} · ${row.online ? "在线" : "离线"}`;
    settingsRobotId.appendChild(option);
  });
  if (!robots.length) {
    settingsLoadSequence += 1;
    const option = document.createElement("option");
    option.value = "";
    option.textContent = "暂无机器人";
    settingsRobotId.appendChild(option);
    settingsRobotId.disabled = true;
    setSettingsFormDisabled(true);
    return;
  }
  settingsRobotId.disabled = false;
  settingsRobotId.value = robots.some((row) => row.id === previous) ? previous : robots[0].id;
  loadSettingsForRobot(settingsRobotId.value);
}

function initSettings() {
  if (!settingsForm || !settingsRobotId) return;
  syncSettingsRobotSelect();
  settingsRobotId.addEventListener("change", () => loadSettingsForRobot(settingsRobotId.value));
  settingsForm.addEventListener("submit", async (e) => {
    e.preventDefault();
    const robotId = settingsRobotId.value.trim();
    if (!robotId) return;
    const sequence = ++settingsLoadSequence;
    const payload = {
      robot_id: robotId,
      settings: {
        max_linear_speed: Number(settingsForm.elements.maxLinearSpeed.value),
        max_angular_speed: Number(settingsForm.elements.maxAngularSpeed.value),
        inflation_radius: Number(settingsForm.elements.inflationRadius.value),
      },
    };
    setSettingsFormDisabled(true);
    if (settingsMessage) settingsMessage.textContent = `正在保存并应用到 ${robotId}…`;
    try {
      const envelope = await fetchJson(`${API_BASE_URL}/api/robot/settings`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
      });
      if (sequence !== settingsLoadSequence || settingsRobotId.value !== robotId) return;
      fillSettingsForm(envelope);
      showSettingsBinding(envelope, envelope.runtime);
      if (settingsMessage) settingsMessage.textContent = `${envelope.runtime.message}（${new Date().toLocaleString()}）`;
      appendLog(`${robotId} 参数保存结果: ${envelope.runtime.state} ${JSON.stringify(payload.settings)}`);
    } catch (err) {
      if (sequence !== settingsLoadSequence || settingsRobotId.value !== robotId) return;
      if (settingsMessage) settingsMessage.textContent = `保存失败：${err.message || err}`;
    } finally {
      if (sequence === settingsLoadSequence && settingsRobotId.value === robotId) setSettingsFormDisabled(false);
    }
  });
}

function getLogs() {
  try {
    const logs = JSON.parse(localStorage.getItem(LOGS_KEY) || "[]");
    return Array.isArray(logs) ? logs.filter((entry) => typeof entry === "string") : [];
  } catch { return []; }
}

function setLogs(logs) {
  try { localStorage.setItem(LOGS_KEY, JSON.stringify(logs)); } catch { /* logging must not interrupt an operation */ }
}

function appendLog(message) {
  const logs = getLogs();
  logs.unshift(`[${new Date().toLocaleTimeString()}] ${message}`);
  setLogs(logs.slice(0, 200));
}

let logBagEntries = [];
const MAX_LOG_BAG_REPLAY_SELECTION = 24;
let selectedLogBagIndices = new Set();
let logBagFileChecked = new Map();
let logBagRobotOptions = [];

function flattenLogBagEntries(payload) {
  const out = [];
  const robots = Array.isArray(payload && payload.robots) ? payload.robots : [];
  robots.forEach((robot) => {
    const bags = Array.isArray(robot.bags) ? robot.bags : [];
    bags.forEach((bag) => {
      out.push({
        ...bag,
        robotName: bag.robot_name || robot.robot_name || "",
        matchPath: robot.match_path || "",
      });
    });
  });
  return out;
}

function extractLogBagRobots(payload) {
  const robots = Array.isArray(payload && payload.robots) ? payload.robots : [];
  return robots
    .map((r) => String((r && r.robot_name) || "").trim())
    .filter(Boolean);
}

async function loadLogBagRobotOptions() {
  const names = new Set();
  try {
    const cache = await fetchJson(`${API_BASE_URL}/api/robot/status/cache`);
    const items = Array.isArray(cache && cache.items) ? cache.items : [];
    items.forEach((it) => {
      const id = String((it && (it.id || it.robot_id || it.name)) || "").trim();
      if (id) names.add(id);
    });
  } catch (e) {
    // Robot cache can be unavailable while backend starts; match.json still works.
  }
  try {
    if (webBootstrapData && webBootstrapData.log_bag) {
      extractLogBagRobots(webBootstrapData.log_bag).forEach((name) => names.add(name));
    } else {
      const res = await fetch(`${API_BASE_URL}/api/log_bag/matches`, { cache: "no-store" });
      const payload = await res.json();
      if (res.ok) {
        extractLogBagRobots(payload).forEach((name) => names.add(name));
      }
    }
  } catch (e) {
    // ignore; the selected robot fetch below will surface any real error
  }
  logBagRobotOptions = Array.from(names).sort();
}

function renderLogBagRobotSelect() {
  if (!logBagRobotSelect) return;
  const previous = logBagRobotSelect.value;
  logBagRobotSelect.innerHTML = "";
  if (logBagRobotOptions.length === 0) {
    const opt = document.createElement("option");
    opt.value = "";
    opt.textContent = "暂无机器人";
    logBagRobotSelect.appendChild(opt);
    logBagRobotSelect.disabled = true;
    return;
  }
  logBagRobotSelect.disabled = false;
  logBagRobotOptions.forEach((name) => {
    const opt = document.createElement("option");
    opt.value = name;
    opt.textContent = name;
    logBagRobotSelect.appendChild(opt);
  });
  if (previous && logBagRobotOptions.includes(previous)) {
    logBagRobotSelect.value = previous;
  }
}

function formatLogBagSize(bytes) {
  const n = Number(bytes || 0);
  if (!Number.isFinite(n) || n <= 0) return "未知大小";
  if (n >= 1024 * 1024) return `${(n / 1024 / 1024).toFixed(1)} MB`;
  if (n >= 1024) return `${(n / 1024).toFixed(1)} KB`;
  return `${n} B`;
}

function formatLogBagReason(reason) {
  const labels = {
    size_limit: "达到分包阈值",
    shutdown: "录制停止",
    recorder_exit: "录制器退出",
    missing_robot_status: "录制异常：缺少 robot_status",
    startup_recovery: "启动恢复",
    startup_recovery_unrepaired: "恢复未完成",
    task_started: "旧版任务开始切包",
    task_finished: "旧版任务结束切包",
    task_transition: "旧版任务切换切包",
    recording: "录制中 · 仅回放",
  };
  const key = String(reason || "");
  return labels[key] || key;
}

function formatLogBagTimestamp(value) {
  const raw = String(value || "").trim();
  if (!raw) return "无时间";
  const date = new Date(raw);
  if (!Number.isFinite(date.getTime())) return raw;
  const parts = new Intl.DateTimeFormat("en-CA", {
    timeZone: "Asia/Shanghai",
    year: "numeric",
    month: "2-digit",
    day: "2-digit",
    hour: "2-digit",
    minute: "2-digit",
    second: "2-digit",
    hourCycle: "h23",
  }).formatToParts(date);
  const fields = Object.fromEntries(parts.map((part) => [part.type, part.value]));
  return `${fields.year}-${fields.month}-${fields.day} ${fields.hour}:${fields.minute}:${fields.second} CST`;
}

function basenameOfLogPath(path) {
  const text = String(path || "");
  const slash = text.lastIndexOf("/");
  return slash >= 0 ? text.slice(slash + 1) : text;
}

function toggleLogBagSelection(idx, checked) {
  if (checked) {
    selectedLogBagIndices.add(idx);
  } else {
    selectedLogBagIndices.delete(idx);
  }
  renderLogBagList();
  renderLogBagFiles();
}

function updateLogBagSelectAllState() {
  if (!logBagSelectAll) return;
  const deletableIndices = logBagEntries
    .map((entry, index) => entry && entry.deletable !== false ? index : -1)
    .filter((index) => index >= 0);
  const selectedCount = deletableIndices.filter((index) => selectedLogBagIndices.has(index)).length;
  logBagSelectAll.disabled = deletableIndices.length === 0;
  logBagSelectAll.checked = deletableIndices.length > 0 && selectedCount === deletableIndices.length;
  logBagSelectAll.indeterminate = selectedCount > 0 && selectedCount < deletableIndices.length;
}

function toggleAllLogBags(checked) {
  selectedLogBagIndices = checked
    ? new Set(logBagEntries
      .map((entry, index) => entry && entry.deletable !== false ? index : -1)
      .filter((index) => index >= 0))
    : new Set();
  renderLogBagList();
  renderLogBagFiles();
}

function renderLogBagList() {
  if (!logBagList) return;
  logBagList.innerHTML = "";
  updateLogBagSelectAllState();
  if (logBagEntries.length === 0) {
    const li = document.createElement("li");
    li.className = "log-bag-empty";
    li.textContent = logBagRobotSelect && logBagRobotSelect.value
      ? "无 log"
      : "请先选择机器人";
    logBagList.appendChild(li);
    renderLogBagFiles();
    return;
  }
  logBagEntries.slice(0, MAX_RENDERED_LOG_BAGS).forEach((entry, idx) => {
    const li = document.createElement("li");
    const selected = selectedLogBagIndices.has(idx);
    li.className = `log-bag-item${selected ? " log-bag-item--selected" : ""}`;
    li.dataset.index = String(idx);

    const checkboxId = `log-bag-select-${idx}`;
    const checkbox = document.createElement("input");
    checkbox.type = "checkbox";
    checkbox.id = checkboxId;
    checkbox.className = "log-bag-item__checkbox";
    checkbox.checked = selected;
    checkbox.addEventListener("change", () => {
      toggleLogBagSelection(idx, checkbox.checked);
    });
    li.appendChild(checkbox);

    const body = document.createElement("label");
    body.className = "log-bag-item__body";
    body.htmlFor = checkboxId;

    const title = document.createElement("div");
    title.className = "log-bag-item__title";
    title.textContent = (basenameOfLogPath(entry.bag) || "(unknown bag)") +
      (entry.live ? "（录制中）" : "");
    body.appendChild(title);

    const meta = document.createElement("div");
    meta.className = "log-bag-item__meta";
    meta.textContent = [
      formatLogBagTimestamp(entry.ended_at || entry.started_at),
      formatLogBagSize(entry.bytes),
      formatLogBagReason(entry.reason),
    ].filter(Boolean).join(" · ");
    body.appendChild(meta);

    const tags = Array.isArray(entry.tags) ? entry.tags : [];
    const tagRow = document.createElement("div");
    tagRow.className = "log-bag-tags";
    if (tags.length === 0) {
      const empty = document.createElement("span");
      empty.className = "log-bag-tag log-bag-tag--empty";
      empty.textContent = "no tag";
      tagRow.appendChild(empty);
    } else {
      tags.forEach((tag) => {
        const chip = document.createElement("span");
        chip.className = "log-bag-tag";
        chip.textContent = tag;
        tagRow.appendChild(chip);
      });
    }
    body.appendChild(tagRow);
    li.appendChild(body);
    logBagList.appendChild(li);
  });
  if (logBagEntries.length > MAX_RENDERED_LOG_BAGS) {
    const notice = document.createElement("li");
    notice.className = "log-bag-empty";
    notice.textContent = `共 ${logBagEntries.length} 个 bag；为保证页面流畅，仅展示最新 ${MAX_RENDERED_LOG_BAGS} 个。“全选”仍会选择全部可删除 bag。`;
    logBagList.appendChild(notice);
  }
  updateLogBagSelectAllState();
}

function selectedLogBagFiles() {
  const files = [];
  const seen = new Set();
  Array.from(selectedLogBagIndices)
    .sort((a, b) => a - b)
    .forEach((idx) => {
      const entry = logBagEntries[idx];
      if (!entry || !Array.isArray(entry.files)) return;
      entry.files.forEach((file) => {
        if (!file || !file.path || seen.has(file.path)) return;
        seen.add(file.path);
        files.push({
          ...file,
          bagTitle: basenameOfLogPath(entry.bag) || entry.bag || "bag",
        });
      });
    });
  return files;
}

function defaultLogBagFileChecked(file) {
  return file.kind === "bag" && file.downloadable !== false;
}

function selectedLogBagsForReplay() {
  return Array.from(selectedLogBagIndices)
    .sort((a, b) => a - b)
    .map((index) => logBagEntries[index])
    .filter((entry) => {
      if (!entry || !entry.bag) return false;
      return Array.isArray(entry.files) &&
        entry.files.some((file) => file && file.kind === "bag" && file.exists);
    });
}

function updateLogBagDownloadState() {
  const checked = Array.from(
    document.querySelectorAll(".log-bag-file-list input[type='checkbox']:checked")
  ).map((el) => el.value);
  if (btnDownloadLogBag) btnDownloadLogBag.disabled = checked.length === 0;
  const bagCount = selectedLogBagIndices.size;
  const selectedEntries = Array.from(selectedLogBagIndices)
    .map((index) => logBagEntries[index])
    .filter(Boolean);
  const allDeletable = bagCount > 0 &&
    selectedEntries.length === bagCount &&
    selectedEntries.every((entry) => entry.deletable !== false);
  if (btnDeleteLogBag) {
    btnDeleteLogBag.disabled = !allDeletable;
    btnDeleteLogBag.title = allDeletable
      ? "删除所选已归档 bag"
      : bagCount > 0
        ? "录制中的 bag 不能删除"
        : "请先选择 bag";
  }
  if (btnPlayLogBag) {
    const playable = selectedLogBagsForReplay();
    const allPlayable = bagCount > 0 && playable.length === bagCount;
    const withinLimit = bagCount <= MAX_LOG_BAG_REPLAY_SELECTION;
    btnPlayLogBag.disabled = !allPlayable || !withinLimit;
    btnPlayLogBag.title = !withinLimit
      ? `一次最多回放 ${MAX_LOG_BAG_REPLAY_SELECTION} 个 bag`
      : allPlayable
        ? `按录制时间连续回放 ${bagCount} 个 bag，不启动 ROS`
        : "请选择一个或多个可用的 bag";
  }
  if (logBagSelectionSummary) {
    logBagSelectionSummary.textContent =
      checked.length === 0
        ? bagCount > 0
          ? "未勾选下载文件"
          : "未选择 bag"
        : `${bagCount} 个 bag · ${checked.length} 个文件`;
  }
}

function renderLogBagFiles() {
  if (!logBagFileList || !logBagFileHint) return;
  logBagFileList.innerHTML = "";
  const files = selectedLogBagFiles();
  if (selectedLogBagIndices.size === 0) {
    logBagFileHint.hidden = false;
    logBagFileHint.textContent = "请先在左侧勾选一个或多个 bag。";
    updateLogBagDownloadState();
    return;
  }
  if (files.length === 0) {
    logBagFileHint.hidden = false;
    logBagFileHint.textContent = "所选 bag 没有关联文件。";
    updateLogBagDownloadState();
    return;
  }
  logBagFileHint.hidden = true;

  let groupTitle = "";
  files.slice(0, MAX_RENDERED_LOG_FILES).forEach((file, idx) => {
    if (file.bagTitle !== groupTitle) {
      groupTitle = file.bagTitle;
      const heading = document.createElement("div");
      heading.className = "log-bag-file-group";
      heading.textContent = groupTitle;
      logBagFileList.appendChild(heading);
    }

    const id = `log-bag-file-${idx}`;
    const row = document.createElement("label");
    row.className = `log-bag-file${file.exists ? "" : " log-bag-file--missing"}`;
    row.htmlFor = id;

    const input = document.createElement("input");
    input.type = "checkbox";
    input.id = id;
    input.value = file.path;
    const checked = logBagFileChecked.has(file.path)
      ? logBagFileChecked.get(file.path)
      : defaultLogBagFileChecked(file);
    if (!logBagFileChecked.has(file.path)) {
      logBagFileChecked.set(file.path, checked);
    }
    input.checked = checked;
    input.disabled = !file.exists || file.downloadable === false;
    input.addEventListener("change", () => {
      logBagFileChecked.set(file.path, input.checked);
      updateLogBagDownloadState();
    });
    row.appendChild(input);

    const body = document.createElement("span");
    body.className = "log-bag-file__body";
    const name = document.createElement("span");
    name.className = "log-bag-file__name";
    name.textContent = basenameOfLogPath(file.path);
    const meta = document.createElement("span");
    meta.className = "log-bag-file__meta";
    meta.textContent = `${file.kind || "file"}${file.is_dir ? " · directory" : ""}${file.exists ? "" : " · missing"}${file.downloadable === false ? " · 录制中不可下载" : ""}`;
    body.appendChild(name);
    body.appendChild(meta);
    row.appendChild(body);
    logBagFileList.appendChild(row);
  });
  if (files.length > MAX_RENDERED_LOG_FILES) {
    const notice = document.createElement("p");
    notice.className = "log-bag-empty";
    notice.textContent = `所选 bag 共关联 ${files.length} 个文件；当前仅展示前 ${MAX_RENDERED_LOG_FILES} 个。`;
    logBagFileList.appendChild(notice);
  }
  updateLogBagDownloadState();
}

async function refreshLogBags() {
  if (!logBagStatus) return;
  logBagStatus.textContent = "正在读取机器人列表...";
  try {
    await loadLogBagRobotOptions();
    renderLogBagRobotSelect();
    const robotName = logBagRobotSelect ? String(logBagRobotSelect.value || "").trim() : "";
    if (!robotName) {
      logBagEntries = [];
      selectedLogBagIndices = new Set();
      logBagFileChecked = new Map();
      renderLogBagList();
      renderLogBagFiles();
      logBagStatus.textContent = "无机器人，暂无日志索引";
      return;
    }
    logBagStatus.textContent = `正在读取 ${robotName} 的归档和活动 bag...`;
    const url = `${API_BASE_URL}/api/log_bag/matches?robot_name=${encodeURIComponent(robotName)}`;
    const res = await fetch(url, { cache: "no-store" });
    const payload = await res.json();
    if (!res.ok) throw new Error(payload.error || "读取日志索引失败");
    logBagEntries = flattenLogBagEntries(payload);
    logBagFileChecked = new Map();
    selectedLogBagIndices = logBagEntries.length > 0 ? new Set([0]) : new Set();
    renderLogBagList();
    renderLogBagFiles();
    logBagStatus.textContent =
      logBagEntries.length > 0 ? `${robotName}：已加载 ${logBagEntries.length} 个 bag` : `${robotName}：无 log`;
  } catch (err) {
    logBagEntries = [];
    selectedLogBagIndices = new Set();
    logBagFileChecked = new Map();
    renderLogBagList();
    renderLogBagFiles();
    logBagStatus.textContent = `读取失败：${err.message || err}`;
  }
}

async function downloadSelectedLogBagFiles() {
  const checked = Array.from(
    document.querySelectorAll(".log-bag-file-list input[type='checkbox']:checked")
  ).map((el) => el.value);
  if (checked.length === 0) return;
  if (btnDownloadLogBag) btnDownloadLogBag.disabled = true;
  if (logBagStatus) logBagStatus.textContent = "正在打包下载...";
  try {
    const res = await fetch(`${API_BASE_URL}/api/log_bag/download`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ files: checked }),
    });
    if (!res.ok) {
      let message = "下载失败";
      try {
        const payload = await res.json();
        message = payload.error || message;
      } catch (e) {
        // ignore non-json error bodies
      }
      throw new Error(message);
    }
    const blob = await res.blob();
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `openDelivery_logs_${Date.now()}.zip`;
    document.body.appendChild(a);
    a.click();
    a.remove();
    URL.revokeObjectURL(url);
    if (logBagStatus) logBagStatus.textContent = "下载已开始";
  } catch (err) {
    if (logBagStatus) logBagStatus.textContent = `下载失败：${err.message || err}`;
  } finally {
    updateLogBagDownloadState();
  }
}

async function deleteSelectedLogBags() {
  const entries = Array.from(selectedLogBagIndices)
    .sort((a, b) => a - b)
    .map((index) => logBagEntries[index])
    .filter((entry) => entry && entry.bag);
  if (entries.length === 0) return;
  const names = entries.map((entry) => basenameOfLogPath(entry.bag));
  const preview = names.slice(0, 20).join("\n");
  const remainder = names.length > 20 ? `\n……另有 ${names.length - 20} 个` : "";
  if (!window.confirm(`确定删除所选 ${entries.length} 个 bag？\n\n${preview}${remainder}\n\n无其他 bag 引用的关联 txt 也会删除。`)) {
    return;
  }
  if (btnDeleteLogBag) btnDeleteLogBag.disabled = true;
  if (logBagStatus) logBagStatus.textContent = "正在删除所选 bag...";
  try {
    const res = await fetch(`${API_BASE_URL}/api/log_bag/delete`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ bags: entries.map((entry) => entry.bag) }),
    });
    const payload = await res.json();
    if (!res.ok) throw new Error(payload.error || "删除失败");
    const txtCount = Array.isArray(payload.deleted_txt) ? payload.deleted_txt.length : 0;
    await refreshLogBags();
    if (logBagStatus) {
      logBagStatus.textContent = `已删除 ${entries.length} 个 bag${txtCount ? `，同时删除 ${txtCount} 个孤立 txt` : ""}`;
    }
  } catch (err) {
    if (logBagStatus) logBagStatus.textContent = `删除失败：${err.message || err}`;
    updateLogBagDownloadState();
  }
}

const bagReplayState = {
  data: null,
  mapPgm: null,
  mapMeta: null,
  mapBitmap: null,
  semanticBitmap: null,
  points: [],
  availableMaps: [],
  mapName: "",
  currentTime: 0,
  speed: 1,
  playing: false,
  scrubbing: false,
  animationFrame: 0,
  lastAnimationTime: 0,
  viewScale: 1,
  panX: 0,
  panY: 0,
  dragging: false,
  dragStartX: 0,
  dragStartY: 0,
  dragPanX: 0,
  dragPanY: 0,
  loadToken: 0,
  imageMarkerGroups: [],
  imageMarkerButtons: [],
  activeImageMarkerIndex: -1,
  focusImageMarkerIndex: -1,
};
const bagReplayCtx = bagReplayCanvas ? bagReplayCanvas.getContext("2d") : null;

function formatBagReplayTime(value) {
  const seconds = Math.max(0, Number(value) || 0);
  const minutes = Math.floor(seconds / 60);
  const remaining = seconds - minutes * 60;
  return String(minutes).padStart(2, "0") + ":" + remaining.toFixed(3).padStart(6, "0");
}

function groupBagReplayImageMarkers(rows, duration) {
  if (!Array.isArray(rows) || duration < 0) return [];
  const samples = rows
    .map((row) => ({
      t: Number(row && row.t),
      camera: row && row.camera,
      segmentIndex: Number(row && row.segment_index) || 0,
    }))
    .filter((row) => Number.isFinite(row.t) && row.t >= 0 &&
      row.t <= duration + 0.000001 && (row.camera === "front" || row.camera === "front_down"))
    .sort((a, b) => a.t - b.t || a.segmentIndex - b.segmentIndex);
  const groups = [];
  for (const sample of samples) {
    const previous = groups[groups.length - 1];
    // One task boundary gives both cameras the same bag timestamp. Keep
    // nearby but different timestamps as separate, clickable captures.
    if (previous && previous.segmentIndex === sample.segmentIndex &&
      Math.round(sample.t * 1_000_000) === Math.round(previous.firstTime * 1_000_000) &&
      !previous.cameras.includes(sample.camera)) {
      previous.t = sample.t;
      previous.cameras.push(sample.camera);
    } else {
      groups.push({
        t: sample.t,
        firstTime: sample.t,
        segmentIndex: sample.segmentIndex,
        cameras: [sample.camera],
      });
    }
  }
  return groups;
}

function bagReplayImageMarkerLanes(groups, duration, width) {
  const laneLastPixel = [-Infinity, -Infinity, -Infinity];
  return groups.map((group) => {
    const pixel = duration > 0 ? group.t / duration * width : 0;
    let lane = laneLastPixel.findIndex((last) => pixel - last >= 16);
    if (lane < 0) lane = laneLastPixel.indexOf(Math.min(...laneLastPixel));
    laneLastPixel[lane] = pixel;
    return lane;
  });
}

function layoutBagReplayImageMarkers() {
  if (!bagReplayImageMarkers || !bagReplayState.data) return;
  const groups = bagReplayState.imageMarkerGroups;
  const duration = Math.max(0, Number(bagReplayState.data.duration) || 0);
  const lanes = bagReplayImageMarkerLanes(
    groups, duration, bagReplayImageMarkers.clientWidth || 600);
  let maxLane = 0;
  lanes.forEach((lane, index) => {
    const button = bagReplayState.imageMarkerButtons[index];
    if (button) button.style.top = (1 + lane * 17) + "px";
    maxLane = Math.max(maxLane, lane);
  });
  bagReplayImageMarkers.style.height = (18 + maxLane * 17) + "px";
}

function renderBagReplayImageMarkers() {
  if (!bagReplayImageMarkers) return;
  bagReplayImageMarkers.replaceChildren();
  bagReplayState.imageMarkerGroups = [];
  bagReplayState.imageMarkerButtons = [];
  bagReplayState.activeImageMarkerIndex = -1;
  bagReplayState.focusImageMarkerIndex = -1;
  const data = bagReplayState.data;
  if (!data) return;
  const duration = Math.max(0, Number(data.duration) || 0);
  const groups = groupBagReplayImageMarkers(bagReplayTimeline("images"), duration);
  bagReplayState.imageMarkerGroups = groups;
  const fragment = document.createDocumentFragment();
  groups.forEach((group, index) => {
    const button = document.createElement("button");
    const cameras = group.cameras.map((camera) =>
      camera === "front_down" ? "下视" : "前视").join(" / ");
    const segment = Array.isArray(data.segments)
      ? data.segments.find((row) => Number(row.index) === group.segmentIndex)
      : null;
    const bagName = segment ? basenameOfLogPath(segment.bag) : "";
    const label = `图像记录 ${formatBagReplayTime(group.t)} · ${cameras}` +
      (bagName ? ` · ${bagName}` : "") + "，按回车查看";
    button.type = "button";
    button.className = "bag-replay-image-marker";
    button.style.left = (duration > 0 ? 100 * group.t / duration : 0) + "%";
    button.dataset.markerIndex = String(index);
    button.tabIndex = index === 0 ? 0 : -1;
    button.setAttribute("aria-label", label);
    button.title = label;
    button.textContent = "●";
    fragment.appendChild(button);
    bagReplayState.imageMarkerButtons.push(button);
  });
  bagReplayImageMarkers.appendChild(fragment);
  if (groups.length) bagReplayState.focusImageMarkerIndex = 0;
  layoutBagReplayImageMarkers();
  updateBagReplayImageMarkerActive();
}

function updateBagReplayImageMarkerActive() {
  const groups = bagReplayState.imageMarkerGroups;
  let low = 0;
  let high = groups.length - 1;
  let active = -1;
  while (low <= high) {
    const middle = Math.floor((low + high) / 2);
    if (groups[middle].t <= bagReplayState.currentTime) {
      active = middle;
      low = middle + 1;
    } else {
      high = middle - 1;
    }
  }
  const previous = bagReplayState.activeImageMarkerIndex;
  if (previous === active) return;
  for (const index of [previous, active]) {
    const button = bagReplayState.imageMarkerButtons[index];
    if (!button) continue;
    button.classList.toggle("is-active", index === active);
    if (index === active) button.setAttribute("aria-current", "true");
    else button.removeAttribute("aria-current");
  }
  bagReplayState.activeImageMarkerIndex = active;
}

function focusBagReplayImageMarker(index, focus) {
  const buttons = bagReplayState.imageMarkerButtons;
  if (!buttons[index]) return;
  const previous = buttons[bagReplayState.focusImageMarkerIndex];
  if (previous) previous.tabIndex = -1;
  buttons[index].tabIndex = 0;
  bagReplayState.focusImageMarkerIndex = index;
  if (focus) buttons[index].focus();
}

function seekBagReplayImageMarker(index) {
  const group = bagReplayState.imageMarkerGroups[index];
  if (!group || !bagReplayState.data) return;
  setBagReplayPlaying(false);
  bagReplayState.currentTime = group.t;
  renderBagReplayFrame();
}

function bagReplaySegmentAt(time) {
  const segments = bagReplayState.data && bagReplayState.data.segments;
  if (!Array.isArray(segments) || segments.length === 0) return null;
  let low = 0;
  let high = segments.length - 1;
  let found = 0;
  while (low <= high) {
    const middle = Math.floor((low + high) / 2);
    if (Number(segments[middle].start) <= time) {
      found = middle;
      low = middle + 1;
    } else {
      high = middle - 1;
    }
  }
  return segments[found] || null;
}

function bagReplayRecordedMapAt(time) {
  const timeline = bagReplayState.data && bagReplayState.data.timeline;
  const rows = timeline && Array.isArray(timeline.maps) ? timeline.maps : [];
  let low = 0;
  let high = rows.length - 1;
  let found = -1;
  while (low <= high) {
    const middle = Math.floor((low + high) / 2);
    if (Number(rows[middle].t) <= time) {
      found = middle;
      low = middle + 1;
    } else {
      high = middle - 1;
    }
  }
  return found >= 0 ? String(rows[found].current_map || "") : "";
}

function bagReplaySegmentsCompatible(sample, activeSegment, time, allowMapChange = false) {
  if (!activeSegment || !sample || sample.segment_index == null) return true;
  const sampleIndex = Number(sample.segment_index);
  const segments = bagReplayState.data && bagReplayState.data.segments;
  const sampleSegment = Array.isArray(segments)
    ? segments.find((segment) => Number(segment.index) === sampleIndex)
    : null;
  if (!sampleSegment) return false;
  const sampleRobot = String(sampleSegment.robot_name || "");
  const activeRobot = String(activeSegment.robot_name || "");
  if (sampleRobot && activeRobot && sampleRobot !== activeRobot) return false;
  if (allowMapChange) return true;
  const sampleMap = bagReplayRecordedMapAt(Number(sample.t)) ||
    String(sampleSegment.map_name || sampleSegment.initial_map_name || "");
  const activeMap = bagReplayRecordedMapAt(Number(time)) ||
    String(activeSegment.initial_map_name || activeSegment.map_name || "");
  return !sampleMap || !activeMap || sampleMap === activeMap;
}

function latestBagReplaySample(rows, time) {
  if (!Array.isArray(rows) || rows.length === 0) return null;
  let low = 0;
  let high = rows.length - 1;
  let found = -1;
  while (low <= high) {
    const middle = Math.floor((low + high) / 2);
    if (Number(rows[middle].t) <= time) {
      found = middle;
      low = middle + 1;
    } else {
      high = middle - 1;
    }
  }
  if (found < 0) return null;
  const sample = rows[found];
  const segment = bagReplaySegmentAt(time);
  if (!bagReplaySegmentsCompatible(sample, segment, time)) return null;
  return sample;
}

function bagReplayTimeline(name) {
  const timeline = bagReplayState.data && bagReplayState.data.timeline;
  return timeline && Array.isArray(timeline[name]) ? timeline[name] : [];
}

function bagReplayPoseAt(time) {
  return latestBagReplaySample(bagReplayTimeline("poses"), time);
}

function bagReplayPathAt(time) {
  const rows = bagReplayTimeline("paths");
  if (rows.length === 0) return null;
  let low = 0;
  let high = rows.length - 1;
  let found = -1;
  while (low <= high) {
    const middle = Math.floor((low + high) / 2);
    if (Number(rows[middle].t) <= time) {
      found = middle;
      low = middle + 1;
    } else {
      high = middle - 1;
    }
  }
  const segment = bagReplaySegmentAt(time);
  const isMapFrame = (row) => {
    const frame = String(row.frame_id || "").replace(/^\/+|\/+$/g, "");
    return frame === "map" || frame.endsWith("/map");
  };
  for (const preferReceivedGlobal of [true, false]) {
    for (let index = found; index >= 0; index -= 1) {
      const row = rows[index];
      if (!bagReplaySegmentsCompatible(row, segment, time) || !isMapFrame(row)) continue;
      if (preferReceivedGlobal && !String(row.topic || "").endsWith("/received_global_plan")) {
        continue;
      }
      return row;
    }
  }
  return null;
}

function bagReplayMapAt(time) {
  const segment = bagReplaySegmentAt(time);
  return bagReplayRecordedMapAt(time) ||
    (segment && (segment.initial_map_name || segment.map_name)) || "";
}

function syncBagReplayMapToCurrentTime() {
  if (!bagReplayState.data) return;
  const mapName = String(bagReplayMapAt(bagReplayState.currentTime) || "");
  setBagReplayText(bagReplayMapFollow, mapName || "未记录 current_map");
  if (mapName === bagReplayState.mapName) return;
  const token = ++bagReplayState.loadToken;
  void loadBagReplayMap(mapName, token);
}

function bagReplayCameraAt(camera, time) {
  const rows = bagReplayTimeline("images");
  const segment = bagReplaySegmentAt(time);
  let low = 0;
  let high = rows.length - 1;
  let found = -1;
  while (low <= high) {
    const middle = Math.floor((low + high) / 2);
    if (Number(rows[middle].t) <= time) {
      found = middle;
      low = middle + 1;
    } else {
      high = middle - 1;
    }
  }
  for (let index = found; index >= 0; index -= 1) {
    const row = rows[index];
    if (row.camera !== camera) continue;
    // A snapshot remains the latest view after a map change. Only a different
    // robot's segment clears it until that robot has an image.
    if (!bagReplaySegmentsCompatible(row, segment, time, true)) continue;
    return row;
  }
  return null;
}

function updateBagReplayCamera(image, empty, meta, camera, time) {
  if (!image || !empty || !meta) return;
  const sample = bagReplayCameraAt(camera, time);
  const sampleKey = sample
    ? [sample.segment_index, sample.t, sample.topic].join(":")
    : "";
  if (image.dataset.sampleKey !== sampleKey) {
    image.dataset.sampleKey = sampleKey;
    if (sample && sample.data_url) {
      image.src = sample.data_url;
    } else {
      image.removeAttribute("src");
    }
  }
  image.hidden = !sample;
  empty.hidden = Boolean(sample);
  meta.textContent = sample
    ? Number(sample.width) + "×" + Number(sample.height) + " · " +
      String(sample.encoding || "?") + " · " + formatBagReplayTime(sample.t)
    : "当前 bag 段无图像";
}

function bagReplayMapOrigin() {
  const meta = bagReplayState.mapMeta || {};
  const parsed = parseOrigin(meta.origin);
  const explicitYaw = Number(meta.origin_yaw);
  return {
    x: Number(parsed[0]) || 0,
    y: Number(parsed[1]) || 0,
    yaw: Number.isFinite(explicitYaw) ? explicitYaw : (Number(parsed[2]) || 0),
  };
}

function bagReplayWorldToPixel(point) {
  const pgm = bagReplayState.mapPgm;
  const meta = bagReplayState.mapMeta;
  if (!pgm || !meta || !point) return null;
  const resolution = Number(meta.resolution);
  if (!Number.isFinite(resolution) || resolution <= 0) return null;
  const origin = bagReplayMapOrigin();
  const dx = Number(point.x) - origin.x;
  const dy = Number(point.y) - origin.y;
  const cosine = Math.cos(origin.yaw);
  const sine = Math.sin(origin.yaw);
  return {
    x: (cosine * dx + sine * dy) / resolution,
    y: pgm.height - (-sine * dx + cosine * dy) / resolution,
  };
}

function bagReplayPixelToScreen(point) {
  return {
    x: bagReplayState.panX + point.x * bagReplayState.viewScale,
    y: bagReplayState.panY + point.y * bagReplayState.viewScale,
  };
}

function resizeBagReplayCanvas() {
  if (!bagReplayCanvas || !bagReplayCanvasWrap || !bagReplayCtx) return;
  const rect = bagReplayCanvasWrap.getBoundingClientRect();
  const width = Math.max(320, Math.floor(rect.width));
  const height = Math.max(260, Math.floor(rect.height));
  const dpr = window.devicePixelRatio || 1;
  const pixelWidth = Math.floor(width * dpr);
  const pixelHeight = Math.floor(height * dpr);
  if (
    bagReplayCanvas.width === pixelWidth &&
    bagReplayCanvas.height === pixelHeight &&
    bagReplayCanvas.style.width === width + "px" &&
    bagReplayCanvas.style.height === height + "px"
  ) return;
  bagReplayCanvas.width = pixelWidth;
  bagReplayCanvas.height = pixelHeight;
  bagReplayCanvas.style.width = width + "px";
  bagReplayCanvas.style.height = height + "px";
  bagReplayCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
}

function resetBagReplayView() {
  if (!bagReplayCanvas || !bagReplayState.mapPgm) return;
  const width = bagReplayCanvas.clientWidth || 900;
  const height = bagReplayCanvas.clientHeight || 560;
  const pgm = bagReplayState.mapPgm;
  // Recorded poses can belong to another floor or a temporary localization
  // frame. Fit the loaded map rather than expanding it around those poses.
  const spanX = Math.max(1, pgm.width);
  const spanY = Math.max(1, pgm.height);
  bagReplayState.viewScale = Math.min(width / spanX, height / spanY) * 0.92;
  bagReplayState.panX = (width - spanX * bagReplayState.viewScale) / 2;
  bagReplayState.panY = (height - spanY * bagReplayState.viewScale) / 2;
}

function drawBagReplayGrid(width, height) {
  const ctx2 = bagReplayCtx;
  const pgm = bagReplayState.mapPgm;
  const resolution = Number(bagReplayState.mapMeta && bagReplayState.mapMeta.resolution);
  if (!ctx2 || !pgm || !Number.isFinite(resolution) || resolution <= 0) return;
  const step = 0.5 / resolution;
  ctx2.save();
  ctx2.strokeStyle = "rgba(56, 189, 248, 0.13)";
  ctx2.lineWidth = 1;
  for (let x = 0; x <= pgm.width; x += step) {
    const screen = bagReplayPixelToScreen({ x: x, y: 0 });
    if (screen.x < 0 || screen.x > width) continue;
    ctx2.beginPath();
    ctx2.moveTo(screen.x, Math.max(0, bagReplayState.panY));
    ctx2.lineTo(screen.x, Math.min(height, bagReplayState.panY + pgm.height * bagReplayState.viewScale));
    ctx2.stroke();
  }
  for (let y = 0; y <= pgm.height; y += step) {
    const screen = bagReplayPixelToScreen({ x: 0, y: y });
    if (screen.y < 0 || screen.y > height) continue;
    ctx2.beginPath();
    ctx2.moveTo(Math.max(0, bagReplayState.panX), screen.y);
    ctx2.lineTo(Math.min(width, bagReplayState.panX + pgm.width * bagReplayState.viewScale), screen.y);
    ctx2.stroke();
  }
  ctx2.restore();
}

function drawBagReplayPoints() {
  if (!bagReplayCtx || !bagReplayPointsToggle || !bagReplayPointsToggle.checked) return;
  bagReplayState.points.forEach((point) => {
    const pixel = bagReplayWorldToPixel(point);
    if (!pixel) return;
    const screen = bagReplayPixelToScreen(pixel);
    const color = point.type === "elevator" || point.type === "elevator_inside"
      ? "#a78bfa"
      : point.type === "elevator_waiting"
        ? "#f472b6"
        : point.type === "standby"
          ? "#22c55e"
          : point.type === "relocalization"
            ? "#38bdf8"
            : "#fb923c";
    bagReplayCtx.save();
    bagReplayCtx.fillStyle = color;
    bagReplayCtx.strokeStyle = "#020617";
    bagReplayCtx.lineWidth = 2;
    bagReplayCtx.beginPath();
    bagReplayCtx.arc(screen.x, screen.y, 5.5, 0, Math.PI * 2);
    bagReplayCtx.fill();
    bagReplayCtx.stroke();
    const label = String(window.OpenDeliveryI18n?.pointName(point) || point.name || point.id || "point");
    bagReplayCtx.font = '11px "Fira Code", monospace';
    const width = bagReplayCtx.measureText(label).width + 8;
    bagReplayCtx.fillStyle = "rgba(15, 23, 42, 0.9)";
    bagReplayCtx.fillRect(screen.x + 7, screen.y - 18, width, 16);
    bagReplayCtx.fillStyle = "#f8fafc";
    bagReplayCtx.fillText(label, screen.x + 11, screen.y - 6);
    bagReplayCtx.restore();
  });
}

function drawBagReplayPath(path) {
  if (!bagReplayCtx || !path || !Array.isArray(path.points) || path.points.length < 4) return;
  bagReplayCtx.save();
  bagReplayCtx.strokeStyle = "#38bdf8";
  bagReplayCtx.lineWidth = 2.5;
  bagReplayCtx.shadowColor = "rgba(56, 189, 248, 0.55)";
  bagReplayCtx.shadowBlur = 4;
  bagReplayCtx.beginPath();
  let started = false;
  for (let index = 0; index + 1 < path.points.length; index += 2) {
    const pixel = bagReplayWorldToPixel({ x: path.points[index], y: path.points[index + 1] });
    if (!pixel) continue;
    const screen = bagReplayPixelToScreen(pixel);
    if (!started) {
      bagReplayCtx.moveTo(screen.x, screen.y);
      started = true;
    } else {
      bagReplayCtx.lineTo(screen.x, screen.y);
    }
  }
  if (started) bagReplayCtx.stroke();
  bagReplayCtx.restore();
}

function bagReplayTrailIsContinuous(previous, pose) {
  if (!previous || previous.segment_index !== pose.segment_index ||
      previous.frame_id !== pose.frame_id) return false;
  const maxGapSeconds = 2;
  const maxSpeedMetersPerSecond = 3;
  const localizationToleranceMeters = 1;
  const elapsed = Number(pose.t) - Number(previous.t);
  const distance = Math.hypot(
    Number(pose.x) - Number(previous.x),
    Number(pose.y) - Number(previous.y)
  );
  // Check raw adjacent samples, before decimation: a floor switch can reset
  // localization between two of the points selected for drawing. Allow normal
  // motion up to 3 m/s with 1 m of localization tolerance, but break recording
  // gaps and coordinate resets instead of drawing a fictitious journey.
  return Number.isFinite(elapsed) && elapsed >= 0 && elapsed <= maxGapSeconds &&
    Number.isFinite(distance) &&
    distance <= localizationToleranceMeters + maxSpeedMetersPerSecond * elapsed;
}

function drawBagReplayTrail(time) {
  if (!bagReplayCtx) return;
  const poses = bagReplayTimeline("poses");
  if (poses.length < 2) return;
  const lastIndex = poses.findIndex((row) => Number(row.t) > time);
  const end = lastIndex < 0 ? poses.length : lastIndex;
  const stride = Math.max(1, Math.ceil(poses.length / 1500));
  const activeMap = String(bagReplayMapAt(time) || "");
  const activeSegment = bagReplaySegmentAt(time);
  const pgm = bagReplayState.mapPgm;
  bagReplayCtx.save();
  bagReplayCtx.strokeStyle = "rgba(34, 197, 94, 0.58)";
  bagReplayCtx.lineWidth = 1.6;
  bagReplayCtx.beginPath();
  let started = false;
  let previous = null;
  for (let index = 0; index < end; index += 1) {
    const pose = poses[index];
    const compatibleSegment = bagReplaySegmentsCompatible(pose, activeSegment, time);
    const poseMap = String(bagReplayMapAt(Number(pose.t)) || "");
    if (!compatibleSegment || (activeMap && poseMap && poseMap !== activeMap)) {
      started = false;
      previous = null;
      continue;
    }
    const pixel = bagReplayWorldToPixel(pose);
    if (!pixel || !Number.isFinite(pixel.x) || !Number.isFinite(pixel.y) ||
        (pgm && (pixel.x < 0 || pixel.y < 0 || pixel.x > pgm.width || pixel.y > pgm.height))) {
      started = false;
      previous = null;
      continue;
    }
    if (!bagReplayTrailIsContinuous(previous, pose)) started = false;
    previous = pose;
    if (started && index % stride !== 0 && index !== end - 1) continue;
    const screen = bagReplayPixelToScreen(pixel);
    if (!started) {
      bagReplayCtx.moveTo(screen.x, screen.y);
      started = true;
    } else {
      bagReplayCtx.lineTo(screen.x, screen.y);
    }
  }
  bagReplayCtx.stroke();
  bagReplayCtx.restore();
}

function drawBagReplayScan(scan) {
  if (!bagReplayCtx || !scan || !Array.isArray(scan.points)) return;
  const coordinates = String(scan.coordinates || "sensor_frame");
  const pose = coordinates === "map" ? null : bagReplayPoseAt(Number(scan.t));
  if (coordinates !== "map" && coordinates !== "robot_base") return;
  if (coordinates === "robot_base" && !pose) return;
  const cosine = Math.cos(Number(pose && pose.yaw) || 0);
  const sine = Math.sin(Number(pose && pose.yaw) || 0);
  bagReplayCtx.save();
  bagReplayCtx.fillStyle = "#ef4444";
  for (let index = 0; index + 1 < scan.points.length; index += 2) {
    const localX = Number(scan.points[index]);
    const localY = Number(scan.points[index + 1]);
    const point = coordinates === "map" ? { x: localX, y: localY } : {
      x: Number(pose.x) + cosine * localX - sine * localY,
      y: Number(pose.y) + sine * localX + cosine * localY,
    };
    const pixel = bagReplayWorldToPixel(point);
    if (!pixel) continue;
    const screen = bagReplayPixelToScreen(pixel);
    bagReplayCtx.fillRect(screen.x - 1.2, screen.y - 1.2, 2.4, 2.4);
  }
  bagReplayCtx.restore();
}

function drawBagReplayRobot(pose) {
  if (!bagReplayCtx || !pose) return;
  const pixel = bagReplayWorldToPixel(pose);
  if (!pixel) return;
  const screen = bagReplayPixelToScreen(pixel);
  bagReplayCtx.save();
  bagReplayCtx.translate(screen.x, screen.y);
  bagReplayCtx.rotate(-(Number(pose.yaw) || 0) + Math.PI / 2);
  if (robotIconLoaded) {
    bagReplayCtx.drawImage(robotIcon, -16, -16, 32, 32);
  } else {
    bagReplayCtx.fillStyle = "#22c55e";
    bagReplayCtx.strokeStyle = "#dcfce7";
    bagReplayCtx.lineWidth = 1.5;
    bagReplayCtx.beginPath();
    bagReplayCtx.moveTo(12, 0);
    bagReplayCtx.lineTo(-9, -7);
    bagReplayCtx.lineTo(-5, 0);
    bagReplayCtx.lineTo(-9, 7);
    bagReplayCtx.closePath();
    bagReplayCtx.fill();
    bagReplayCtx.stroke();
  }
  bagReplayCtx.restore();
}

function setBagReplayText(element, value) {
  if (element) element.textContent = value == null || value === "" ? "—" : String(value);
}

function updateBagReplayStatePanel() {
  const data = bagReplayState.data;
  if (!data) return;
  const time = bagReplayState.currentTime;
  const segment = bagReplaySegmentAt(time);
  const pose = bagReplayPoseAt(time);
  const status = latestBagReplaySample(bagReplayTimeline("statuses"), time);
  const task = latestBagReplaySample(bagReplayTimeline("tasks"), time);
  const twist = latestBagReplaySample(bagReplayTimeline("twists"), time);
  const linear = pose && Number.isFinite(Number(pose.linear_x))
    ? Number(pose.linear_x)
    : twist && Number(twist.linear_x);
  const angular = pose && Number.isFinite(Number(pose.angular_z))
    ? Number(pose.angular_z)
    : twist && Number(twist.angular_z);
  setBagReplayText(bagReplayStateTime, formatBagReplayTime(time));
  setBagReplayText(
    bagReplayRobot, (status && status.robot_name) || (segment && segment.robot_name) || data.robot_name);
  setBagReplayText(
    bagReplayCurrentBag,
    segment
      ? (Number(segment.index) + 1) + "/" +
        (Array.isArray(data.segments) ? data.segments.length : 1) +
        " · " + basenameOfLogPath(segment.bag)
      : null
  );
  setBagReplayText(
    bagReplayCurrentMap, bagReplayMapAt(time) || bagReplayState.mapName);
  setBagReplayText(
    bagReplayPose,
    pose
      ? "x " + Number(pose.x).toFixed(3) + " · y " + Number(pose.y).toFixed(3) +
        " · yaw " + Number(pose.yaw).toFixed(3)
      : "bag 未记录位姿"
  );
  setBagReplayText(
    bagReplayVelocity,
    Number.isFinite(linear) || Number.isFinite(angular)
      ? "v " + (Number.isFinite(linear) ? linear.toFixed(3) : "—") +
        " m/s · ω " + (Number.isFinite(angular) ? angular.toFixed(3) : "—") + " rad/s"
      : "bag 未记录速度"
  );
  setBagReplayText(bagReplayRobotStatus, status && status.robot_status);
  setBagReplayText(bagReplayTaskId, task && task.task_id);
  setBagReplayText(bagReplayTaskStatus, (task && task.task_status) || (status && status.task_status));
  const taskTotal = Number(task && task.total_count);
  const taskIndex = Number(task && task.current_index);
  const taskPercent = taskTotal > 0 && Number.isFinite(taskIndex)
    ? Math.max(0, Math.min(100, Math.round(taskIndex / taskTotal * 100))) + "%"
    : null;
  setBagReplayText(
    bagReplayTaskProgress,
    taskPercent || (status && Number(status.task_progress) >= 0
      ? Math.round(Number(status.task_progress) * 100) + "%"
      : "—")
  );
  setBagReplayText(bagReplayControlStatus, status && status.control_status);
  setBagReplayText(bagReplayLocalization, status && status.localization_method);
  setBagReplayText(bagReplayPosition, status && status.current_position);
}

function renderBagReplayFrame() {
  window.openDeliveryLogViewer?.sync(bagReplayState.currentTime);
  syncBagReplayMapToCurrentTime();
  if (!bagReplayCtx || !bagReplayCanvas) return;
  resizeBagReplayCanvas();
  const width = bagReplayCanvas.clientWidth || 900;
  const height = bagReplayCanvas.clientHeight || 560;
  bagReplayCtx.fillStyle = "#020617";
  bagReplayCtx.fillRect(0, 0, width, height);
  const pgm = bagReplayState.mapPgm;
  if (pgm && bagReplayState.mapBitmap) {
    bagReplayCtx.imageSmoothingEnabled = false;
    bagReplayCtx.drawImage(
      bagReplayState.mapBitmap,
      bagReplayState.panX,
      bagReplayState.panY,
      pgm.width * bagReplayState.viewScale,
      pgm.height * bagReplayState.viewScale
    );
    if (bagReplaySemanticToggle && bagReplaySemanticToggle.checked && bagReplayState.semanticBitmap) {
      bagReplayCtx.save();
      bagReplayCtx.globalAlpha = 0.42;
      bagReplayCtx.drawImage(
        bagReplayState.semanticBitmap,
        bagReplayState.panX,
        bagReplayState.panY,
        pgm.width * bagReplayState.viewScale,
        pgm.height * bagReplayState.viewScale
      );
      bagReplayCtx.restore();
    }
    drawBagReplayGrid(width, height);
    drawBagReplayPoints();
    if (bagReplayPathToggle && bagReplayPathToggle.checked) {
      drawBagReplayPath(bagReplayPathAt(bagReplayState.currentTime));
    }
    drawBagReplayTrail(bagReplayState.currentTime);
    if (bagReplayScanToggle && bagReplayScanToggle.checked) {
      drawBagReplayScan(latestBagReplaySample(bagReplayTimeline("scans"), bagReplayState.currentTime));
    }
    drawBagReplayRobot(bagReplayPoseAt(bagReplayState.currentTime));
  } else {
    bagReplayCtx.fillStyle = "#64748b";
    bagReplayCtx.font = '13px "Fira Code", monospace';
    bagReplayCtx.textAlign = "center";
    bagReplayCtx.fillText("没有可用的已保存地图；可在上方切换地图", width / 2, height / 2);
    bagReplayCtx.textAlign = "start";
  }
  if (bagReplayProgress) bagReplayProgress.value = String(bagReplayState.currentTime);
  updateBagReplayImageMarkerActive();
  setBagReplayText(bagReplayCurrentTime, formatBagReplayTime(bagReplayState.currentTime));
  updateBagReplayCamera(
    bagReplayFrontCamera,
    bagReplayFrontCameraEmpty,
    bagReplayFrontCameraMeta,
    "front",
    bagReplayState.currentTime
  );
  updateBagReplayCamera(
    bagReplayFrontDownCamera,
    bagReplayFrontDownCameraEmpty,
    bagReplayFrontDownCameraMeta,
    "front_down",
    bagReplayState.currentTime
  );
  updateBagReplayStatePanel();
}

function seekBagReplayProgress(value) {
  if (!bagReplayState.data) return;
  const duration = Math.max(0, Number(bagReplayState.data.duration) || 0);
  bagReplayState.currentTime = Math.max(0, Math.min(duration, Number(value) || 0));
  bagReplayState.lastAnimationTime = performance.now();
  renderBagReplayFrame();
  if (bagReplayState.playing && !bagReplayState.scrubbing &&
      bagReplayState.currentTime < duration && !bagReplayState.animationFrame) {
    bagReplayState.animationFrame = requestAnimationFrame(tickBagReplay);
  }
}

function beginBagReplayProgressScrub() {
  bagReplayState.scrubbing = true;
  if (bagReplayState.animationFrame) {
    cancelAnimationFrame(bagReplayState.animationFrame);
    bagReplayState.animationFrame = 0;
  }
}

function endBagReplayProgressScrub() {
  if (!bagReplayState.scrubbing) return;
  bagReplayState.scrubbing = false;
  bagReplayState.lastAnimationTime = performance.now();
  const duration = Number(bagReplayState.data && bagReplayState.data.duration) || 0;
  if (bagReplayState.playing && bagReplayState.currentTime < duration &&
      !bagReplayState.animationFrame) {
    bagReplayState.animationFrame = requestAnimationFrame(tickBagReplay);
  }
}

function setBagReplayPlaying(playing) {
  bagReplayState.playing = Boolean(playing && bagReplayState.data);
  bagReplayState.lastAnimationTime = performance.now();
  if (btnBagReplayToggle) {
    btnBagReplayToggle.textContent = bagReplayState.playing ? "❚❚ 暂停" : "▶ 播放";
  }
  if (!bagReplayState.playing && bagReplayState.animationFrame) {
    cancelAnimationFrame(bagReplayState.animationFrame);
    bagReplayState.animationFrame = 0;
  }
  if (bagReplayState.playing && !bagReplayState.scrubbing && !bagReplayState.animationFrame) {
    bagReplayState.animationFrame = requestAnimationFrame(tickBagReplay);
  }
}

function tickBagReplay(now) {
  bagReplayState.animationFrame = 0;
  if (!bagReplayState.playing || !bagReplayState.data || bagReplayState.scrubbing) return;
  const duration = Number(bagReplayState.data.duration) || 0;
  // A user can seek to the end while playback is on. Hold that position and
  // keep the play control unchanged until they seek back or press pause.
  if (bagReplayState.currentTime >= duration) return;
  const delta = Math.max(0, Math.min(0.25, (now - bagReplayState.lastAnimationTime) / 1000));
  bagReplayState.lastAnimationTime = now;
  bagReplayState.currentTime = Math.min(duration, bagReplayState.currentTime + delta * bagReplayState.speed);
  renderBagReplayFrame();
  if (bagReplayState.currentTime >= duration) {
    setBagReplayPlaying(false);
    return;
  }
  bagReplayState.animationFrame = requestAnimationFrame(tickBagReplay);
}

function formatBagReplaySkippedBag(item) {
  const path = String(item && item.bag || "");
  const name = basenameOfLogPath(path) || "未知 bag";
  const error = String(item && item.error || "读取失败");
  return name + "：" + error;
}

function renderBagReplaySkippedBags(skipped) {
  if (!bagReplaySkipped) return;
  bagReplaySkipped.replaceChildren();
  bagReplaySkipped.hidden = !skipped.length;
  if (!skipped.length) return;
  const heading = document.createElement("strong");
  heading.textContent = "跳过 " + skipped.length + " 个 bag";
  const list = document.createElement("ul");
  skipped.forEach((item) => {
    const row = document.createElement("li");
    row.textContent = formatBagReplaySkippedBag(item);
    list.appendChild(row);
  });
  bagReplaySkipped.append(heading, list);
}

function renderBagReplayMetadata() {
  const data = bagReplayState.data;
  if (!data) return;
  const timeline = data.timeline || {};
  const replayBagCount = Array.isArray(data.segments) ? data.segments.length : 1;
  const skipped = Array.isArray(data.skipped_bags) ? data.skipped_bags : [];
  renderBagReplaySkippedBags(skipped);
  const skippedText = skipped.length ? " · 跳过 " + skipped.length + " 个 bag" : "";
  const warning = Array.isArray(data.warnings) && data.warnings.length
    ? " · " + data.warnings.length + " 条解析提示"
    : "";
  setBagReplayText(
    bagReplaySummary,
    replayBagCount + " 个 bag · " +
      Number(data.message_count || 0).toLocaleString() + " 条消息 · " +
      Number(data.database_count || 0) + " 个 DB · 位姿 " + (timeline.poses || []).length +
      " · 激光 " + (timeline.scans || []).length +
      " · 图像 " + (timeline.images || []).length +
      " · 状态 " + (timeline.statuses || []).length +
      " · 任务 " + (timeline.tasks || []).length + skippedText + warning
  );
  if (bagReplayTopics) {
    bagReplayTopics.innerHTML = "";
    (Array.isArray(data.topics) ? data.topics : [])
      .filter((topic) => Number(topic.count) > 0)
      .slice(0, 18)
      .forEach((topic) => {
        const chip = document.createElement("span");
        chip.className = "bag-replay-topic";
        chip.title = String(topic.type || "");
        chip.textContent = String(topic.name || "?") + " · " + Number(topic.count);
        bagReplayTopics.appendChild(chip);
      });
  }
}

async function loadBagReplayMap(mapName, token) {
  bagReplayState.mapName = String(mapName || "");
  bagReplayState.mapPgm = null;
  bagReplayState.mapMeta = null;
  bagReplayState.mapBitmap = null;
  bagReplayState.semanticBitmap = null;
  bagReplayState.points = [];
  if (!bagReplayState.mapName) {
    if (bagReplayMapStatus) bagReplayMapStatus.textContent = "bag 未关联已保存地图";
    renderBagReplayFrame();
    return;
  }
  if (!bagReplayState.availableMaps.includes(bagReplayState.mapName)) {
    if (bagReplayMapStatus) {
      bagReplayMapStatus.textContent = "记录地图 " + bagReplayState.mapName + " 未保存，无法绘制";
    }
    if (bagReplayLoading) bagReplayLoading.hidden = true;
    renderBagReplayFrame();
    return;
  }
  if (bagReplayLoading) {
    bagReplayLoading.hidden = false;
    bagReplayLoading.textContent = "正在从磁盘加载地图 " + bagReplayState.mapName + "…";
  }
  try {
    const encoded = encodeURIComponent(bagReplayState.mapName);
    const results = await Promise.all([
      fetchJson(API_BASE_URL + "/api/maps/" + encoded, { cache: "no-store" }),
      fetchJson(API_BASE_URL + "/api/maps/" + encoded + "/assets", { cache: "no-store" }),
    ]);
    if (token !== bagReplayState.loadToken) return;
    const mapData = results[0];
    const assets = results[1] || {};
    const mapPgm = mapData.pgm;
    const mapMeta = parseYaml(mapData.yaml || "");
    const mapBitmap = buildMapBitmap(mapPgm);
    const semanticBitmap = await buildSemanticBitmapFromDataUrl(assets.semantic_png || "");
    if (token !== bagReplayState.loadToken) return;
    bagReplayState.mapPgm = mapPgm;
    bagReplayState.mapMeta = mapMeta;
    bagReplayState.mapBitmap = mapBitmap;
    bagReplayState.semanticBitmap = semanticBitmap;
    bagReplayState.points = Array.isArray(assets.points) ? assets.points : [];
    resizeBagReplayCanvas();
    resetBagReplayView();
    if (bagReplayMapStatus) {
      bagReplayMapStatus.textContent = bagReplayState.mapName + " · " +
        (bagReplayState.semanticBitmap ? "含语义层" : "无语义层") +
        " · " + bagReplayState.points.length + " 个点位";
    }
  } catch (error) {
    if (token !== bagReplayState.loadToken) return;
    if (bagReplayMapStatus) bagReplayMapStatus.textContent = "地图加载失败：" + (error.message || error);
  } finally {
    if (token === bagReplayState.loadToken && bagReplayLoading) bagReplayLoading.hidden = true;
    renderBagReplayFrame();
  }
}

function setBagReplayDialogOpen(open) {
  if (!bagReplayDialog || !bagReplayBackdrop) return;
  bagReplayDialog.hidden = !open;
  bagReplayBackdrop.hidden = !open;
  document.body.classList.toggle("bag-replay-open", open);
  if (!open) {
    bagReplayState.loadToken += 1;
    bagReplayState.scrubbing = false;
    setBagReplayPlaying(false);
  } else {
    requestAnimationFrame(() => {
      resizeBagReplayCanvas();
      renderBagReplayFrame();
      if (btnBagReplayClose) btnBagReplayClose.focus();
    });
  }
}

function formatBagReplaySelectionLabel(bags) {
  return bags.length === 1
    ? basenameOfLogPath(bags[0])
    : bags.length + " 个 bag · 按录制时间连续播放";
}

function formatBagReplaySuccessfulSubtitle(entries, bags) {
  const playedBags = Array.isArray(bags) ? bags.map(String) : [];
  const playedPaths = new Set(playedBags);
  const tags = Array.from(new Set(
    entries
      .filter((entry) => playedPaths.has(String(entry.bag)))
      .flatMap((entry) => Array.isArray(entry.tags) ? entry.tags.map(String) : [])
  ));
  return formatBagReplaySelectionLabel(playedBags) +
    (tags.length ? " · tag: " + tags.join(", ") : "");
}

async function openSelectedLogBagReplay() {
  const entries = selectedLogBagsForReplay();
  if (
    entries.length === 0 ||
    entries.length !== selectedLogBagIndices.size ||
    entries.length > MAX_LOG_BAG_REPLAY_SELECTION
  ) return;
  const token = ++bagReplayState.loadToken;
  bagReplayState.data = null;
  window.openDeliveryLogViewer?.reset();
  renderBagReplayImageMarkers();
  renderBagReplaySkippedBags([]);
  bagReplayState.currentTime = 0;
  bagReplayState.speed = Number(bagReplaySpeed && bagReplaySpeed.value) || 1;
  bagReplayState.availableMaps = [];
  bagReplayState.mapName = "";
  bagReplayState.mapPgm = null;
  bagReplayState.mapMeta = null;
  bagReplayState.mapBitmap = null;
  bagReplayState.semanticBitmap = null;
  bagReplayState.points = [];
  setBagReplayText(bagReplayCurrentBag, "—");
  setBagReplayPlaying(false);
  setBagReplayDialogOpen(true);
  const selectionLabel = formatBagReplaySelectionLabel(entries.map((entry) => entry.bag));
  if (bagReplaySubtitle) bagReplaySubtitle.textContent = selectionLabel;
  if (bagReplayLoading) {
    bagReplayLoading.hidden = false;
    bagReplayLoading.textContent =
      "正在只读解析 " + entries.length + " 个 bag（不会启动 ROS）…";
  }
  if (bagReplayMapStatus) bagReplayMapStatus.textContent = "等待 bag 元数据…";
  try {
    const response = await fetch(API_BASE_URL + "/api/log_bag/replay", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ bags: entries.map((entry) => entry.bag) }),
    });
    const data = await response.json();
    if (!response.ok) throw new Error(data.error || "bag 解析失败");
    if (token !== bagReplayState.loadToken) return;
    bagReplayState.data = data;
    window.openDeliveryLogViewer?.loadReplay(data, entries);
    renderBagReplayImageMarkers();
    const duration = Math.max(0, Number(data.duration) || 0);
    if (bagReplayProgress) {
      bagReplayProgress.max = String(duration);
      bagReplayProgress.value = "0";
    }
    setBagReplayText(bagReplayDuration, formatBagReplayTime(duration));
    setBagReplayPlaying(duration > 0);
    if (bagReplaySubtitle) {
      bagReplaySubtitle.textContent = formatBagReplaySuccessfulSubtitle(entries, data.bags);
    }
    renderBagReplayMetadata();
    bagReplayState.availableMaps = Array.isArray(data.available_maps)
      ? data.available_maps.map(String)
      : [];
    const selectedMap = bagReplayMapAt(0);
    setBagReplayText(bagReplayMapFollow, selectedMap || "未记录 current_map");
    await loadBagReplayMap(selectedMap, token);
    if (token !== bagReplayState.loadToken) return;
    if (bagReplayLoading) bagReplayLoading.hidden = true;
    renderBagReplayFrame();
  } catch (error) {
    if (token !== bagReplayState.loadToken) return;
    if (bagReplayLoading) {
      bagReplayLoading.hidden = false;
      bagReplayLoading.textContent = "回放加载失败：" + (error.message || error);
    }
    if (bagReplayMapStatus) bagReplayMapStatus.textContent = "回放不可用";
  }
}

function initBagReplayUi() {
  if (!bagReplayDialog || !bagReplayCanvas) return;
  if (btnPlayLogBag) btnPlayLogBag.addEventListener("click", openSelectedLogBagReplay);
  if (btnBagReplayClose) btnBagReplayClose.addEventListener("click", () => setBagReplayDialogOpen(false));
  if (bagReplayBackdrop) bagReplayBackdrop.addEventListener("click", () => setBagReplayDialogOpen(false));
  if (btnBagReplayToggle) {
    btnBagReplayToggle.addEventListener("click", () => {
      if (!bagReplayState.data) return;
      const duration = Number(bagReplayState.data.duration) || 0;
      if (!bagReplayState.playing && bagReplayState.currentTime >= duration) {
        bagReplayState.currentTime = 0;
      }
      setBagReplayPlaying(!bagReplayState.playing);
    });
  }
  if (bagReplayProgress) {
    bagReplayProgress.addEventListener("pointerdown", beginBagReplayProgressScrub);
    bagReplayProgress.addEventListener("input", () => seekBagReplayProgress(bagReplayProgress.value));
    bagReplayProgress.addEventListener("change", endBagReplayProgressScrub);
    bagReplayProgress.addEventListener("blur", endBagReplayProgressScrub);
    window.addEventListener("pointerup", endBagReplayProgressScrub);
    window.addEventListener("pointercancel", endBagReplayProgressScrub);
  }
  if (bagReplayImageMarkers) {
    bagReplayImageMarkers.addEventListener("click", (event) => {
      const button = event.target.closest("button[data-marker-index]");
      if (!button) return;
      const index = Number(button.dataset.markerIndex);
      focusBagReplayImageMarker(index, false);
      seekBagReplayImageMarker(index);
    });
    bagReplayImageMarkers.addEventListener("keydown", (event) => {
      const button = event.target.closest("button[data-marker-index]");
      if (!button) return;
      const current = Number(button.dataset.markerIndex);
      const last = bagReplayState.imageMarkerButtons.length - 1;
      let next = current;
      if (event.key === "ArrowRight") next = Math.min(last, current + 1);
      else if (event.key === "ArrowLeft") next = Math.max(0, current - 1);
      else if (event.key === "Home") next = 0;
      else if (event.key === "End") next = last;
      else return;
      event.preventDefault();
      focusBagReplayImageMarker(next, true);
    });
  }
  if (bagReplaySpeed) {
    bagReplaySpeed.addEventListener("change", () => {
      bagReplayState.speed = Number(bagReplaySpeed.value) || 1;
      bagReplayState.lastAnimationTime = performance.now();
    });
  }
  [bagReplaySemanticToggle, bagReplayPointsToggle, bagReplayScanToggle, bagReplayPathToggle]
    .filter(Boolean)
    .forEach((control) => control.addEventListener("change", renderBagReplayFrame));
  if (btnBagReplayResetView) {
    btnBagReplayResetView.addEventListener("click", () => {
      resetBagReplayView();
      renderBagReplayFrame();
    });
  }
  bagReplayCanvas.addEventListener("wheel", (event) => {
    if (!bagReplayState.mapPgm) return;
    event.preventDefault();
    const rect = bagReplayCanvas.getBoundingClientRect();
    const x = event.clientX - rect.left;
    const y = event.clientY - rect.top;
    const oldScale = bagReplayState.viewScale;
    const nextScale = Math.min(32, Math.max(0.03, oldScale * (event.deltaY < 0 ? 1.12 : 0.89)));
    const mapX = (x - bagReplayState.panX) / oldScale;
    const mapY = (y - bagReplayState.panY) / oldScale;
    bagReplayState.viewScale = nextScale;
    bagReplayState.panX = x - mapX * nextScale;
    bagReplayState.panY = y - mapY * nextScale;
    renderBagReplayFrame();
  }, { passive: false });
  bagReplayCanvas.addEventListener("mousedown", (event) => {
    bagReplayState.dragging = true;
    bagReplayState.dragStartX = event.clientX;
    bagReplayState.dragStartY = event.clientY;
    bagReplayState.dragPanX = bagReplayState.panX;
    bagReplayState.dragPanY = bagReplayState.panY;
    if (bagReplayCanvasWrap) bagReplayCanvasWrap.classList.add("is-dragging");
  });
  window.addEventListener("mousemove", (event) => {
    if (!bagReplayState.dragging) return;
    bagReplayState.panX = bagReplayState.dragPanX + event.clientX - bagReplayState.dragStartX;
    bagReplayState.panY = bagReplayState.dragPanY + event.clientY - bagReplayState.dragStartY;
    renderBagReplayFrame();
  });
  window.addEventListener("mouseup", () => {
    bagReplayState.dragging = false;
    if (bagReplayCanvasWrap) bagReplayCanvasWrap.classList.remove("is-dragging");
  });
  window.addEventListener("resize", () => {
    if (!bagReplayDialog.hidden) {
      layoutBagReplayImageMarkers();
      resizeBagReplayCanvas();
      renderBagReplayFrame();
    }
  });
  document.addEventListener("keydown", (event) => {
    if (event.key === "Escape" && !bagReplayDialog.hidden) setBagReplayDialogOpen(false);
  });
}
function initLogs() {
  if (logBagRobotSelect) {
    logBagRobotSelect.addEventListener("change", refreshLogBags);
  }
  if (btnRefreshLogBags) {
    btnRefreshLogBags.addEventListener("click", refreshLogBags);
  }
  if (logBagSelectAll) {
    logBagSelectAll.addEventListener("change", () => toggleAllLogBags(logBagSelectAll.checked));
  }
  if (btnDownloadLogBag) {
    btnDownloadLogBag.addEventListener("click", downloadSelectedLogBagFiles);
  }
  if (btnDeleteLogBag) {
    btnDeleteLogBag.addEventListener("click", deleteSelectedLogBags);
  }
  initBagReplayUi();
  refreshLogBags();
}

function syncMapEditorControls() {
  if (!mapEditorLayer || !mapEditorTool) return;
  const layer = mapEditorLayer.value;
  const choices = layer === "points" ? [["add", "新增点位"], ["move", "移动点位"], ["delete", "删除点位"]] : [["paint", "画笔"], ["erase", "擦除"]];
  mapEditorTool.innerHTML = choices.map(([value, label]) => `<option value="${value}">${label}</option>`).join("");
  if (mapEditorBrush) mapEditorBrush.disabled = layer === "points";
  if (mapEditorRasterValue) mapEditorRasterValue.disabled = layer !== "raster";
  if (mapEditorSemanticLabel) mapEditorSemanticLabel.disabled = layer !== "semantic";
  renderScene();
}

async function initMonitor() {
  loadAndApplyMonitorCheckboxPrefs();
  syncMapEditorControls();
  if (mapEditorLayer) mapEditorLayer.addEventListener("change", syncMapEditorControls);
  if (mapEditorSemanticLabel) mapEditorSemanticLabel.addEventListener("change", updateSemanticLabelPreview);

  bindMapInteractions();

  if (btnResetView) {
    btnResetView.addEventListener("click", () => {
      resetViewToFit();
      renderScene();
      refreshMetaPanel();
      appendLog("地图视图已重置");
    });
  }

  if (btnMapEditorOpen) {
    btnMapEditorOpen.addEventListener("click", () => {
      if (!window.StandaloneMapEditor) {
        if (mapStatus) mapStatus.textContent = "地图编辑器加载失败，请刷新页面后重试";
        return;
      }
      window.StandaloneMapEditor.open(activeFloor);
    });
  }
  if (btnMapEditorClose) {
    btnMapEditorClose.addEventListener("click", () => {
      setMapEditorDialogOpen(false);
      if (mapEditorDirty && mapEditorMessage) mapEditorMessage.textContent = "修改仍保留，重新打开后可继续或保存";
    });
  }
  if (btnMapEditorUndo) btnMapEditorUndo.addEventListener("click", undoMapEditorChange);
  if (btnMapEditorCancel) btnMapEditorCancel.addEventListener("click", discardMapEditorChanges);
  document.addEventListener("keydown", (ev) => {
    const target = ev.target;
    const isTyping = target && (target.tagName === "INPUT" || target.tagName === "TEXTAREA" || target.isContentEditable);
    if ((ev.ctrlKey || ev.metaKey) && !ev.shiftKey && String(ev.key).toLowerCase() === "z" && mapEditorDialog && !mapEditorDialog.hidden && !isTyping) {
      ev.preventDefault();
      undoMapEditorChange();
      return;
    }
    if (ev.key === "Escape" && mapEditorDialog && !mapEditorDialog.hidden) setMapEditorDialogOpen(false);
  });

  if (btnWaypointPick) {
    btnWaypointPick.addEventListener("click", () => {
      if (!activePgm || isMappingFloor(activeFloor)) { waypointMessage.textContent = "请先选择已保存地图"; return; }
      mapEditorResumeAfterPick = mapEditorActive;
      if (mapEditorActive) setMapEditorActive(false);
      relocPickAction = "waypoint";
      resetRelocPickState("单击地图设置点位位置，再单击设置朝向");
      relocPickToggle.checked = true;
      syncRelocPickCursorClass();
      waypointMessage.textContent = "请在地图上依次设置位置和朝向";
    });
  }
  function recordCurrentMapPoint() {
    const name = String(waypointName.value || "").trim();
    const xText = String(waypointX.value || "").trim();
    const yText = String(waypointY.value || "").trim();
    const x = Number(xText), y = Number(yText), yaw = Number(waypointYaw.value || 0);
    if (!name || !xText || !yText || !Number.isFinite(x) || !Number.isFinite(y)) throw new Error("请填写名称并在地图选点或填写 X/Y");
    pushMapEditorUndoSnapshot("points");
    mapPoints.push({ id: nextMapPointId(name), name, type: waypointType.value, x, y, yaw: Number.isFinite(yaw) ? yaw : 0 });
    markMapEditorDirty("points");
    renderMapWaypointList();
    renderScene();
    waypointName.value = "";
    waypointMessage.textContent = "点位已加入，点击保存地图修改后落盘";
  }
  if (btnWaypointSave) btnWaypointSave.addEventListener("click", () => {
    try { recordCurrentMapPoint(); } catch (err) { waypointMessage.textContent = err.message || err; }
  });
  if (mapWaypointList) mapWaypointList.addEventListener("click", (ev) => {
    const btn = ev.target.closest("button[data-delete-map-point]"); if (!btn) return;
    pushMapEditorUndoSnapshot("points");
    mapPoints = mapPoints.filter((point) => point.id !== btn.dataset.deleteMapPoint);
    markMapEditorDirty("points");
    renderMapWaypointList();
    renderScene();
    waypointMessage.textContent = "点位已移除，点击保存地图修改后落盘";
  });
  if (btnMapEditorToggle) btnMapEditorToggle.addEventListener("click", () => {
    if (!activePgm || isMappingFloor(activeFloor)) { mapEditorMessage.textContent = "请先选择已保存地图"; return; }
    setMapEditorActive(!mapEditorActive);
    mapEditorMessage.textContent = mapEditorActive ? "编辑已开启；Shift+拖拽仍可平移。" : (mapEditorDirty ? "编辑已暂停，有未保存修改" : "编辑已暂停");
  });
  if (btnMapEditorSave) btnMapEditorSave.addEventListener("click", async () => {
    btnMapEditorSave.disabled = true; mapEditorMessage.textContent = "保存中…";
    try { await saveActiveMapEditor(); mapEditorMessage.textContent = "地图修改已保存"; }
    catch (err) { mapEditorMessage.textContent = "保存失败：" + (err.message || err); }
    finally { syncMapEditorUi(); }
  });

  if (btnRelocFillPose) {
    btnRelocFillPose.addEventListener("click", () => {
      fillRelocPoseFromScreenRobot();
    });
  }

  syncRelocPickCursorClass();
  if (relocPickToggle) {
    relocPickToggle.addEventListener("change", () => {
      syncRelocPickCursorClass();
      if (relocPickToggle.checked) {
        relocPickAction = "relocalize";
        resetRelocPickState("单击地图定位置，再单击定朝向");
      } else {
        relocPickAction = "relocalize";
        resetRelocPickState("");
        if (mapEditorResumeAfterPick) {
          mapEditorResumeAfterPick = false;
          setMapEditorActive(true);
        }
      }
      saveMonitorCheckboxPrefs();
    });
  }
  if (btnRelocPickGoal) {
    btnRelocPickGoal.addEventListener("click", () => {
      const rid = relocRobotId && relocRobotId.value ? relocRobotId.value.trim() : "";
      if (!rid) {
        if (relocMessage) {
          relocMessage.textContent = "请先填写机器人 ID";
        }
        return;
      }
      if (!activePgm || !activeMeta || !relocPickToggle) {
        if (relocMessage) {
          relocMessage.textContent = "请先选择并加载地图";
        }
        return;
      }
      relocPickAction = "goto";
      resetRelocPickState("");
      relocPickToggle.checked = true;
      syncRelocPickCursorClass();
      if (relocMessage) {
        relocMessage.textContent = `为 ${rid} 选导航目标：单击地图定位置，再单击定朝向`;
      }
    });
  }
  if (btnRelocSkipHeading) {
    btnRelocSkipHeading.addEventListener("click", () => {
      if (relocPickStep !== 1) {
        return;
      }
      const yaw = parseFloat((relocYaw && relocYaw.value) || "0");
      finishRelocMapPick(Number.isFinite(yaw) ? yaw : 0);
    });
  }
  if (btnRelocClearPick) {
    btnRelocClearPick.addEventListener("click", () => {
      exitRelocPickModeAfterDone("已清除地图选点");
    });
  }

  const targetMapName = () => {
    const fv = floorSelect && floorSelect.value ? floorSelect.value.trim() : "";
    if (isMappingFloor(fv)) {
      return mapNameInput && mapNameInput.value ? mapNameInput.value.trim() : "";
    }
    if (fv) {
      return fv;
    }
    return mapNameInput && mapNameInput.value ? mapNameInput.value.trim() : "";
  };

  async function runRelocCommand(mode) {
    if (!relocMessage) {
      return;
    }
    const rid = relocRobotId && relocRobotId.value ? relocRobotId.value.trim() : "";
    if (!rid) {
      relocMessage.textContent = "请填写机器人 ID";
      return;
    }
    /** Aligns with ``LocalizeNavCommand.msg`` / POST ``type: localize_nav_command`` (task_manager → 切图/重定位). */
    const payload = {
      type: "localize_nav_command",
      robot_id: rid,
      map_name: targetMapName(),
      set_initial_pose: mode === "pose_only" || mode === "both",
      x: 0,
      y: 0,
      yaw: 0,
    };
    if (mode === "map_only" || mode === "both") {
      const mn = targetMapName();
      if (!mn) {
        relocMessage.textContent =
          isMappingFloor(floorSelect && floorSelect.value)
            ? "建图模式下请填写「保存为」地图名（切图经 task_manager 准备后经 robot_status 下发）"
            : "请填写「保存为」地图名或选择已保存楼层";
        return;
      }
      payload.map_name = mn;
    }
    if (mode === "pose_only" || mode === "both") {
      const x = parseFloat(relocX && relocX.value);
      const y = parseFloat(relocY && relocY.value);
      const yaw = parseFloat((relocYaw && relocYaw.value) || "0");
      if (Number.isNaN(x) || Number.isNaN(y)) {
        relocMessage.textContent = "请填写 x、y（米），可用「填入位姿」";
        return;
      }
      payload.x = x;
      payload.y = y;
      payload.yaw = Number.isNaN(yaw) ? 0 : yaw;
    }
    relocMessage.textContent = "发送中…";
    try {
      await postRobotCommand(payload);
      relocMessage.textContent = "已下发到 ROS";
      appendLog(`下发 localize_nav_command (${mode}) → ${rid}`);
    } catch (err) {
      relocMessage.textContent = err.message || String(err);
    }
  }

  async function recordRelocalizationPoint() {
    if (!relocMessage) return;
    const rid = relocRobotId && relocRobotId.value ? relocRobotId.value.trim() : "";
    if (!rid) {
      relocMessage.textContent = "请先选择在线机器人";
      return;
    }
    btnRelocRecord.disabled = true;
    relocMessage.textContent = "正在记录当前位姿和激光帧…";
    try {
      const out = await fetchJson(`${API_BASE_URL}/api/robot/relocalization/record`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ robot_id: rid }),
      });
      const point = out && out.point;
      if (point && out.map_name === activeFloor) {
        mapPoints = mapPoints.filter((row) => row.id !== point.id).concat([point]);
        savedMapPoints = savedMapPoints.filter((row) => row.id !== point.id).concat([point]);
        renderMapWaypointList();
        renderScene();
      }
      relocMessage.textContent = `已记录重定位点 ${point && (point.name || point.id) ? point.name || point.id : ""}`.trim();
      appendLog(`记录重定位点 → ${rid} / ${out.map_name || "当前地图"}`);
    } catch (err) {
      relocMessage.textContent = `记录失败：${err.message || String(err)}`;
    } finally {
      btnRelocRecord.disabled = false;
    }
  }

  if (btnRelocRecord) {
    btnRelocRecord.addEventListener("click", recordRelocalizationPoint);
  }

  if (btnRelocMapOnly) {
    btnRelocMapOnly.addEventListener("click", () => runRelocCommand("map_only"));
  }
  if (btnRelocPoseOnly) {
    btnRelocPoseOnly.addEventListener("click", () => runRelocCommand("pose_only"));
  }
  if (btnRelocBoth) {
    btnRelocBoth.addEventListener("click", () => runRelocCommand("both"));
  }

  if (typeof ResizeObserver !== "undefined" && mapWrapper) {
    const ro = new ResizeObserver(() => {
      scheduleResizeCanvasToDisplay();
    });
    ro.observe(mapWrapper);
  } else {
    window.addEventListener("resize", scheduleResizeCanvasToDisplay);
  }

  await fetchFloors();
  addFloorOptions();
  const preferredFloor = loadFloorPreference();
  const initialFloor = preferredFloor && floors.includes(preferredFloor) ? preferredFloor : floors[0];
  floorSelect.value = initialFloor;
  if (mapNameInput) {
    const sn = loadMapNamePreference();
    if (sn) {
      mapNameInput.value = sn;
    }
    mapNameInput.addEventListener("change", () => {
      saveMapNamePreference(mapNameInput.value.trim());
      updateRobotStatus();
      renderScene();
    });
    if (isMappingFloor(initialFloor)) {
      updateMappingToolbar();
    }
  }
  if (btnSaveMap) {
    btnSaveMap.addEventListener("click", async () => {
      const name = mapNameInput && mapNameInput.value ? mapNameInput.value.trim() : "";
      if (!name) {
        mapStatus.textContent = "保存失败: 请先填写地图名";
        return;
      }
      btnSaveMap.disabled = true;
      mapStatus.textContent = "正在调用 map_saver_cli 保存…";
      try {
        const mappingRid = isMappingFloor(activeFloor) ? robotIdFromMappingFloor(activeFloor) : "";
        const payload = await postSaveMap(name, mappingRid);
        saveMapNamePreference(name);
        const dirLine =
          payload && payload.map_dir ? ` → ${payload.map_dir}` : ` → map/${name}/`;
        mapStatus.textContent = `已保存${dirLine}`;
        appendLog(
          payload && payload.map_topic
            ? `地图已保存: ${name} · ${payload.map_topic}`
            : `地图已保存: ${name}`
        );
        await fetchFloors();
        addFloorOptions();
        if (floors.includes(name)) {
          floorSelect.value = name;
          await loadFloorMap(name);
          saveFloorPreference(name);
        }
      } catch (err) {
        mapStatus.textContent = `保存失败: ${err.message || err}`;
        appendLog(`保存地图失败: ${err.message || err}`);
      } finally {
        btnSaveMap.disabled = false;
      }
    });
  }
  resizeCanvasToDisplay();
  await loadFloorMap(initialFloor);
  saveFloorPreference(initialFloor);
  await fetchPoseOnce();
  startPoseStream();

  floorSelect.addEventListener("change", async (e) => {
    const floor = e.target.value;
    if (mapEditorDirty && !window.confirm("当前地图有未保存修改，确定切换地图吗？")) { e.target.value = activeFloor || ""; return; }
    await loadFloorMap(floor);
    if (floorSelect.value !== floor) return;
    saveFloorPreference(floor);
    appendLog(`切换楼层到 ${floor}`);
  });

  gridToggle.addEventListener("change", () => {
    saveMonitorCheckboxPrefs();
    renderScene();
  });

  if (scan2dToggle) {
    scan2dToggle.addEventListener("change", () => {
      if (!scan2dToggle.checked) {
        Object.keys(latestScanByRobot).forEach((k) => {
          delete latestScanByRobot[k];
        });
      }
      saveMonitorCheckboxPrefs();
      startSensorPolling();
      renderScene();
    });
  }
  if (plannedPathToggle) {
    plannedPathToggle.addEventListener("change", () => {
      if (!plannedPathToggle.checked) {
        Object.keys(latestPathByRobot).forEach((k) => {
          delete latestPathByRobot[k];
        });
      }
      saveMonitorCheckboxPrefs();
      startSensorPolling();
      renderScene();
    });
  }
  if (semanticMapToggle) semanticMapToggle.addEventListener("change", () => { saveMonitorCheckboxPrefs(); renderScene(); });
  if (customPointsToggle) customPointsToggle.addEventListener("change", () => { saveMonitorCheckboxPrefs(); renderScene(); });
  initMonitorTeleop();
  startSensorPolling();
}

let teleopHeldAction = "";
let teleopHeldRobotId = "";
let teleopRequestSeq = 0;
let teleopHeartbeatTimer = null;
let teleopPointerId = null;
const teleopSessionId = (window.crypto && crypto.randomUUID ? crypto.randomUUID() : `${Date.now()}_${Math.random()}`).replace(/[^A-Za-z0-9_-]/g, "_");
function teleopVector(action) {
  const lin = Math.min(1.2, Math.max(0.02, Number(teleopLinear && teleopLinear.value) || 0.2));
  const ang = Math.min(1.5, Math.max(0.05, Number(teleopAngular && teleopAngular.value) || 0.5));
  if (action === "forward") return [lin, 0];
  if (action === "backward") return [-lin, 0];
  if (action === "left") return [0, ang];
  if (action === "right") return [0, -ang];
  return [0, 0];
}
async function postTeleop(action, active, robotId = "") {
  const rid = robotId || (relocRobotId && relocRobotId.value);
  if (!rid) throw new Error("没有在线机器人可遥控");
  const [linear, angular] = teleopVector(action);
  const seq = ++teleopRequestSeq;
  const res = await fetch(`${API_BASE_URL}/api/robot/motion/teleop`, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ robot_id: rid, linear, angular, active, confirmed: true, session_id: teleopSessionId, sequence: seq }) });
  const data = await res.json().catch(() => ({}));
  if (!res.ok) throw new Error(data.error || `遥控失败 (${res.status})`);
  if (seq === teleopRequestSeq && teleopMessage) teleopMessage.textContent = active ? `${rid}：${action}` : `${rid}：已停车`;
}
function setTeleopHeld(action) {
  if (!action || action === "stop") { releaseTeleop(true); return; }
  const rid = relocRobotId && relocRobotId.value;
  if (!rid) { if (teleopMessage) teleopMessage.textContent = "没有在线机器人可遥控"; return; }
  if (teleopHeldAction === action && teleopHeldRobotId === rid) return;
  if (teleopHeldAction && teleopHeldRobotId && teleopHeldRobotId !== rid) releaseTeleop();
  teleopHeldAction = action;
  teleopHeldRobotId = rid;
  if (teleopHeartbeatTimer) clearInterval(teleopHeartbeatTimer);
  document.querySelectorAll("[data-teleop]").forEach((button) => button.classList.toggle("is-active", button.dataset.teleop === action));
  postTeleop(action, true, rid).catch((err) => { if (teleopMessage) teleopMessage.textContent = err.message || err; });
  teleopHeartbeatTimer = setInterval(() => { if (teleopHeldAction === action && teleopHeldRobotId === rid) postTeleop(action, true, rid).catch(() => {}); }, 250);
}
function releaseTeleop(force = false) {
  const old = teleopHeldAction; const oldRobotId = teleopHeldRobotId; const targetRobotId = oldRobotId || (force && relocRobotId ? relocRobotId.value : "");
  teleopHeldAction = ""; teleopHeldRobotId = "";
  if (teleopHeartbeatTimer) { clearInterval(teleopHeartbeatTimer); teleopHeartbeatTimer = null; }
  document.querySelectorAll("[data-teleop]").forEach((button) => button.classList.remove("is-active"));
  if ((old || force) && targetRobotId) postTeleop(old || "stop", false, targetRobotId).catch((err) => { if (teleopMessage) teleopMessage.textContent = err.message || err; });
}
function initMonitorTeleop() {
  document.querySelectorAll("button[data-teleop]").forEach((button) => {
    button.addEventListener("pointerdown", (ev) => {
      if ((ev.pointerType === "mouse" && ev.button !== 0) || ev.isPrimary === false) return;
      ev.preventDefault();
      teleopPointerId = ev.pointerId;
      button.setPointerCapture?.(ev.pointerId);
      setTeleopHeld(button.dataset.teleop);
    });
    const finishPointer = (ev) => {
      if (teleopPointerId == null || ev.pointerId !== teleopPointerId) return;
      teleopPointerId = null;
      releaseTeleop();
    };
    button.addEventListener("pointerup", finishPointer);
    button.addEventListener("pointercancel", finishPointer);
    button.addEventListener("contextmenu", (ev) => ev.preventDefault());
    button.addEventListener("dragstart", (ev) => ev.preventDefault());
  });
  window.addEventListener("pointerup", (ev) => {
    if (teleopPointerId == null || ev.pointerId !== teleopPointerId) return;
    teleopPointerId = null;
    releaseTeleop();
  }, true);
  window.addEventListener("pointercancel", (ev) => {
    if (teleopPointerId == null || ev.pointerId !== teleopPointerId) return;
    teleopPointerId = null;
    releaseTeleop();
  }, true);
  const keys = { KeyW: "forward", ArrowUp: "forward", KeyS: "backward", ArrowDown: "backward", KeyA: "left", ArrowLeft: "left", KeyD: "right", ArrowRight: "right" };
  window.addEventListener("keydown", (ev) => { if (document.activeElement && /INPUT|SELECT|TEXTAREA/.test(document.activeElement.tagName)) return; if (keys[ev.code]) { ev.preventDefault(); setTeleopHeld(keys[ev.code]); } });
  window.addEventListener("keyup", (ev) => { if (keys[ev.code] && teleopHeldAction === keys[ev.code]) releaseTeleop(); });
  window.addEventListener("blur", () => { teleopPointerId = null; releaseTeleop(); });
  document.addEventListener("visibilitychange", () => { if (document.hidden) { teleopPointerId = null; releaseTeleop(); } });
}

function initGazeboPage() {
  const modelNameEl = document.getElementById("gazebo-model-name");
  const gazeboX = document.getElementById("gazebo-x");
  const gazeboY = document.getElementById("gazebo-y");
  const gazeboYaw = document.getElementById("gazebo-yaw");
  const btnGazeboResetCamera = document.getElementById("btn-gazebo-reset-camera");
  const btnGazeboCamHome = document.getElementById("btn-gazebo-cam-home");
  const btnGazeboCamUp = document.getElementById("btn-gazebo-cam-up");
  const btnGazeboCamUpLeft = document.getElementById("btn-gazebo-cam-up-left");
  const btnGazeboCamUpRight = document.getElementById("btn-gazebo-cam-up-right");
  const btnGazeboCamDown = document.getElementById("btn-gazebo-cam-down");
  const btnGazeboCamDownLeft = document.getElementById("btn-gazebo-cam-down-left");
  const btnGazeboCamDownRight = document.getElementById("btn-gazebo-cam-down-right");
  const btnGazeboCamLeft = document.getElementById("btn-gazebo-cam-left");
  const btnGazeboCamRight = document.getElementById("btn-gazebo-cam-right");
  const btnGazeboCamZoomIn = document.getElementById("btn-gazebo-cam-zoom-in");
  const btnGazeboCamZoomOut = document.getElementById("btn-gazebo-cam-zoom-out");
  const btnGazeboZone1 = document.getElementById("btn-gazebo-zone-1");
  const btnGazeboZone2 = document.getElementById("btn-gazebo-zone-2");
  const btnGazeboZone3 = document.getElementById("btn-gazebo-zone-3");
  const btnGazeboZone4 = document.getElementById("btn-gazebo-zone-4");
  const topCameraCanvas = document.getElementById("gazebo-top-camera");
  const topCameraCtx = topCameraCanvas ? topCameraCanvas.getContext("2d") : null;
  const gazeboMessage = document.getElementById("gazebo-message");
  const btnGazeboTeleport = document.getElementById("btn-gazebo-set-model-state");
  const locationsPanel = document.getElementById("locations-quick-fill");
  const locationsBtnContainer = document.getElementById("locations-quick-fill-btns");

  async function loadLocations() {
    if (!locationsPanel || !locationsBtnContainer) return;
    try {
      const data = await fetchJson(`${API_BASE_URL}/api/locations`);
      const locs = (data && Array.isArray(data.locations)) ? data.locations : [];
      if (!locs.length) return;
      locationsBtnContainer.innerHTML = "";
      locs.forEach((loc) => {
        const btn = document.createElement("button");
        btn.type = "button";
        btn.className = "locations-quick-fill__btn";
        btn.textContent = String(loc.label || loc.id);
        btn.title = `X: ${loc.x}, Y: ${loc.y}, Yaw: ${loc.yaw}°`;
        btn.addEventListener("click", () => {
          if (gazeboX) gazeboX.value = String(loc.x);
          if (gazeboY) gazeboY.value = String(loc.y);
          if (gazeboYaw) gazeboYaw.value = String(loc.yaw);
          if (gazeboMessage) gazeboMessage.textContent = `已填入：${loc.label || loc.id}`;
        });
        locationsBtnContainer.appendChild(btn);
      });
      locationsPanel.style.display = "";
    } catch {
      /* locations.json unavailable — hide the panel silently */
    }
  }
  loadLocations();
  // World-frame position; orientation matches drawn_model.world topdown_camera
  // exactly: RPY=(0, 90deg, 90deg). Reuse it for home/reset/zone actions.
  const cameraDefaultOrientation = Object.freeze({
    qx: -0.5,
    qy: 0.5,
    qz: 0.5,
    qw: 0.5,
  });
  const cameraDefaultPose = Object.freeze({
    x: 0.0,
    y: 0.0,
    z: 32.0,
    hfov: 1.3962634,
    ...cameraDefaultOrientation,
  });
  const cameraModel = { ...cameraDefaultPose };
  const cameraFrame = {
    width: 0,
    height: 0,
  };
  const cameraModelName = "topdown_camera";
  const cameraDriveSpeedEl = document.getElementById("camera-drive-speed");
  const cameraDriveSpeedOutput = document.getElementById("camera-drive-speed-output");
  const cameraReadout = document.getElementById("gazebo-camera-readout");
  const camDriveKey = { up: false, down: false, left: false, right: false };
  let lastCameraDriveSendMs = 0;
  let lastCameraDriveTickMs = 0;
  let cameraDriveRequestInFlight = false;
  let pendingCameraDriveBody = null;
  let cameraPoseRevision = 0;
  let cameraPoseLoadSeq = 0;
  let cameraDriveTimer = null;
  let cameraDriveStartedMs = 0;
  let topCameraPollTimer = null;
  let topCameraTelemetryTimer = null;
  let topCameraRefreshInFlight = false;
  let lastRenderedTopCameraFrameSeq = -1;
  let camZoomDir = 0;
  const TOP_CAMERA_VIEW_SCALE_MAX = 8;
  let topCameraViewScale = 1;
  let topCameraViewCenterX = 0.5;
  let topCameraViewCenterY = 0.5;
  let latestTopCameraBitmap = null;
  const cameraPointers = new Map();
  let cameraDrag = null;
  let cameraPinch = null;
  /** @type {Record<string, unknown> | null} */
  let lastTopCameraStatusSnap = null;

  const gazeboCameraWrap = document.getElementById("gazebo-camera-wrap");
  const elTopCamMain = document.getElementById("gazebo-top-camera-line-main");
  const elTopCamStamp = document.getElementById("gazebo-top-camera-line-stamp");
  const elTopCamHint = document.getElementById("gazebo-top-camera-line-hint");

  const CAMERA_Z_MIN = 6.0;
  const CAMERA_Z_MAX = 80.0;
  const CAMERA_FRAME_SIZE = 20.0;
  const CAMERA_ZONE_CENTERS = {
    1: { x: -10.0, y: 10.0 },
    2: { x: 10.0, y: 10.0 },
    3: { x: -10.0, y: -10.0 },
    4: { x: 10.0, y: -10.0 },
  };

  function gazeboViewActive() {
    return !!(views.gazebo && views.gazebo.classList.contains("active"));
  }

  function updateCameraControlReadout() {
    if (cameraReadout) {
      cameraReadout.textContent =
        `相机 X ${cameraModel.x.toFixed(2)} · Y ${cameraModel.y.toFixed(2)} · ` +
        `高度 ${cameraModel.z.toFixed(2)} m · 图片 ${topCameraViewScale.toFixed(1)}×`;
    }
    if (cameraDriveSpeedOutput) {
      cameraDriveSpeedOutput.textContent = `${cameraDriveSpeedMps().toFixed(1)} m/s`;
    }
  }

  function cameraOrientationPayload() {
    return {
      x: cameraModel.qx,
      y: cameraModel.qy,
      z: cameraModel.qz,
      w: cameraModel.qw,
    };
  }

  function buildTopdownCameraSetStateBody() {
    return {
      model_name: cameraModelName,
      x: cameraModel.x,
      y: cameraModel.y,
      z: cameraModel.z,
      yaw: 0,
      reference_frame: "world",
      orientation: cameraOrientationPayload(),
    };
  }

  function fitCameraZForArea(areaWidth, areaHeight, padding = 1.1) {
    const w = Number(cameraFrame.width || 640);
    const h = Number(cameraFrame.height || 480);
    const hfov = Number(cameraModel.hfov || 0);
    if (!hfov || !w || !h) {
      return cameraDefaultPose.z;
    }
    const vfov = 2 * Math.atan(Math.tan(hfov / 2) * (h / w));
    const zx = areaWidth / (2 * Math.tan(hfov / 2));
    const zy = areaHeight / (2 * Math.tan(vfov / 2));
    return Math.min(CAMERA_Z_MAX, Math.max(CAMERA_Z_MIN, Math.max(zx, zy) * padding));
  }

  function setTopCameraPose(pose, message, useQuiet = false) {
    cameraPoseRevision += 1;
    cameraModel.x = Number.isFinite(pose.x) ? pose.x : cameraModel.x;
    cameraModel.y = Number.isFinite(pose.y) ? pose.y : cameraModel.y;
    cameraModel.z = Math.min(
      CAMERA_Z_MAX,
      Math.max(CAMERA_Z_MIN, Number.isFinite(pose.z) ? pose.z : cameraModel.z)
    );
    cameraModel.qx = Number.isFinite(pose.qx) ? pose.qx : cameraModel.qx;
    cameraModel.qy = Number.isFinite(pose.qy) ? pose.qy : cameraModel.qy;
    cameraModel.qz = Number.isFinite(pose.qz) ? pose.qz : cameraModel.qz;
    cameraModel.qw = Number.isFinite(pose.qw) ? pose.qw : cameraModel.qw;
    updateCameraControlReadout();
    if (useQuiet) {
      postTopdownCameraPoseQuiet();
      if (gazeboMessage && message) {
        gazeboMessage.textContent = message;
      }
      return Promise.resolve();
    }
    return postGazeboSetModelState(buildTopdownCameraSetStateBody()).then(() => {
      if (gazeboMessage && message) {
        gazeboMessage.textContent = message;
      }
    });
  }

  function zoomTopCameraToZone(zoneId, useQuiet = false) {
    const zone = CAMERA_ZONE_CENTERS[String(zoneId)];
    if (!zone) {
      return Promise.resolve();
    }
    return setTopCameraPose(
      {
        x: zone.x,
        y: zone.y,
        z: fitCameraZForArea(CAMERA_FRAME_SIZE, CAMERA_FRAME_SIZE),
      },
      `已聚焦区域 ${zoneId}`,
      useQuiet
    );
  }

  function cameraDriveSpeedMps() {
    const v = cameraDriveSpeedEl && Number(cameraDriveSpeedEl.value);
    return Number.isFinite(v) && v > 0 ? v : 4;
  }

  if (cameraDriveSpeedEl) {
    cameraDriveSpeedEl.addEventListener("input", updateCameraControlReadout);
  }

  function cameraDriveActive() {
    return !!(
      camDriveKey.up ||
      camDriveKey.down ||
      camDriveKey.left ||
      camDriveKey.right ||
      camZoomDir
    );
  }

  function syncCameraDriveStartedAt(wasActive) {
    const active = cameraDriveActive();
    if (active && !wasActive) {
      cameraDriveStartedMs = performance.now();
    } else if (!active) {
      cameraDriveStartedMs = 0;
    }
  }

  function nudgeTopdownCamera(screenRight, screenUp) {
    const drive = cameraScreenDriveVector(screenRight, screenUp);
    const heightScale = Math.min(2.5, Math.max(0.35, cameraModel.z / cameraDefaultPose.z));
    const distance = Math.max(0.18, cameraDriveSpeedMps() * heightScale * 0.12);
    cameraModel.x += drive.x * distance;
    cameraModel.y += drive.y * distance;
    cameraPoseRevision += 1;
    updateCameraControlReadout();
    postTopdownCameraPoseQuiet(true);
  }

  function nudgeTopdownCameraZoom(direction) {
    const factor = direction < 0 ? 0.88 : 1 / 0.88;
    cameraModel.z = Math.min(CAMERA_Z_MAX, Math.max(CAMERA_Z_MIN, cameraModel.z * factor));
    cameraPoseRevision += 1;
    updateCameraControlReadout();
    postTopdownCameraPoseQuiet(true);
  }

  const CAMERA_DRIVE_SEND_INTERVAL_MS = 66;

  function postTopdownCameraPoseQuiet(force = false) {
    pendingCameraDriveBody = buildTopdownCameraSetStateBody();
    if (cameraDriveRequestInFlight) {
      return;
    }

    const now = performance.now();
    if (!force && now - lastCameraDriveSendMs < CAMERA_DRIVE_SEND_INTERVAL_MS) {
      return;
    }

    const body = pendingCameraDriveBody;
    pendingCameraDriveBody = null;
    lastCameraDriveSendMs = now;
    cameraDriveRequestInFlight = true;
    fetch(`${API_BASE_URL}/api/gazebo/set_model_state`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    })
      .catch(() => {})
      .finally(() => {
        cameraDriveRequestInFlight = false;
        if (pendingCameraDriveBody) {
          postTopdownCameraPoseQuiet(true);
        }
      });
  }

  function setCamDriveKey(code, down) {
    const wasActive = cameraDriveActive();
    if (code === "KeyW" || code === "ArrowUp") {
      if (down && !camDriveKey.up) cameraPoseRevision += 1;
      camDriveKey.up = down;
    } else if (code === "KeyS" || code === "ArrowDown") {
      if (down && !camDriveKey.down) cameraPoseRevision += 1;
      camDriveKey.down = down;
    } else if (code === "KeyA" || code === "ArrowLeft") {
      if (down && !camDriveKey.left) cameraPoseRevision += 1;
      camDriveKey.left = down;
    } else if (code === "KeyD" || code === "ArrowRight") {
      if (down && !camDriveKey.right) cameraPoseRevision += 1;
      camDriveKey.right = down;
    }
    syncCameraDriveStartedAt(wasActive);
  }

  function clearCamDriveKeys() {
    const wasActive =
      camDriveKey.up || camDriveKey.down || camDriveKey.left || camDriveKey.right || camZoomDir;
    camDriveKey.up = false;
    camDriveKey.down = false;
    camDriveKey.left = false;
    camDriveKey.right = false;
    camZoomDir = 0;
    cameraDriveStartedMs = 0;
    if (wasActive) {
      postTopdownCameraPoseQuiet(true);
    }
    lastCameraDriveTickMs = 0;
  }

  function tickTopdownCameraDrive() {
    if (!gazeboViewActive()) {
      lastCameraDriveTickMs = 0;
      return;
    }
    const now = performance.now();
    const elapsedMs = lastCameraDriveTickMs ? now - lastCameraDriveTickMs : 1000 / 30;
    lastCameraDriveTickMs = now;
    const dt = Math.min(0.1, Math.max(0.001, elapsedMs / 1000));
    let screenRight = 0;
    let screenUp = 0;
    if (camDriveKey.up) {
      screenUp += 1;
    }
    if (camDriveKey.down) {
      screenUp -= 1;
    }
    if (camDriveKey.left) {
      screenRight -= 1;
    }
    if (camDriveKey.right) {
      screenRight += 1;
    }
    if (screenRight === 0 && screenUp === 0) {
      if (camZoomDir === 0) {
        return;
      }
    }
    const drive = cameraScreenDriveVector(screenRight, screenUp);
    const heldSec = cameraDriveStartedMs
      ? Math.max(0, (now - cameraDriveStartedMs) / 1000)
      : 0;
    const acceleration = 0.7 + Math.min(1.5, heldSec * 1.2);
    const heightScale = Math.min(2.5, Math.max(0.35, cameraModel.z / cameraDefaultPose.z));
    const sp = cameraDriveSpeedMps() * heightScale * acceleration;
    cameraModel.x += drive.x * sp * dt;
    cameraModel.y += drive.y * sp * dt;
    if (camZoomDir !== 0) {
      const zoomSpeed = Math.max(6.0, cameraModel.z * 1.15);
      cameraModel.z = Math.min(
        CAMERA_Z_MAX,
        Math.max(CAMERA_Z_MIN, cameraModel.z + camZoomDir * zoomSpeed * dt)
      );
    }
    updateCameraControlReadout();
    postTopdownCameraPoseQuiet();
  }

  window.addEventListener("keydown", (ev) => {
    if (!gazeboViewActive()) {
      return;
    }
    const t = ev.target;
    if (
      t &&
      (t.tagName === "INPUT" ||
        t.tagName === "TEXTAREA" ||
        t.tagName === "SELECT" ||
        t.isContentEditable)
    ) {
      return;
    }
    if (
      !["KeyW", "KeyA", "KeyS", "KeyD", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"].includes(
        ev.code
      )
    ) {
      return;
    }
    ev.preventDefault();
    if (!ev.repeat) {
      if (ev.code === "KeyW" || ev.code === "ArrowUp") nudgeTopdownCamera(0, 1);
      if (ev.code === "KeyS" || ev.code === "ArrowDown") nudgeTopdownCamera(0, -1);
      if (ev.code === "KeyA" || ev.code === "ArrowLeft") nudgeTopdownCamera(-1, 0);
      if (ev.code === "KeyD" || ev.code === "ArrowRight") nudgeTopdownCamera(1, 0);
    }
    setCamDriveKey(ev.code, true);
  });
  window.addEventListener("keyup", (ev) => {
    if (
      !["KeyW", "KeyA", "KeyS", "KeyD", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"].includes(
        ev.code
      )
    ) {
      return;
    }
    postTopdownCameraPoseQuiet(true);
    setCamDriveKey(ev.code, false);
  });
  window.addEventListener("blur", () => {
    clearCamDriveKeys();
  });
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) {
      clearCamDriveKeys();
    }
  });

  async function fillTopdownCameraPoseFromGazebo() {
    if (!gazeboMessage) {
      return;
    }
    const loadSeq = ++cameraPoseLoadSeq;
    const revisionAtStart = cameraPoseRevision;
    gazeboMessage.textContent = "读取 topdown_camera 位姿中…";
    try {
      const data = await fetchJson(`${API_BASE_URL}/api/gazebo/topdown/state`);
      const models = Array.isArray(data && data.models) ? data.models : [];
      const cam = models.find((m) => m && m.name === cameraModelName);
      if (!cam || !cam.pose) {
        gazeboMessage.textContent = "未找到 topdown_camera 模型，请确认 world 中模型名";
        return;
      }
      // A state read can finish after the user starts driving the camera.
      // Never let that older snapshot jump the local pose back underneath them.
      if (loadSeq !== cameraPoseLoadSeq || revisionAtStart !== cameraPoseRevision) {
        return;
      }
      const px = Number(cam.pose.x);
      const py = Number(cam.pose.y);
      const pz = Number(cam.pose.z);
      const pq = cam.pose;
      if (
        pq.qx != null &&
        pq.qy != null &&
        pq.qz != null &&
        pq.qw != null &&
        [pq.qx, pq.qy, pq.qz, pq.qw].every((v) => Number.isFinite(Number(v)))
      ) {
        cameraModel.qx = Number(pq.qx);
        cameraModel.qy = Number(pq.qy);
        cameraModel.qz = Number(pq.qz);
        cameraModel.qw = Number(pq.qw);
      }
      if (!Number.isNaN(px)) cameraModel.x = px;
      if (!Number.isNaN(py)) cameraModel.y = py;
      if (!Number.isNaN(pz)) cameraModel.z = pz;
      updateCameraControlReadout();
      gazeboMessage.textContent = `已读取 topdown_camera: (${cameraModel.x.toFixed(2)}, ${cameraModel.y.toFixed(2)}, ${cameraModel.z.toFixed(2)})`;
    } catch (err) {
      gazeboMessage.textContent = err.message || String(err);
    }
  }

  function fitTopCameraCanvas() {
    if (!topCameraCanvas || !topCameraCtx) {
      return;
    }
    const rect = topCameraCanvas.getBoundingClientRect();
    const vw = Math.max(280, Math.floor(rect.width));
    const vh = Math.max(180, Math.floor(rect.height));
    const dpr = window.devicePixelRatio || 1;
    topCameraCanvas.width = Math.floor(vw * dpr);
    topCameraCanvas.height = Math.floor(vh * dpr);
    topCameraCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
    topCameraCtx.fillStyle = "#ffffff";
    topCameraCtx.fillRect(0, 0, vw, vh);
    renderTopCameraLocalView();
  }

  function applyGazeboCameraWrapTier(tier) {
    if (!gazeboCameraWrap) {
      return;
    }
    gazeboCameraWrap.classList.remove(
      "gazebo-camera-wrap--fresh",
      "gazebo-camera-wrap--aging",
      "gazebo-camera-wrap--stale",
      "gazebo-camera-wrap--offline"
    );
    if (tier < 0) {
      gazeboCameraWrap.classList.add("gazebo-camera-wrap--offline");
      return;
    }
    if (tier === 0) {
      gazeboCameraWrap.classList.add("gazebo-camera-wrap--fresh");
    } else if (tier === 1) {
      gazeboCameraWrap.classList.add("gazebo-camera-wrap--aging");
    } else {
      gazeboCameraWrap.classList.add("gazebo-camera-wrap--stale");
    }
  }

  function paintTopCameraOverlay(ageSec, tier, st) {
    if (!elTopCamMain || !elTopCamStamp || !elTopCamHint) {
      return;
    }
    if (!st || st.available === false) {
      elTopCamMain.className =
        "gazebo-top-camera-overlay__main gazebo-top-camera-overlay__main--stale";
      elTopCamMain.textContent = "未连接 · 无 topdown 图像";
      elTopCamStamp.textContent = "桥未缓存帧（检查 Gazebo、ros_tf_bridge 与图像 topic）";
      elTopCamHint.textContent = "";
      return;
    }
    const tierCls = tier === 0 ? "fresh" : tier === 1 ? "aging" : "stale";
    elTopCamMain.className = `gazebo-top-camera-overlay__main gazebo-top-camera-overlay__main--${tierCls}`;
    let ageLabel =
      ageSec < 120
        ? `${ageSec.toFixed(1)}s`
        : `${Math.floor(ageSec / 60)}m${Math.floor(ageSec % 60)}s`;
    let head = `距上次收到帧: ${ageLabel}`;
    if (tier === 2) {
      head += " · 历史画面 / 可能已离线 (≥30s)";
    } else if (tier === 1) {
      head += " · 帧偏旧 (≥10s)";
    } else {
      head += " · 新鲜 (<10s)";
    }
    elTopCamMain.textContent = head;
    const sec = st.stamp_sec != null ? Number(st.stamp_sec) : null;
    const nsec = st.stamp_nanosec != null ? Number(st.stamp_nanosec) : null;
    const wh =
      st.width && st.height
        ? `${Number(st.width)}×${Number(st.height)}`
        : cameraFrame.width && cameraFrame.height
          ? `${cameraFrame.width}×${cameraFrame.height}`
          : "—";
    const fid = st.frame_id ? String(st.frame_id) : "";
    if (sec != null && Number.isFinite(sec) && nsec != null && Number.isFinite(nsec)) {
      const nsPad = String(Math.max(0, Math.floor(nsec))).padStart(9, "0");
      elTopCamStamp.textContent = `ROS 时间戳: ${sec}.${nsPad} · ${wh}${fid ? ` · ${fid}` : ""}`;
    } else {
      elTopCamStamp.textContent = `分辨率: ${wh}${fid ? ` · ${fid}` : ""}`;
    }
    if (tier === 2) {
      elTopCamHint.textContent = "超过 30s 未更新：仍显示最后一帧，取点可能不准；恢复 topic 后将自动回到高频刷新。";
    } else if (tier === 1) {
      elTopCamHint.textContent = "超过 10s 未更新：请确认仿真与相机插件仍在发布。";
    } else {
      elTopCamHint.textContent = "";
    }
  }

  function tickTopCameraOverlayClock() {
    if (!gazeboViewActive()) {
      return;
    }
    if (!lastTopCameraStatusSnap || lastTopCameraStatusSnap.available === false) {
      return;
    }
    const recv = Number(lastTopCameraStatusSnap.received_at || 0);
    if (!recv) {
      return;
    }
    const age = Math.max(0, Date.now() / 1000 - recv);
    let tier = 0;
    if (age >= 30) {
      tier = 2;
    } else if (age >= 10) {
      tier = 1;
    }
    paintTopCameraOverlay(age, tier, lastTopCameraStatusSnap);
    applyGazeboCameraWrapTier(tier);
  }

  function updateTopCameraOverlayFromStatus(st) {
    lastTopCameraStatusSnap = st && typeof st === "object" ? { ...st } : null;
    if (!lastTopCameraStatusSnap || lastTopCameraStatusSnap.available === false) {
      paintTopCameraOverlay(0, -1, lastTopCameraStatusSnap);
      return;
    }
    const age = Number(lastTopCameraStatusSnap.age_received_sec ?? 0);
    const tier = Number(lastTopCameraStatusSnap.stale_tier ?? 0);
    paintTopCameraOverlay(Number.isFinite(age) ? age : 0, tier, lastTopCameraStatusSnap);
  }

  function clearTopCameraNoSignal() {
    lastTopCameraStatusSnap = { available: false };
    if (!topCameraCanvas || !topCameraCtx) {
      return;
    }
    latestTopCameraBitmap?.close?.();
    latestTopCameraBitmap = null;
    fitTopCameraCanvas();
    const vw = topCameraCanvas.clientWidth || 320;
    const vh = topCameraCanvas.clientHeight || 240;
    topCameraCtx.fillStyle = "#0f172a";
    topCameraCtx.fillRect(0, 0, vw, vh);
    topCameraCtx.fillStyle = "#94a3b8";
    topCameraCtx.font = "13px sans-serif";
    topCameraCtx.fillText("无图像（桥未收到 topdown 相机 topic）", 14, 28);
    cameraFrame.width = 0;
    cameraFrame.height = 0;
    lastRenderedTopCameraFrameSeq = -1;
    updateTopCameraOverlayFromStatus({ available: false });
  }

  function rotateVectorByQuaternion(vec, quat) {
    const x = Number(quat.x || 0);
    const y = Number(quat.y || 0);
    const z = Number(quat.z || 0);
    const w = Number(quat.w || 1);
    const xx = x * x;
    const yy = y * y;
    const zz = z * z;
    const xy = x * y;
    const xz = x * z;
    const yz = y * z;
    const wx = w * x;
    const wy = w * y;
    const wz = w * z;
    return {
      x:
        (1 - 2 * (yy + zz)) * vec.x +
        2 * (xy - wz) * vec.y +
        2 * (xz + wy) * vec.z,
      y:
        2 * (xy + wz) * vec.x +
        (1 - 2 * (xx + zz)) * vec.y +
        2 * (yz - wx) * vec.z,
      z:
        2 * (xz - wy) * vec.x +
        2 * (yz + wx) * vec.y +
        (1 - 2 * (xx + yy)) * vec.z,
    };
  }

  function cameraScreenDriveVector(screenRight, screenUp) {
    const orientation = cameraOrientationPayload();
    // Gazebo camera image-right is local -Y; image-up is local +Z.
    // Project those axes onto the world ground plane so the controls continue
    // to follow the rendered image even if the camera heading changes.
    const rightWorld = rotateVectorByQuaternion({ x: 0, y: -1, z: 0 }, orientation);
    const upWorld = rotateVectorByQuaternion({ x: 0, y: 0, z: 1 }, orientation);
    let x = rightWorld.x * screenRight + upWorld.x * screenUp;
    let y = rightWorld.y * screenRight + upWorld.y * screenUp;
    const magnitude = Math.hypot(x, y);
    if (magnitude > 1e-9) {
      x /= magnitude;
      y /= magnitude;
    } else {
      x = 0;
      y = 0;
    }
    return { x, y };
  }

  function cameraPixelToWorld(px, py) {
    const width = cameraFrame.width;
    const height = cameraFrame.height;
    if (!width || !height) {
      return null;
    }
    const hfov = Number(cameraModel.hfov || 0);
    const camZ = Number(cameraModel.z || 0);
    if (!hfov || !camZ) {
      return null;
    }
    const fx = width / (2 * Math.tan(hfov / 2));
    const vfov = 2 * Math.atan(Math.tan(hfov / 2) * (height / width));
    const fy = height / (2 * Math.tan(vfov / 2));
    const cx = width / 2;
    const cy = height / 2;
    // Gazebo camera optical axis is +X in camera frame.
    // For the rendered image, screen-right maps to -Y and screen-down maps to -Z.
    const rayCamera = {
      x: 1,
      y: -(px - cx) / fx,
      z: -(py - cy) / fy,
    };
    const rayWorld = rotateVectorByQuaternion(rayCamera, cameraOrientationPayload());
    if (!Number.isFinite(rayWorld.z) || Math.abs(rayWorld.z) < 1e-6) {
      return null;
    }
    const t = -camZ / rayWorld.z;
    if (!Number.isFinite(t) || t <= 0) {
      return null;
    }
    return {
      x: cameraModel.x + rayWorld.x * t,
      y: cameraModel.y + rayWorld.y * t,
    };
  }

  function fillGazeboTargetFromWorld(world) {
    if (!gazeboX || !gazeboY || !gazeboMessage || !world) {
      return;
    }
    gazeboX.value = String(Number(world.x.toFixed(3)));
    gazeboY.value = String(Number(world.y.toFixed(3)));
    gazeboMessage.textContent =
      `已从画面取点: (${world.x.toFixed(2)}, ${world.y.toFixed(2)})，可调整 yaw 后移动模型`;
  }

  function normalizeDegrees360(value) {
    if (!Number.isFinite(value)) {
      return 0;
    }
    const wrapped = ((value % 360) + 360) % 360;
    return wrapped === 0 && value > 0 ? 360 : wrapped;
  }

  function correctTopCameraPickWorld(world) {
    if (!world) {
      return null;
    }
    return world;
  }

  function clampTopCameraLocalView() {
    topCameraViewScale = Math.min(
      TOP_CAMERA_VIEW_SCALE_MAX,
      Math.max(1, topCameraViewScale)
    );
    const halfVisible = 0.5 / topCameraViewScale;
    topCameraViewCenterX = Math.min(
      1 - halfVisible,
      Math.max(halfVisible, topCameraViewCenterX)
    );
    topCameraViewCenterY = Math.min(
      1 - halfVisible,
      Math.max(halfVisible, topCameraViewCenterY)
    );
  }

  function cameraCanvasNormalizedPoint(clientX, clientY, clampOutside = false) {
    if (!topCameraCanvas) {
      return null;
    }
    const rect = topCameraCanvas.getBoundingClientRect();
    if (!rect.width || !rect.height) {
      return null;
    }
    let x = (clientX - rect.left) / rect.width;
    let y = (clientY - rect.top) / rect.height;
    if (!clampOutside && (x < 0 || y < 0 || x > 1 || y > 1)) {
      return null;
    }
    if (clampOutside) {
      x = Math.min(1, Math.max(0, x));
      y = Math.min(1, Math.max(0, y));
    }
    return { x, y };
  }

  function renderTopCameraLocalView() {
    if (!topCameraCanvas || !topCameraCtx || !latestTopCameraBitmap) {
      return;
    }
    clampTopCameraLocalView();
    const vw = topCameraCanvas.clientWidth || latestTopCameraBitmap.width;
    const vh = topCameraCanvas.clientHeight || latestTopCameraBitmap.height;
    const sourceWidth = latestTopCameraBitmap.width / topCameraViewScale;
    const sourceHeight = latestTopCameraBitmap.height / topCameraViewScale;
    const sourceX =
      topCameraViewCenterX * latestTopCameraBitmap.width - sourceWidth / 2;
    const sourceY =
      topCameraViewCenterY * latestTopCameraBitmap.height - sourceHeight / 2;
    topCameraCtx.fillStyle = "#ffffff";
    topCameraCtx.fillRect(0, 0, vw, vh);
    topCameraCtx.drawImage(
      latestTopCameraBitmap,
      sourceX,
      sourceY,
      sourceWidth,
      sourceHeight,
      0,
      0,
      vw,
      vh
    );
  }

  function cameraImagePointFromClient(clientX, clientY) {
    if (!topCameraCanvas || !cameraFrame.width || !cameraFrame.height) {
      return null;
    }
    const canvasPoint = cameraCanvasNormalizedPoint(clientX, clientY);
    if (!canvasPoint) {
      return null;
    }
    return {
      x:
        (topCameraViewCenterX + (canvasPoint.x - 0.5) / topCameraViewScale) *
        cameraFrame.width,
      y:
        (topCameraViewCenterY + (canvasPoint.y - 0.5) / topCameraViewScale) *
        cameraFrame.height,
    };
  }

  function handleTopCameraPick(ev) {
    const imagePoint = cameraImagePointFromClient(ev.clientX, ev.clientY);
    if (!imagePoint) {
      return;
    }
    const world = correctTopCameraPickWorld(
      cameraPixelToWorld(imagePoint.x, imagePoint.y)
    );
    if (!world) {
      if (gazeboMessage) {
        gazeboMessage.textContent = "当前相机参数不足，无法从画面换算 world 坐标";
      }
      return;
    }
    fillGazeboTargetFromWorld(world);
  }

  function beginTopCameraPinch() {
    if (cameraPointers.size < 2) {
      cameraPinch = null;
      return;
    }
    const pair = Array.from(cameraPointers.values()).slice(0, 2);
    const centerX = (pair[0].x + pair[1].x) / 2;
    const centerY = (pair[0].y + pair[1].y) / 2;
    const imagePoint = cameraImagePointFromClient(centerX, centerY);
    cameraPinch = {
      initialDistance: Math.max(1, Math.hypot(pair[1].x - pair[0].x, pair[1].y - pair[0].y)),
      initialScale: topCameraViewScale,
      anchorX: imagePoint ? imagePoint.x / cameraFrame.width : topCameraViewCenterX,
      anchorY: imagePoint ? imagePoint.y / cameraFrame.height : topCameraViewCenterY,
    };
    cameraDrag = null;
    gazeboCameraWrap?.classList.add("is-pinching");
    gazeboCameraWrap?.classList.remove("is-dragging");
  }

  function updateTopCameraPinch() {
    if (!cameraPinch || cameraPointers.size < 2) {
      return;
    }
    const pair = Array.from(cameraPointers.values()).slice(0, 2);
    const distance = Math.max(1, Math.hypot(pair[1].x - pair[0].x, pair[1].y - pair[0].y));
    const centerX = (pair[0].x + pair[1].x) / 2;
    const centerY = (pair[0].y + pair[1].y) / 2;
    const canvasPoint = cameraCanvasNormalizedPoint(centerX, centerY, true);
    if (!canvasPoint) {
      return;
    }
    topCameraViewScale = Math.min(
      TOP_CAMERA_VIEW_SCALE_MAX,
      Math.max(
        1,
        cameraPinch.initialScale * distance / cameraPinch.initialDistance
      )
    );
    topCameraViewCenterX =
      cameraPinch.anchorX - (canvasPoint.x - 0.5) / topCameraViewScale;
    topCameraViewCenterY =
      cameraPinch.anchorY - (canvasPoint.y - 0.5) / topCameraViewScale;
    clampTopCameraLocalView();
    renderTopCameraLocalView();
    updateCameraControlReadout();
  }

  function handleTopCameraPointerDown(ev) {
    if (ev.pointerType === "mouse" && ev.button !== 0) {
      return;
    }
    ev.preventDefault();
    topCameraCanvas?.setPointerCapture?.(ev.pointerId);
    cameraPointers.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
    if (cameraPointers.size >= 2) {
      beginTopCameraPinch();
      return;
    }
    cameraDrag = {
      pointerId: ev.pointerId,
      startX: ev.clientX,
      startY: ev.clientY,
      lastX: ev.clientX,
      lastY: ev.clientY,
      moved: false,
    };
  }

  function handleTopCameraPointerMove(ev) {
    if (!cameraPointers.has(ev.pointerId)) {
      return;
    }
    ev.preventDefault();
    cameraPointers.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
    if (cameraPointers.size >= 2) {
      if (!cameraPinch) {
        beginTopCameraPinch();
      }
      updateTopCameraPinch();
      return;
    }
    if (!cameraDrag || cameraDrag.pointerId !== ev.pointerId) {
      return;
    }
    const totalDistance = Math.hypot(
      ev.clientX - cameraDrag.startX,
      ev.clientY - cameraDrag.startY
    );
    if (!cameraDrag.moved && totalDistance < 5) {
      return;
    }
    if (!cameraDrag.moved) {
      cameraDrag.moved = true;
      gazeboCameraWrap?.classList.add("is-dragging");
    }
    const rect = topCameraCanvas?.getBoundingClientRect();
    if (rect && rect.width && rect.height) {
      topCameraViewCenterX -=
        (ev.clientX - cameraDrag.lastX) / rect.width / topCameraViewScale;
      topCameraViewCenterY -=
        (ev.clientY - cameraDrag.lastY) / rect.height / topCameraViewScale;
      clampTopCameraLocalView();
      renderTopCameraLocalView();
      updateCameraControlReadout();
    }
    cameraDrag.lastX = ev.clientX;
    cameraDrag.lastY = ev.clientY;
  }

  function finishTopCameraPointer(ev, allowPick) {
    if (!cameraPointers.has(ev.pointerId)) {
      return;
    }
    const wasPinching = !!cameraPinch || cameraPointers.size > 1;
    const wasDragging = !!(cameraDrag && cameraDrag.moved);
    cameraPointers.delete(ev.pointerId);
    if (cameraPointers.size >= 2) {
      beginTopCameraPinch();
      return;
    }
    if (cameraPointers.size === 1) {
      const [pointerId, point] = cameraPointers.entries().next().value;
      cameraPinch = null;
      cameraDrag = {
        pointerId,
        startX: point.x,
        startY: point.y,
        lastX: point.x,
        lastY: point.y,
        moved: true,
      };
      gazeboCameraWrap?.classList.remove("is-pinching");
      gazeboCameraWrap?.classList.add("is-dragging");
      return;
    }
    cameraPinch = null;
    cameraDrag = null;
    gazeboCameraWrap?.classList.remove("is-pinching", "is-dragging");
    if (!wasPinching && !wasDragging && allowPick) {
      handleTopCameraPick(ev);
    }
  }

  function handleTopCameraWheel(ev) {
    const canvasPoint = cameraCanvasNormalizedPoint(ev.clientX, ev.clientY);
    const imagePoint = cameraImagePointFromClient(ev.clientX, ev.clientY);
    if (!canvasPoint || !imagePoint) {
      return;
    }
    ev.preventDefault();
    const modeScale = ev.deltaMode === 1 ? 16 : ev.deltaMode === 2 ? 240 : 1;
    const delta = Math.min(240, Math.max(-240, ev.deltaY * modeScale));
    const nextScale = Math.min(
      TOP_CAMERA_VIEW_SCALE_MAX,
      Math.max(1, topCameraViewScale * Math.exp(-delta * 0.0018))
    );
    if (Math.abs(nextScale - topCameraViewScale) < 1e-6) {
      return;
    }
    const anchorX = imagePoint.x / cameraFrame.width;
    const anchorY = imagePoint.y / cameraFrame.height;
    topCameraViewScale = nextScale;
    topCameraViewCenterX = anchorX - (canvasPoint.x - 0.5) / topCameraViewScale;
    topCameraViewCenterY = anchorY - (canvasPoint.y - 0.5) / topCameraViewScale;
    clampTopCameraLocalView();
    renderTopCameraLocalView();
    updateCameraControlReadout();
  }

  async function refreshTopCameraFrame(status) {
    if (!topCameraCanvas || !topCameraCtx) {
      return;
    }
    const frameSeq = Number(status && status.frame_seq);
    if (
      Number.isFinite(frameSeq) &&
      frameSeq === lastRenderedTopCameraFrameSeq
    ) {
      return;
    }
    if (topCameraRefreshInFlight) {
      return;
    }
    topCameraRefreshInFlight = true;
    try {
      const response = await fetch(
        `${API_BASE_URL}/api/gazebo/top_camera.jpg?frame_seq=${frameSeq}`,
        { cache: "no-store" }
      );
      if (!response.ok) {
        throw new Error(`top camera JPEG request failed: ${response.status}`);
      }
      const blob = await response.blob();
      const bitmap = await createImageBitmap(blob);
      if (!gazeboViewActive()) {
        bitmap.close?.();
        return;
      }
      const width = Number((status && status.width) || bitmap.width || 0);
      const height = Number((status && status.height) || bitmap.height || 0);
      if (!width || !height) {
        bitmap.close?.();
        return;
      }
      cameraFrame.width = width;
      cameraFrame.height = height;
      const previousBitmap = latestTopCameraBitmap;
      latestTopCameraBitmap = bitmap;
      fitTopCameraCanvas();
      previousBitmap?.close?.();
      if (Number.isFinite(frameSeq)) {
        lastRenderedTopCameraFrameSeq = frameSeq;
      }
      tickTopCameraOverlayClock();
    } catch {
      /* ignore */
    } finally {
      topCameraRefreshInFlight = false;
    }
  }

  function stopTopCameraAdaptiveLoop() {
    if (topCameraPollTimer) {
      clearTimeout(topCameraPollTimer);
      topCameraPollTimer = null;
    }
  }

  async function runTopCameraPollCycle() {
    if (!gazeboViewActive()) {
      return;
    }
    let nextMs = 4500;
    try {
      const st = await fetchJson(`${API_BASE_URL}/api/gazebo/top_camera/status`);
      lastTopCameraStatusSnap = st && typeof st === "object" ? { ...st } : { available: false };
      updateTopCameraOverlayFromStatus(lastTopCameraStatusSnap);
      if (!st || st.available === false) {
        applyGazeboCameraWrapTier(-1);
        clearTopCameraNoSignal();
        lastRenderedTopCameraFrameSeq = -1;
        nextMs = 5000;
      } else {
        const tier = Number(st.stale_tier || 0);
        const age = Number(st.age_received_sec ?? 0);
        const frameSeq = Number(st.frame_seq);
        const hasNewFrame =
          Number.isFinite(frameSeq) && frameSeq !== lastRenderedTopCameraFrameSeq;
        applyGazeboCameraWrapTier(tier);
        if (tier === 0 && age < 2.5) {
          nextMs = 100;
        } else if (tier === 0) {
          nextMs = 400;
        } else if (tier === 1) {
          nextMs = 900;
        } else {
          nextMs = 2200;
        }
        if (hasNewFrame) {
          await refreshTopCameraFrame(st);
        }
      }
    } catch {
      nextMs = 5000;
    }
    if (gazeboViewActive()) {
      topCameraPollTimer = window.setTimeout(runTopCameraPollCycle, nextMs);
    }
  }

  if (btnGazeboTeleport) {
    btnGazeboTeleport.addEventListener("click", async () => {
      if (!gazeboMessage) {
        return;
      }
      const modelName = modelNameEl?.value?.trim();
      if (!modelName) {
        gazeboMessage.textContent = "暂无在线机器人，无法移动模型";
        return;
      }
      const x = parseFloat((gazeboX && gazeboX.value) || "");
      const y = parseFloat((gazeboY && gazeboY.value) || "");
      const yawDegRaw = parseFloat((gazeboYaw && gazeboYaw.value) || "0");
      const yawDeg = normalizeDegrees360(Number.isNaN(yawDegRaw) ? 0 : yawDegRaw);
      const yaw = (yawDeg * Math.PI) / 180;
      if (gazeboYaw) {
        gazeboYaw.value = String(yawDeg);
      }
      if (Number.isNaN(x) || Number.isNaN(y)) {
        gazeboMessage.textContent = "请填写 x、y 坐标";
        return;
      }
      gazeboMessage.textContent = "Gazebo 瞬移中…";
      try {
        await postGazeboSetModelState({
          model_name: modelName,
          x,
          y,
          yaw,
          z: 0.05,
          reference_frame: "world",
        });
        gazeboMessage.textContent = `Gazebo 已瞬移: ${modelName}`;
        appendLog(`Gazebo set_model_state: ${modelName} -> (${x.toFixed(2)}, ${y.toFixed(2)})`);
      } catch (err) {
        gazeboMessage.textContent = `Gazebo 瞬移失败: ${err.message || err}`;
      }
    });
  }

  function bindHoldButton(btn, onStart, onStop) {
    if (!btn) {
      return;
    }
    let activePointerId = null;
    const stop = (ev) => {
      if (
        activePointerId == null ||
        (ev && ev.pointerId != null && ev.pointerId !== activePointerId)
      ) {
        return;
      }
      activePointerId = null;
      btn.classList.remove("is-active");
      if (onStop) {
        onStop();
      }
    };
    btn.addEventListener("pointerdown", (ev) => {
      if (ev.pointerType === "mouse" && ev.button !== 0) {
        return;
      }
      ev.preventDefault();
      activePointerId = ev.pointerId;
      btn.setPointerCapture?.(ev.pointerId);
      btn.classList.add("is-active");
      onStart();
    });
    btn.addEventListener("pointerup", stop);
    btn.addEventListener("pointercancel", stop);
    btn.addEventListener("lostpointercapture", stop);
    btn.addEventListener("contextmenu", (ev) => ev.preventDefault());
  }

  function bindCameraDirectionButton(btn, directions, screenRight, screenUp) {
    bindHoldButton(
      btn,
      () => {
        const wasActive = cameraDriveActive();
        nudgeTopdownCamera(screenRight, screenUp);
        directions.forEach((direction) => {
          camDriveKey[direction] = true;
        });
        syncCameraDriveStartedAt(wasActive);
      },
      () => {
        const wasActive = cameraDriveActive();
        directions.forEach((direction) => {
          camDriveKey[direction] = false;
        });
        syncCameraDriveStartedAt(wasActive);
        postTopdownCameraPoseQuiet(true);
      }
    );
  }

  bindCameraDirectionButton(btnGazeboCamUp, ["up"], 0, 1);
  bindCameraDirectionButton(btnGazeboCamDown, ["down"], 0, -1);
  bindCameraDirectionButton(btnGazeboCamLeft, ["left"], -1, 0);
  bindCameraDirectionButton(btnGazeboCamRight, ["right"], 1, 0);
  bindCameraDirectionButton(btnGazeboCamUpLeft, ["up", "left"], -1, 1);
  bindCameraDirectionButton(btnGazeboCamUpRight, ["up", "right"], 1, 1);
  bindCameraDirectionButton(btnGazeboCamDownLeft, ["down", "left"], -1, -1);
  bindCameraDirectionButton(btnGazeboCamDownRight, ["down", "right"], 1, -1);

  bindHoldButton(
    btnGazeboCamZoomIn,
    () => {
      const wasActive = cameraDriveActive();
      nudgeTopdownCameraZoom(-1);
      camZoomDir = -1;
      syncCameraDriveStartedAt(wasActive);
    },
    () => {
      const wasActive = cameraDriveActive();
      camZoomDir = 0;
      syncCameraDriveStartedAt(wasActive);
      postTopdownCameraPoseQuiet(true);
    }
  );
  bindHoldButton(
    btnGazeboCamZoomOut,
    () => {
      const wasActive = cameraDriveActive();
      nudgeTopdownCameraZoom(1);
      camZoomDir = 1;
      syncCameraDriveStartedAt(wasActive);
    },
    () => {
      const wasActive = cameraDriveActive();
      camZoomDir = 0;
      syncCameraDriveStartedAt(wasActive);
      postTopdownCameraPoseQuiet(true);
    }
  );

  if (btnGazeboCamHome) {
    btnGazeboCamHome.addEventListener("click", async () => {
      if (!gazeboMessage) {
        return;
      }
      try {
        await setTopCameraPose(cameraDefaultPose, "已切换到全图视角");
      } catch (err) {
        gazeboMessage.textContent = `切换全图失败: ${err.message || err}`;
      }
    });
  }

  [btnGazeboZone1, btnGazeboZone2, btnGazeboZone3, btnGazeboZone4].forEach((btn, idx) => {
    if (!btn) {
      return;
    }
    const zoneId = idx + 1;
    btn.addEventListener("click", async () => {
      if (!gazeboMessage) {
        return;
      }
      try {
        await zoomTopCameraToZone(zoneId);
      } catch (err) {
        gazeboMessage.textContent = `切换区域 ${zoneId} 失败: ${err.message || err}`;
      }
    });
  });

  if (btnGazeboResetCamera) {
    btnGazeboResetCamera.addEventListener("click", async () => {
      if (!gazeboMessage) {
        return;
      }
      gazeboMessage.textContent = "复原俯视相机中…";
      try {
        await setTopCameraPose(cameraDefaultPose, "俯视相机已复原");
        gazeboMessage.textContent = "俯视相机已复原";
      } catch (err) {
        gazeboMessage.textContent = `复原俯视相机失败: ${err.message || err}`;
      }
    });
  }

  if (topCameraCanvas) {
    topCameraCanvas.addEventListener("pointerdown", handleTopCameraPointerDown);
    topCameraCanvas.addEventListener("pointermove", handleTopCameraPointerMove);
    topCameraCanvas.addEventListener("pointerup", (ev) => {
      finishTopCameraPointer(ev, true);
    });
    topCameraCanvas.addEventListener("pointercancel", (ev) => {
      finishTopCameraPointer(ev, false);
    });
    topCameraCanvas.addEventListener("wheel", handleTopCameraWheel, { passive: false });
    topCameraCanvas.addEventListener("contextmenu", (ev) => ev.preventDefault());
    let gazeboCameraLoopsActive = false;
    function startGazeboCameraLoops() {
      if (gazeboCameraLoopsActive) {
        return;
      }
      gazeboCameraLoopsActive = true;
      lastRenderedTopCameraFrameSeq = -1;
      lastCameraDriveTickMs = performance.now();
      fillTopdownCameraPoseFromGazebo().catch(() => {});
      fitTopCameraCanvas();
      stopTopCameraAdaptiveLoop();
      runTopCameraPollCycle();
      if (!topCameraTelemetryTimer) {
        topCameraTelemetryTimer = window.setInterval(tickTopCameraOverlayClock, 1000);
      }
      if (!cameraDriveTimer) {
        cameraDriveTimer = window.setInterval(() => {
          tickTopdownCameraDrive();
        }, 33);
      }
    }
    function stopGazeboCameraLoops() {
      if (!gazeboCameraLoopsActive) {
        return;
      }
      gazeboCameraLoopsActive = false;
      stopTopCameraAdaptiveLoop();
      if (topCameraTelemetryTimer) {
        clearInterval(topCameraTelemetryTimer);
        topCameraTelemetryTimer = null;
      }
      if (cameraDriveTimer) {
        clearInterval(cameraDriveTimer);
        cameraDriveTimer = null;
      }
      latestTopCameraBitmap?.close?.();
      latestTopCameraBitmap = null;
      cameraPointers.clear();
      cameraDrag = null;
      cameraPinch = null;
      gazeboCameraWrap?.classList.remove("is-pinching", "is-dragging");
      clearCamDriveKeys();
    }
    function syncGazeboCameraLoopsFromView() {
      if (gazeboViewActive()) {
        startGazeboCameraLoops();
      } else {
        stopGazeboCameraLoops();
      }
    }
    if (views.gazebo) {
      const mo = new MutationObserver(() => syncGazeboCameraLoopsFromView());
      mo.observe(views.gazebo, { attributes: true, attributeFilter: ["class"] });
    }
    syncGazeboCameraLoopsFromView();
    window.addEventListener("resize", () => {
      if (gazeboViewActive()) {
        fitTopCameraCanvas();
      }
    });
    updateCameraControlReadout();
  }
}

async function bootstrap() {
  await resolveApiBaseUrl();
  // Standalone tools consume only this connection setting, never monitor-page map state.
  window.OPEN_DELIVERY_API_BASE_URL = API_BASE_URL;
  try {
    await fetchWebBootstrap();
  } catch (err) {
    webBootstrapData = null;
    if (mapStatus) {
      mapStatus.textContent = `后端初始化失败: ${err.message || err}`;
    }
  }
  initSettings();
  initLogs();
  loadSimBringupPhasesFromSession();
  initRosNodesPage();
  initRobotPresenceUi();
  initRobotDetailUi();
  updateRobotPresenceTriggerSummary();
  await initMonitor();
  initGazeboPage();
}

bootstrap();

function detailStatusValue(status, liveKey, persistedKey) {
  return String((status && (status[liveKey] || status[persistedKey])) || "—");
}

function renderRobotQuickDock() {
  if (!robotQuickDock) return;
  const online = mergePresenceRows().filter((row) => row.online);
  const nextMarkup = online
    .map(
      (row) => `<button type="button" class="robot-quick-chip${
        selectedDetailRobotId === row.id && robotDetailPanel && !robotDetailPanel.hidden ? " active" : ""
      }" data-robot-quick-id="${escapeHtml(row.id)}" title="查看 ${escapeHtml(row.name || row.id)} 详情">
        <span class="robot-quick-chip__avatar"><img src="./icons/robot.svg" alt="" /></span>
        <span class="robot-quick-chip__name">${escapeHtml(row.name || row.id)}</span>
        <span class="robot-quick-chip__dot" aria-label="在线"></span>
      </button>`
    )
    .join("");
  if (nextMarkup !== robotQuickDockMarkup) {
    robotQuickDock.innerHTML = nextMarkup;
    robotQuickDockMarkup = nextMarkup;
  }
}

function robotNodeByHint(nodes, hints) {
  return (nodes || []).find((node) => hints.some((hint) => String(node.name || "").includes(hint)));
}

function renderRobotBehaviorTree(nodes) {
  const steps = [
    ["接收导航目标", ["/bt_navigator"]],
    ["行为树调度", ["/bt_navigator"]],
    ["全局路径规划", ["/planner_server"]],
    ["局部轨迹控制", ["/controller_server"]],
    ["恢复行为", ["/recoveries_server"]],
    ["到达目标 / 任务反馈", ["/waypoint_follower", "/bt_navigator"]],
  ];
  return `<div class="robot-bt-tree">${steps
    .map(([label, hints]) => {
      const node = robotNodeByHint(nodes, hints);
      const lifecycle = node && node.lifecycle ? String(node.lifecycle.state || "unknown") : "missing";
      const running = !!(node && node.running);
      return `<div class="robot-bt-node ${running ? "running" : "missing"}">
        <strong>${escapeHtml(label)}</strong>
        <span>${node ? `${escapeHtml(node.name)} · ${escapeHtml(lifecycle)}` : "对应节点未发现"}</span>
      </div>`;
    })
    .join("")}</div>`;
}

function renderRobotDetailOverview(payload) {
  const status = payload.status || {};
  const nodes = Array.isArray(payload.nodes) ? payload.nodes : [];
  const poseRow =
    payload.pose ||
    ((latestSnapshot && Array.isArray(latestSnapshot.robots)
      ? latestSnapshot.robots.find((r) => String(r.id) === payload.robot_id)
      : null) || {});
  const pose = poseRow.pose || {};
  const sensors = payload.sensors || {};
  const scan = sensors.scan_2d || {};
  const plannedPath = sensors.planned_path || {};
  const robotModel = status.robot_model || poseRow.robot_model || "—";
  const semanticPosition = status.current_position || poseRow.current_position || "unknown;";
  const localization = poseRow.localization || (status.online ? "unknown" : "lost");
  const isSimulation = Boolean(
    status.live_is_simulation || status.persisted_is_simulation || poseRow.is_simulation
  );
  return `<div class="robot-detail-grid">
    <section class="robot-detail-card"><h3>机器人信息</h3>
      <p>ID：<code>${escapeHtml(payload.robot_id)}</code></p>
      <p>机型：<code>${escapeHtml(robotModel)}</code></p>
      <p>仿真：<code>${isSimulation ? "是" : "否"}</code></p>
      <p>心跳：<code>${status.online ? "正常" : "离线"}</code></p>
    </section>
    <section class="robot-detail-card"><h3>运行状态</h3>
      <p>在线：<code>${status.online ? "是" : "否"}</code></p>
      <p>robot_status：<code>${escapeHtml(detailStatusValue(status, "live_robot_status", "persisted_robot_status"))}</code></p>
      <p>定位：<code>${escapeHtml(localization)}</code></p>
      <p>task_status：<code>${escapeHtml(detailStatusValue(status, "live_task_status", "persisted_task_status"))}</code></p>
      <p>任务进度：<code>${Number(status.task_progress) >= 0 ? `${Math.round(Number(status.task_progress) * 100)}%` : "—"}</code></p>
    </section>
    <section class="robot-detail-card"><h3>位置</h3>
      <p>地图：<code>${escapeHtml(status.floor || status.persisted_current_map || "—")}</code></p>
      <p>语义位置：<code>${escapeHtml(semanticPosition)}</code></p>
      <p>X：<code>${Number.isFinite(Number(pose.x)) ? Number(pose.x).toFixed(3) : "—"}</code></p>
      <p>Y：<code>${Number.isFinite(Number(pose.y)) ? Number(pose.y).toFixed(3) : "—"}</code></p>
      <p>Yaw：<code>${Number.isFinite(Number(pose.yaw)) ? Number(pose.yaw).toFixed(3) : "—"}</code></p>
    </section>
    <section class="robot-detail-card"><h3>可视化数据</h3>
      <p>scan_2d：<code>${scan.available ? `${scan.point_count || 0} 点` : "无数据"}</code></p>
      <p>scan 坐标：<code>${escapeHtml(scan.coordinates || "—")} / ${escapeHtml(scan.frame_id || "—")}</code></p>
      <p>规划轨迹：<code>${plannedPath.available ? `${plannedPath.point_count || 0} 点` : "无数据"}</code></p>
    </section>
    <section class="robot-detail-card"><h3>ROS 节点</h3><p><code>${nodes.length}</code> 个该机器人节点</p></section>
    <section class="robot-detail-card"><h3>资源</h3><p><code>${(payload.processes || []).length}</code> 个关联进程</p></section>
  </div>`;
}

function renderRobotDetailTasks(payload) {
  const task = payload.task && typeof payload.task === "object" ? payload.task : null;
  if (!task || !task.task_id) {
    return `<div class="robot-detail-grid">
      <section class="robot-detail-card"><h3>当前任务</h3><p class="robot-detail-empty">当前没有任务状态。</p></section>
      <section class="robot-detail-card"><h3>任务工作队列</h3><p class="robot-detail-empty">暂无待执行任务。</p></section>
    </div>`;
  }
  const progress = Number(task.progress);
  const workQueue = Array.isArray(task.work_queue) ? task.work_queue : [];
  const modelStatus = Array.isArray(task.model_status) ? task.model_status : [];
  const rows = workQueue.map((work, index) => `<tr>
    <td>${index + 1}</td><td><code>${escapeHtml(work)}</code></td>
    <td><code>${escapeHtml(modelStatus[index] || "Waiting")}</code></td>
  </tr>`).join("");
  return `<div class="robot-detail-grid">
    <section class="robot-detail-card"><h3>当前任务</h3>
      <p>任务 ID：<code>${escapeHtml(task.task_id)}</code></p>
      <p>汇总状态：<code>${escapeHtml(task.task_status || "Waiting")}</code></p>
      <p>${escapeHtml(task.message || "—")}</p>
      <p>进度：<code>${progress >= 0 ? `${Math.round(progress * 100)}%` : "未上报"}</code></p>
      <p>当前项：<code>${Number(task.total_count || 0) > 0 ? `${Number(task.current_index || 0) + 1} / ${Number(task.total_count)}` : "—"}</code></p>
    </section>
    <section class="robot-detail-card"><h3>任务工作队列</h3>
      ${rows ? `<table class="robot-detail-table"><thead><tr><th>#</th><th>执行模块</th><th>模块状态</th></tr></thead><tbody>${rows}</tbody></table>` : '<p class="robot-detail-empty">暂无工作项。</p>'}
    </section>
  </div>`;
}

function renderRobotDetailCpu(payload) {
  const processes = Array.isArray(payload.processes) ? payload.processes : [];
  const nodes = Array.isArray(payload.nodes) ? payload.nodes : [];
  const processRows = processes.length
    ? processes.map((p) => `<tr><td>${p.pid}</td><td>${Number(p.cpu_percent).toFixed(1)}%</td><td>${Number(p.memory_percent).toFixed(1)}%</td><td>${(Number(p.rss_kb) / 1024).toFixed(1)} MB</td><td class="robot-detail-command" title="${escapeHtml(p.command)}">${escapeHtml(p.command)}</td></tr>`).join("")
    : '<tr><td colspan="5">暂无匹配的机器人进程</td></tr>';
  const nodeRows = nodes.length
    ? nodes.map((n) => `<tr><td><code>${escapeHtml(n.name)}</code></td><td>${n.running ? "运行中" : "未运行"}</td><td>${escapeHtml((n.lifecycle && n.lifecycle.state) || "n/a")}</td></tr>`).join("")
    : '<tr><td colspan="3">暂无该机器人 ROS 节点</td></tr>';
  return `<section class="robot-detail-card"><h3>关联进程 CPU / 内存</h3><table class="robot-detail-table"><thead><tr><th>PID</th><th>CPU</th><th>MEM</th><th>RSS</th><th>命令</th></tr></thead><tbody>${processRows}</tbody></table></section>
    <section class="robot-detail-card" style="margin-top:10px"><h3>该机器人 ROS 节点</h3><table class="robot-detail-table"><thead><tr><th>节点</th><th>状态</th><th>Lifecycle</th></tr></thead><tbody>${nodeRows}</tbody></table></section>`;
}

function renderRobotDetailLogs(payload) {
  const entries = flattenLogBagEntries(payload.logs || {});
  if (!entries.length) return '<p class="robot-detail-empty">该机器人暂无日志索引。</p>';
  return `<div class="robot-detail-grid">${entries.slice(0, 12).map((entry) => `<section class="robot-detail-card"><h3>${escapeHtml(basenameOfLogPath(entry.bag) || "bag")}</h3><p>${escapeHtml(formatLogBagTimestamp(entry.ended_at || entry.started_at))}</p><p>${escapeHtml(formatLogBagSize(entry.bytes))} · ${(entry.files || []).length} 个关联文件</p></section>`).join("")}</div><div class="robot-detail-param-actions"><button type="button" data-robot-detail-open-logs="1">打开完整日志页面</button></div>`;
}

function renderRobotDetailParams(payload) {
  const envelope = payload.settings || {};
  const p = settingsValuesFromEnvelope(envelope);
  const lastApply = envelope.last_apply || {};
  const sourceText = envelope.source === "saved" ? "服务器持久配置" : "系统默认值";
  const applyText = lastApply.message || "保存后，在线机器人立即应用；离线机器人由本平台下次启动导航栈时加载。";
  return `<form id="robot-detail-params-form">
    <p class="robot-detail-param-binding"><strong>${escapeHtml(payload.robot_id)}</strong> · ${escapeHtml(sourceText)}<br>${escapeHtml(applyText)}</p>
    <div class="robot-detail-params">
      <label>最大线速度 (m/s)<input name="maxLinearSpeed" type="number" step="0.01" min="0.05" max="2" value="${p.maxLinearSpeed}" required /></label>
      <label>最大角速度 (rad/s)<input name="maxAngularSpeed" type="number" step="0.05" min="0.1" max="3" value="${p.maxAngularSpeed}" required /></label>
      <label>障碍膨胀半径 (m)<input name="inflationRadius" type="number" step="0.01" min="0.22" max="3" value="${p.inflationRadius}" required /></label>
    </div>
    <div class="robot-detail-param-actions"><button type="submit">保存并应用到 ${escapeHtml(payload.robot_id)}</button><span id="robot-detail-param-message" class="message"></span></div>
  </form>`;
}

function renderRobotDetail() {
  if (!robotDetailBody || !robotDetailPayload) return;
  const payload = robotDetailPayload;
  const renderers = {
    overview: renderRobotDetailOverview,
    tree: (p) => renderRobotBehaviorTree(p.nodes || []),
    tasks: renderRobotDetailTasks,
    cpu: renderRobotDetailCpu,
    logs: renderRobotDetailLogs,
    params: renderRobotDetailParams,
  };
  robotDetailBody.innerHTML = (renderers[robotDetailActiveTab] || renderRobotDetailOverview)(payload);
}

async function refreshRobotDetail() {
  if (!selectedDetailRobotId || !robotDetailPanel || robotDetailPanel.hidden) return;
  if (robotDetailRefreshInFlight) return;
  const requestedRobotId = selectedDetailRobotId;
  robotDetailRefreshInFlight = true;
  try {
    const payload = await fetchJson(`${API_BASE_URL}/api/robot/${encodeURIComponent(requestedRobotId)}/detail`, { cache: "no-store" });
    if (requestedRobotId !== selectedDetailRobotId || robotDetailPanel.hidden) return;
    robotDetailPayload = payload;
    const status = payload.status || {};
    if (robotDetailName) robotDetailName.textContent = status.name || payload.robot_id;
    if (robotDetailSubtitle) robotDetailSubtitle.textContent = `${payload.robot_id} · ${status.robot_model || "未知机型"} · ${status.online ? "在线" : "离线"} · ${status.floor || "无地图"} · ${status.current_position || "unknown;"}`;
    // Keep the user's parameter edits intact while background telemetry refreshes.
    if (robotDetailActiveTab !== "params" || !document.getElementById("robot-detail-params-form")) renderRobotDetail();
    renderRobotQuickDock();
  } finally {
    robotDetailRefreshInFlight = false;
  }
}

function closeRobotDetail() {
  if (robotDetailPanel) {
    robotDetailPanel.hidden = true;
    robotDetailPanel.setAttribute("aria-hidden", "true");
  }
  selectedDetailRobotId = "";
  robotDetailPayload = null;
  if (robotDetailPollTimer) clearInterval(robotDetailPollTimer);
  robotDetailPollTimer = null;
  renderRobotQuickDock();
}

function openRobotDetail(rid) {
  const normalizedRobotId = String(rid || "").trim();
  if (!normalizedRobotId) {
    return;
  }
  selectedDetailRobotId = normalizedRobotId;
  robotDetailActiveTab = "overview";
  robotDetailPayload = null;
  if (robotDetailPanel) {
    robotDetailPanel.hidden = false;
    robotDetailPanel.removeAttribute("hidden");
    robotDetailPanel.setAttribute("aria-hidden", "false");
  }
  if (robotDetailBody) robotDetailBody.innerHTML = '<p class="robot-detail-empty">正在读取机器人详情…</p>';
  if (robotDetailTabs) robotDetailTabs.querySelectorAll("button").forEach((b) => b.classList.toggle("active", b.dataset.robotDetailTab === "overview"));
  refreshRobotDetail().catch((err) => {
    if (robotDetailBody) robotDetailBody.innerHTML = `<p class="robot-detail-empty">读取失败：${escapeHtml(err.message || err)}</p>`;
  });
  if (robotDetailPollTimer) clearInterval(robotDetailPollTimer);
  robotDetailPollTimer = setInterval(() => refreshRobotDetail().catch(() => {}), 4000);
  renderRobotQuickDock();
}

function initRobotDetailUi() {
  renderRobotQuickDock();
  document.addEventListener("click", (ev) => {
    const target = ev.target instanceof Element ? ev.target : null;
    const button = target && target.closest("button[data-robot-quick-id]");
    if (!button) return;
    ev.preventDefault();
    openRobotDetail(String(button.dataset.robotQuickId || ""));
  }, true);
  if (btnRobotDetailClose) btnRobotDetailClose.addEventListener("click", closeRobotDetail);
  if (robotDetailTabs) robotDetailTabs.addEventListener("click", (ev) => {
    const button = ev.target.closest("button[data-robot-detail-tab]");
    if (!button) return;
    robotDetailActiveTab = String(button.dataset.robotDetailTab || "overview");
    robotDetailTabs.querySelectorAll("button").forEach((b) => b.classList.toggle("active", b === button));
    renderRobotDetail();
  });
  if (robotDetailBody) robotDetailBody.addEventListener("click", (ev) => {
    const button = ev.target.closest("button[data-robot-detail-open-logs]");
    if (!button || !selectedDetailRobotId) return;
    const menu = document.querySelector(`.menu-item[data-view="logs"]`);
    if (menu) menu.click();
    if (logBagRobotSelect) {
      logBagRobotSelect.value = selectedDetailRobotId;
      refreshLogBags();
    }
    closeRobotDetail();
  });
  if (robotDetailBody) robotDetailBody.addEventListener("submit", async (ev) => {
    const form = ev.target.closest("#robot-detail-params-form");
    if (!form || !selectedDetailRobotId) return;
    ev.preventDefault();
    const robotId = selectedDetailRobotId;
    const payload = {
      robot_id: robotId,
      settings: {
        max_linear_speed: Number(form.elements.maxLinearSpeed.value),
        max_angular_speed: Number(form.elements.maxAngularSpeed.value),
        inflation_radius: Number(form.elements.inflationRadius.value),
      },
    };
    const button = form.querySelector('button[type="submit"]');
    let message = document.getElementById("robot-detail-param-message");
    if (button) button.disabled = true;
    if (message) message.textContent = "正在保存并下发…";
    try {
      const envelope = await fetchJson(`${API_BASE_URL}/api/robot/settings`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
      });
      if (robotId !== selectedDetailRobotId || !robotDetailPayload) return;
      robotDetailPayload.settings = envelope;
      renderRobotDetail();
      message = document.getElementById("robot-detail-param-message");
      if (message) message.textContent = envelope.runtime.message;
      appendLog(`${robotId} 参数保存结果: ${envelope.runtime.state} ${JSON.stringify(payload.settings)}`);
    } catch (err) {
      if (robotId !== selectedDetailRobotId || robotDetailPanel.hidden || robotDetailActiveTab !== "params") return;
      message = document.getElementById("robot-detail-param-message");
      if (message) message.textContent = `保存失败：${err.message || err}`;
      if (button) button.disabled = false;
    }
  });
}

document.addEventListener("openDelivery:languagechange", () => {
  renderMapWaypointList();
  scheduleMapPaint();
  if (bagReplayState.mapPgm) renderBagReplayFrame();
});

function initOpenClawChat() {
  const trigger = document.getElementById("openclaw-chat-trigger");
  const panel = document.getElementById("openclaw-chat-panel");
  const close = document.getElementById("openclaw-chat-close");
  const form = document.getElementById("openclaw-chat-form");
  const input = document.getElementById("openclaw-chat-input");
  const send = document.getElementById("openclaw-chat-send");
  const messages = document.getElementById("openclaw-chat-messages");
  const status = document.getElementById("openclaw-chat-status");
  const adminLink = document.getElementById("openclaw-admin-link");
  const reset = document.getElementById("openclaw-chat-reset");
  if (!trigger || !panel || !form || !input || !messages) return;

  const sessionKey = "openDelivery_openclaw_session_v1";
  const historyKey = "openDelivery_openclaw_history_v1";
  const welcome = "你好，我可以查询机器人状态、地图、ROS 节点和日志，也能在确认后执行操作。";
  let sessionId = "";
  try { sessionId = localStorage.getItem(sessionKey) || sessionStorage.getItem(sessionKey); } catch { /* use an in-memory session */ }
  if (!sessionId) {
    sessionId = `opendelivery-${Date.now()}-${Math.random().toString(36).slice(2, 10)}`;
  }
  try {
    localStorage.setItem(sessionKey, sessionId);
    sessionStorage.removeItem(sessionKey);
  } catch { /* the chat remains available without browser storage */ }
  let history = [];
  try {
    const saved = JSON.parse(localStorage.getItem(historyKey) || "[]");
    if (Array.isArray(saved)) history = saved.slice(-50);
  } catch { history = []; }
  if (!history.length) history = [{ role: "assistant", text: welcome }];
  const guestSessionId = sessionId;
  let guestHistory = history.slice();
  let authenticated = false;
  let storageHistoryKey = historyKey;
  let sessionRequest = null;
  const setOpen = (open) => {
    if (!open) taskView?.close();
    panel.hidden = !open;
    trigger.setAttribute("aria-expanded", open ? "true" : "false");
    if (open) {
      setTimeout(() => input.focus(), 0);
      syncConversation();
    }
  };
  const append = (role, text, isWelcome = false) => {
    const item = document.createElement("div");
    item.className = `openclaw-chat-message ${role}`;
    if (!isWelcome) item.setAttribute("data-i18n-ignore", "");
    item.textContent = text;
    messages.appendChild(item);
    messages.scrollTop = messages.scrollHeight;
  };
  const saveMessage = (role, text) => {
    history.push({ role, text: String(text).slice(0, 8000) });
    history = history.slice(-50);
    if (!authenticated) guestHistory = history.slice();
    try { localStorage.setItem(storageHistoryKey, JSON.stringify(history)); } catch { /* ignore quota errors */ }
  };
  const renderHistory = (preserveScroll = false) => {
    const previousTop = messages.scrollTop;
    const nearBottom = messages.scrollHeight - messages.clientHeight - previousTop < 32;
    messages.replaceChildren();
    history.forEach((item, index) => append(
      item.role === "user" ? "user" : "assistant", item.text,
      index === 0 && item.role === "assistant" && item.text === welcome,
    ));
    if (preserveScroll && !nearBottom) messages.scrollTop = previousTop;
  };
  renderHistory();
  const applySession = (session) => {
    const next = session.messages.map((item) => ({ role: item.role, text: item.text })).slice(-50);
    if (!next.length) next.push({ role: "assistant", text: welcome });
    const switched = sessionId !== session.id;
    if (switched) taskView?.close();
    const changed = switched || JSON.stringify(history) !== JSON.stringify(next);
    sessionId = session.id;
    history = next;
    if (switched) {
      status.textContent = "";
      status.classList.remove("error");
    }
    if (changed) renderHistory(true);
    try { localStorage.setItem(storageHistoryKey, JSON.stringify(history)); } catch { /* ignore quota errors */ }
  };
  const refreshSession = () => {
    if (sessionRequest) return sessionRequest;
    sessionRequest = (async () => {
      const state = await fetchJson(`${API_BASE_URL}/api/assistant/session`, {
        method: "POST", headers: { "Content-Type": "application/json" }, credentials: "same-origin", cache: "no-store",
        body: JSON.stringify({ session_id: guestSessionId, history: guestHistory }),
      });
      authenticated = state.authenticated === true;
      storageHistoryKey = authenticated ? `${historyKey}_${state.user}` : historyKey;
      if (reset) reset.hidden = !authenticated;
      if (adminLink) adminLink.hidden = !authenticated;
      if (authenticated && state.session) applySession(state.session);
      else {
        const changed = sessionId !== guestSessionId || JSON.stringify(history) !== JSON.stringify(guestHistory);
        if (sessionId !== guestSessionId) taskView?.close();
        sessionId = guestSessionId;
        history = guestHistory.slice();
        if (changed) renderHistory(true);
      }
    })().finally(() => { sessionRequest = null; });
    return sessionRequest;
  };
  const taskView = window.openDeliveryTasks?.({
    panel, refreshSession, session: () => sessionId,
    request: data => fetchJson(`${API_BASE_URL}/api/assistant/tasks`, {
      method: "POST", headers: { "Content-Type": "application/json" }, credentials: "same-origin",
      body: JSON.stringify({ ...data, session_id: sessionId }),
    }),
    receipt: text => { append("assistant", text); saveMessage("assistant", text); },
  });
  reset?.addEventListener("click", async () => {
    if (!authenticated || send?.disabled || reset.disabled) return;
    reset.disabled = true;
    if (send) send.disabled = true;
    status.classList.remove("error");
    try {
      const result = await fetchJson(`${API_BASE_URL}/api/assistant/reset`, {
        method: "POST", headers: { "Content-Type": "application/json" }, credentials: "same-origin",
        body: JSON.stringify({ session_id: sessionId }),
      });
      applySession(result.session);
      input.value = "";
      status.textContent = "已开启新对话，旧对话可在管理页查看。";
    } catch (error) {
      status.classList.add("error");
      status.textContent = error.message || String(error);
      await refreshSession().catch(() => {});
    } finally {
      reset.disabled = false;
      if (send) send.disabled = false;
      input.focus();
    }
  });
  const pageContext = () => ({
    view: document.querySelector(".menu-item.active")?.dataset.view || "monitor",
    floor: floorSelect?.value || "",
    robot_id: relocRobotId?.value || selectedDetailRobotId || "",
    online_robots: Array.from(document.querySelectorAll("[data-robot-quick-id]")).map((el) => el.dataset.robotQuickId),
    page_url: window.location.href,
  });
  trigger.addEventListener("click", () => {
    setOpen(panel.hidden);
  });
  close?.addEventListener("click", () => setOpen(false));
  document.addEventListener("keydown", (event) => { if (event.key === "Escape" && !panel.hidden) setOpen(false); });
  input.addEventListener("keydown", (event) => {
    if (event.key === "Enter" && !event.shiftKey && !event.isComposing && event.keyCode !== 229) { event.preventDefault(); form.requestSubmit(); }
  });
  const pendingKey = () => `${storageHistoryKey}_pending_job`;
  const followJob = async (pending) => {
    const texts = pending.texts;
    let cursor = pending.cursor || 0;
    let lastLegacyUpdate = "";
    for (let attempt = 0; attempt < 3000; attempt += 1) {
      let job;
      try {
        job = await fetchJson(`${API_BASE_URL}/api/assistant/jobs/${encodeURIComponent(pending.job_id)}`, { cache: "no-store" });
      } catch (error) {
        if (/not found|404/.test(error.message || "")) throw error;
        status.textContent = texts.job_reconnecting || "Reconnecting to task progress…";
        await new Promise((resolve) => setTimeout(resolve, 3000));
        continue;
      }
      const rows = Array.isArray(job.results) ? job.results : [];
      const events = Array.isArray(job.events) ? job.events : null;
      if (events) {
        events.filter((item) => item.seq > cursor).forEach((item) => {
          if (!pending.resuming || !history.some((row) => row.role === "assistant" && row.text === item.message)) {
            append("assistant", item.message);
            saveMessage("assistant", item.message);
          }
          cursor = item.seq;
          status.textContent = item.kind === "terminal" ? "" : item.message;
        });
      } else {
        const update = rows.map((action) => action.ok
          ? action.summary || texts.completed : `${texts.failed}${action.error || "unknown error"}`).join("\n");
        if (update && update !== lastLegacyUpdate) {
          append("assistant", update); saveMessage("assistant", update); lastLegacyUpdate = update;
        }
      }
      pending.resuming = false;
      pending.cursor = cursor;
      try { localStorage.setItem(pendingKey(), JSON.stringify(pending)); } catch { /* optional recovery */ }
      if (job.status === "completed" || job.status === "failed" || job.status === "cancelled") {
        if (!events?.some((item) => item.seq <= cursor && item.kind === "terminal")) {
          const final = job.terminal_text || (job.status === "failed"
            ? `${texts.failed}${job.error || rows.find((item) => !item.ok)?.error || "unknown error"}`
            : (texts.plan_completed || texts.completed).replace("{count}", String(rows.length)));
          append("assistant", final); saveMessage("assistant", final);
        }
        status.classList.toggle("error", job.status === "failed");
        status.textContent = job.status === "failed" ? job.terminal_text || texts.failed : "";
        try { localStorage.removeItem(pendingKey()); } catch { /* ignore */ }
        return;
      }
      await new Promise((resolve) => setTimeout(resolve, 1500));
    }
    throw new Error(texts.job_timeout);
  };
  const resumeJob = async () => {
    let pending;
    try { pending = JSON.parse(localStorage.getItem(pendingKey()) || "null"); } catch { return; }
    if (!pending || pending.session_id !== sessionId || !/^[a-f0-9]{32}$/.test(pending.job_id) || send?.disabled) return;
    pending.resuming = true;
    if (send) send.disabled = true;
    if (reset) reset.disabled = true;
    try { await followJob(pending); }
    catch (error) { status.classList.add("error"); status.textContent = error.message || String(error); }
    finally { if (send) send.disabled = false; if (reset) reset.disabled = false; }
  };
  let syncRequest = null;
  const canSync = () => !panel.hidden && document.visibilityState !== "hidden" && !send?.disabled;
  const syncConversation = () => {
    if (!canSync() || syncRequest) return;
    const expectedSession = sessionId;
    syncRequest = (async () => {
      if (authenticated) {
        try {
          const result = await fetchJson(`${API_BASE_URL}/api/assistant/sessions/${encodeURIComponent(expectedSession)}`, {
            credentials: "same-origin", cache: "no-store",
          });
          if (!canSync() || sessionId !== expectedSession || sessionRequest) return;
          if (result.session?.active) applySession(result.session);
          else await refreshSession();
        } catch {
          if (!canSync() || sessionId !== expectedSession || sessionRequest) return;
          await refreshSession();
        }
      } else {
        await refreshSession();
      }
      if (canSync()) await resumeJob();
    })().catch(() => { /* the next tick retries without replacing messages */ })
      .finally(() => { syncRequest = null; });
  };
  setInterval(syncConversation, 3000);
  document.addEventListener("visibilitychange", syncConversation);
  window.addEventListener("focus", syncConversation);
  window.addEventListener("storage", (event) => {
    if (!event.key || event.key === sessionKey || event.key.startsWith(historyKey)) syncConversation();
  });
  refreshSession().then(resumeJob).catch(() => {});
  let retryRequest = null;
  form.addEventListener("submit", async (event) => {
    event.preventDefault();
    const message = input.value.trim();
    if (!message || send?.disabled) return;
    if (send) send.disabled = true;
    if (reset) reset.disabled = true;
    try { await refreshSession(); } catch { /* legacy guest chat remains available */ }
    append("user", message);
    saveMessage("user", message);
    input.value = "";
    status.classList.remove("error");
    status.textContent = "OpenClaw 正在处理，涉及操作时可能需要一些时间…";
    let responseTexts = /[\u3400-\u9fff]/.test(message) ? {
      accepted: "收到，正在执行中。", confirmation: "请明确说明要执行的操作", failed: "执行失败：",
      completed: "操作已完成", empty_reply: "OpenClaw 未返回内容。", request_failed: "请求失败：",
      job_timeout: "任务状态查询超时，任务可能仍在运行。",
    } : {
      accepted: "Received. Executing the requested steps.", confirmation: "Please explicitly request the operation.",
      failed: "Execution failed: ", completed: "Operation completed.", empty_reply: "OpenClaw returned no content.",
      request_failed: "Request failed: ", job_timeout: "Task status polling timed out; the task may still be running.",
    };
    try {
      if (!retryRequest || retryRequest.session !== sessionId || retryRequest.message !== message) {
        const bytes = crypto.getRandomValues(new Uint8Array(16));
        retryRequest = { session: sessionId, message, id: Array.from(bytes, n => n.toString(16).padStart(2, "0")).join("") };
      }
      const result = await fetchJson(`${API_BASE_URL}/api/assistant/chat`, {
        method: "POST", headers: { "Content-Type": "application/json" }, credentials: "same-origin",
        body: JSON.stringify({ message, session_id: sessionId, request_id: retryRequest.id, context: pageContext() }),
      });
      retryRequest = null;
      if (result.status_text) responseTexts = { ...responseTexts, ...result.status_text };
      if (result.job_id) {
        const accepted = result.reply || responseTexts.accepted;
        append("assistant", accepted);
        saveMessage("assistant", accepted);
        // Signed-in graph jobs report progress through the original conversation.
        // Keep the chat available for follow-up queries and stop requests.
        if (result.engine === "langgraph" && authenticated) {
          taskView?.refresh();
          status.textContent = "";
          return;
        }
        if (result.job_status === "scheduled" || result.job_status === "cancelled") {
          status.textContent = "";
          return;
        }
        const pending = { job_id: result.job_id, session_id: sessionId, texts: responseTexts, cursor: 0 };
        try { localStorage.setItem(pendingKey(), JSON.stringify(pending)); } catch { /* optional recovery */ }
        await followJob(pending);
        return;
      }
      let reply = result.reply || responseTexts.empty_reply;
      if (Array.isArray(result.actions) && result.actions.length) {
        const summaries = result.actions.map((action) => {
          if (action.confirmation_required) return action.summary || responseTexts.confirmation;
          if (!action.ok) return `${responseTexts.failed}${action.error || "unknown error"}`;
          if (Object.prototype.hasOwnProperty.call(action, "result")) {
            const rawPayload = JSON.stringify(action.result, null, 2);
            const payload = rawPayload.length > 5000 ? `${rawPayload.slice(0, 5000)}\n${responseTexts.truncated || "…"}` : rawPayload;
            return `${action.summary || responseTexts.completed}\n${payload}`;
          }
          return action.summary || responseTexts.completed;
        });
        reply = summaries.join("\n");
      }
      append("assistant", reply);
      saveMessage("assistant", reply);
      status.textContent = "";
    } catch (error) {
      const detail = error?.message || String(error);
      const failure = `${responseTexts.request_failed}${detail}`;
      append("assistant", failure);
      saveMessage("assistant", failure);
      status.classList.add("error");
      status.textContent = "请确认 OpenClaw Gateway 已启动并可用。";
    } finally {
      if (send) send.disabled = false;
      if (reset) reset.disabled = false;
      input.focus();
    }
  });
}

initOpenClawChat();
