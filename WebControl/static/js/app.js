/**
 * app.js — 主控逻辑
 *
 * 管理: 当前角度状态 / 按钮+滑块 UI / IK 输入 / BLE 通信 / 3D 视图同步
 *
 * 关键原则: BLE 按钮的事件监听最先注册，3D 初始化失败不影响连接功能
 */

import { BluetoothManager }   from "./bluetooth.js";
import { Kinematics }         from "./kinematics.js";
import { RobotVisualization } from "./visualization.js";
import { WaypointStore }      from "./waypoints.js";

(function () {
  "use strict";

  const btManager = new BluetoothManager();

  // ==================== 状态 ====================
  const state = {
    angles: [90, 30, 150, 120], // [As, Bs, Cs, Gs]
    connected: false,
  };

  const AXIS_NAMES = ["base", "upper", "lower", "gripper"];

  // 速度 (度/秒) — A轴加速, 其他适中
  const AXIS_SPEEDS = [120, 40, 40, 60];
  const CART_SPEED  = 100;  // mm/s (直角坐标)
  const PLANE_SPEED = 100;  // mm/s (平面内)

  let viz = null;

  // ---- 动画循环 & 输入跟踪 ----
  const heldButtons = {};   // { 'axis-0': 1|-1, ... }
  const heldKeys = new Set();
  const smoothAngles = [...state.angles]; // float, 用于轴按钮累加
  let animRunning = false;
  let lastFrameTime = 0;

  // 直角坐标/平面键盘移动用的浮点位置累加器 (关键: 不依赖 FK 每帧重置)
  let targetPos = null;  // {x, y, z} mm — 自由模式
  let targetST  = null;  // {s, t} mm    — 平面模式

  function resetTargetPos() { targetPos = null; targetST = null; }

  // 平面模式状态
  const planeState = {
    active: false,
    plane: null,
    elevDeg: 90,
    azDeg: 0,
  };
  let _planeDebounce = null;

  // 标记点 & 线路
  let waypoints = [];
  let routes = [];
  let wpCounter = 0;

  // 线路创建模式
  const routeBuilder = { active: false, editId: null, pointIds: [] };

  // 线路执行
  let routeRunning = false;
  let routeAbort = false;

  // ==================== 初始化 ====================
  window.addEventListener("DOMContentLoaded", () => {

    // --- 1. 先注册 BLE 按钮，不依赖 3D 视图 ---
    btManager.onConnectionChange(onConnectionChange);
    btManager.onStateUpdate(onBLEState);

    const btnConnect = document.getElementById("btn-connect");
    const btnDisconnect = document.getElementById("btn-disconnect");

    if (!navigator.bluetooth) {
      showBanner("此浏览器不支持 Web Bluetooth API，请使用 Chrome 或 Edge（桌面版）", true);
      btnConnect.disabled = true;
    }

    btnConnect.addEventListener("click", onConnectClick);
    btnDisconnect.addEventListener("click", () => btManager.disconnect());

    // --- 2. 四轴控制按钮 + 滑块 ---
    AXIS_NAMES.forEach((name, i) => {
      const slider = document.getElementById(`slider-${name}`);
      slider.addEventListener("input", () => {
        state.angles[i] = parseInt(slider.value, 10);
        smoothAngles[i] = state.angles[i];
        onAnglesChanged();
      });

      const btnPlus  = document.getElementById(`btn-${name}-plus`);
      const btnMinus = document.getElementById(`btn-${name}-minus`);

      const holdStart = (dir) => { heldButtons[`axis-${i}`] = dir; ensureAnimLoop(); };
      const holdEnd   = ()    => { delete heldButtons[`axis-${i}`]; };

      btnPlus.addEventListener("mousedown",  () => holdStart(1));
      btnPlus.addEventListener("mouseup",    holdEnd);
      btnPlus.addEventListener("mouseleave", holdEnd);
      btnPlus.addEventListener("touchstart", (e) => { e.preventDefault(); holdStart(1); });
      btnPlus.addEventListener("touchend",   holdEnd);

      btnMinus.addEventListener("mousedown",  () => holdStart(-1));
      btnMinus.addEventListener("mouseup",    holdEnd);
      btnMinus.addEventListener("mouseleave", holdEnd);
      btnMinus.addEventListener("touchstart", (e) => { e.preventDefault(); holdEnd(); holdStart(-1); });
      btnMinus.addEventListener("touchend",   holdEnd);
    });

    // IK 目标输入
    document.getElementById("btn-goto").addEventListener("click", onGoto);
    document.getElementById("btn-mark").addEventListener("click", onMarkWaypoint);

    // --- 平面模式按钮 ---
    document.getElementById("btn-plane-create").addEventListener("click", enterPlaneMode);
    document.getElementById("btn-plane-exit").addEventListener("click", exitPlaneMode);
    document.getElementById("plane-elev").addEventListener("input", (e) => {
      planeState.elevDeg = parseInt(e.target.value, 10);
      document.getElementById("plane-elev-val").textContent = planeState.elevDeg + "°";
      rebuildPlaneIfActive();
    });
    document.getElementById("plane-az").addEventListener("input", (e) => {
      planeState.azDeg = parseInt(e.target.value, 10);
      document.getElementById("plane-az-val").textContent = planeState.azDeg + "°";
      rebuildPlaneIfActive();
    });
    document.getElementById("btn-plane-preset-vr").addEventListener("click", () => {
      // 竖直径向平面: 法线水平、方位 = 当前底座方位 + 90°
      const curAz = -(state.angles[0] - 90) * (28 / 72);
      planeState.elevDeg = 0;
      planeState.azDeg = Math.round(curAz + 90);
      document.getElementById("plane-elev").value = planeState.elevDeg;
      document.getElementById("plane-az").value = planeState.azDeg;
      document.getElementById("plane-elev-val").textContent = planeState.elevDeg + "°";
      document.getElementById("plane-az-val").textContent = planeState.azDeg + "°";
      rebuildPlaneIfActive();
    });
    document.getElementById("btn-plane-preset-hz").addEventListener("click", () => {
      planeState.elevDeg = 90;
      planeState.azDeg = 0;
      document.getElementById("plane-elev").value = 90;
      document.getElementById("plane-az").value = 0;
      document.getElementById("plane-elev-val").textContent = "90°";
      document.getElementById("plane-az-val").textContent = "0°";
      rebuildPlaneIfActive();
    });

    // --- 线路管理按钮 ---
    document.getElementById("btn-route-new").addEventListener("click", () => startRouteBuilder());
    document.getElementById("btn-route-finish").addEventListener("click", finishRouteBuilder);
    document.getElementById("btn-route-cancel").addEventListener("click", cancelRouteBuilder);
    document.getElementById("btn-route-stop").addEventListener("click", stopRoute);

    // --- 3. 3D 视图初始化（失败不影响以上功能）---
    try {
      viz = new RobotVisualization("canvas-container");
      const idleFn = window.requestIdleCallback || ((cb) => setTimeout(cb, 300));
      idleFn(() => viz.buildReachableCloud());

      // 平面模式: canvas 点击 → 射线求交 → IK
      viz.getDomElement().addEventListener("click", onCanvasClick);
    } catch (e) {
      console.error("3D 视图初始化失败:", e);
      const container = document.getElementById("canvas-container");
      container.innerHTML =
        `<div style="color:#ff8888;padding:20px;font-size:13px">` +
        `⚠ 3D视图加载失败（可能是 Three.js CDN 未连接）<br>${e.message}</div>`;
    }

    // --- 4. 初始 UI ---
    syncUI();
    if (viz) viz.updateSkeleton(state.angles[0], state.angles[1], state.angles[2]);

    // 统一键盘输入
    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("keyup",   onKeyUp);
    window.addEventListener("blur",    () => heldKeys.clear()); // 窗口失焦清空

    // --- 5. 加载标记点和线路 ---
    loadWaypointsAndRoutes();
  });

  // ==================== 连接管理 ====================
  async function onConnectClick() {
    const btn = document.getElementById("btn-connect");
    btn.disabled = true;
    btn.textContent = "连接中...";
    try {
      await btManager.connect();
    } catch (e) {
      showBanner("连接失败: " + e.message, true);
      btn.disabled = false;
      btn.textContent = "连接";
    }
  }

  function onConnectionChange(connected) {
    state.connected = connected;
    const btn = document.getElementById("btn-connect");
    btn.disabled = connected;
    btn.textContent = "连接";
    document.getElementById("btn-disconnect").disabled = !connected;
    document.getElementById("conn-status").textContent = connected ? "已连接 ✓" : "未连接";
    document.getElementById("conn-status").className = connected ? "status-on" : "status-off";
  }

  // ==================== BLE 状态回调 ====================
  function onBLEState(anglesArr) {
    for (let i = 0; i < 4; i++) state.angles[i] = anglesArr[i];
    // 仅在无键盘/按钮输入时才同步 smoothAngles 并重置浮点累加器
    // 若正在按键，下一帧 IK 会覆盖 smoothAngles；贸然重置会打断连续位移
    if (!hasAnyInput()) {
      for (let i = 0; i < 4; i++) smoothAngles[i] = anglesArr[i];
      resetTargetPos();
    }
    syncUI();
    if (viz) viz.updateSkeleton(state.angles[0], state.angles[1], state.angles[2]);
  }

  // ==================== 动画循环 ( `  ) ====================

  function ensureAnimLoop() {
    if (animRunning) return;
    animRunning = true;
    lastFrameTime = performance.now();
    requestAnimationFrame(animTick);
  }

  function animTick(now) {
    const dt = Math.min(now - lastFrameTime, 50) / 1000; // cap 50ms
    lastFrameTime = now;
    let needApply = false;

    // 1. 轴按钮持续运动
    for (let i = 0; i < 4; i++) {
      const dir = heldButtons[`axis-${i}`];
      if (dir) {
        smoothAngles[i] += dir * AXIS_SPEEDS[i] * dt;
        needApply = true;
      }
    }

    // 2. 键盘移动 (直角坐标 / 平面)
    if (heldKeys.size > 0) {
      needApply = applyKeyboardMovement(dt) || needApply;
    }

    // 3. 应用变化
    if (needApply) {
      applySmooth();
    }

    // 4. 继续循环 or 停止
    if (hasAnyInput()) {
      requestAnimationFrame(animTick);
    } else {
      animRunning = false;
    }
  }

  function hasAnyInput() {
    return Object.keys(heldButtons).length > 0 || heldKeys.size > 0;
  }

  /** 键盘 → 直角坐标 / 平面移动; 返回 true 如果有输入方向 */
  function applyKeyboardMovement(dt) {
    const right = heldKeys.has("d") || heldKeys.has("arrowright");
    const left  = heldKeys.has("a") || heldKeys.has("arrowleft");
    const fwd   = heldKeys.has("w") || heldKeys.has("arrowup");
    const back  = heldKeys.has("s") || heldKeys.has("arrowdown");
    const up    = heldKeys.has("z") || heldKeys.has("e");
    const down  = heldKeys.has("x") || heldKeys.has("q");
    if (!right && !left && !fwd && !back && !up && !down) return false;

    if (planeState.active && planeState.plane) {
      // --- 平面模式: 累加 u/v 方向 ---
      if (!targetST) {
        const ep = Kinematics.forwardKinematics(smoothAngles[0], smoothAngles[1], smoothAngles[2]).endPos;
        const proj = Kinematics.projectToPlane(ep, planeState.plane);
        targetST = { s: proj.s, t: proj.t };
      }
      if (right) targetST.s += PLANE_SPEED * dt;
      if (left)  targetST.s -= PLANE_SPEED * dt;
      if (fwd)   targetST.t += PLANE_SPEED * dt;
      if (back)  targetST.t -= PLANE_SPEED * dt;
      const w = Kinematics.planeToWorld(targetST.s, targetST.t, planeState.plane);
      const ik = Kinematics.inverseKinematics(w.x, w.y, w.z);
      if (ik) { smoothAngles[0] = ik[0]; smoothAngles[1] = ik[1]; smoothAngles[2] = ik[2]; }
      return true;
    } else {
      // --- 自由直角坐标移动: 累加 targetPos (浮点!) ---
      if (!targetPos) {
        const ep = Kinematics.forwardKinematics(smoothAngles[0], smoothAngles[1], smoothAngles[2]).endPos;
        targetPos = { x: ep.x, y: ep.y, z: ep.z };
      }
      if (right) targetPos.x += CART_SPEED * dt;
      if (left)  targetPos.x -= CART_SPEED * dt;
      if (fwd)   targetPos.z -= CART_SPEED * dt;
      if (back)  targetPos.z += CART_SPEED * dt;
      if (up)    targetPos.y += CART_SPEED * dt;
      if (down)  targetPos.y -= CART_SPEED * dt;
      const ik = Kinematics.inverseKinematics(targetPos.x, targetPos.y, targetPos.z);
      if (ik) { smoothAngles[0] = ik[0]; smoothAngles[1] = ik[1]; smoothAngles[2] = ik[2]; }
      // 不可达时不回退 targetPos — 保留累加值直到下次可达
      return true;
    }
  }

  /** 将 smoothAngles 取整、验证后应用到 state，仅在有变化时更新 */
  function applySmooth() {
    const rounded = [Math.round(smoothAngles[0]), Math.round(smoothAngles[1]),
                     Math.round(smoothAngles[2]), Math.round(smoothAngles[3])];
    const validated = Kinematics.validateLimits(...rounded);
    // 回写 smooth，防止超限漂移
    for (let i = 0; i < 4; i++) {
      if (Math.round(smoothAngles[i]) !== validated[i]) smoothAngles[i] = validated[i];
    }
    const changed = validated.some((v, i) => v !== state.angles[i]);
    if (!changed) return;
    state.angles = validated;
    syncUI();
    const endPos = viz ? viz.updateSkeleton(state.angles[0], state.angles[1], state.angles[2]) : null;
    updateEndPosDisplay(endPos);
    sendAngles();
  }

  // ==================== 键盘事件 ====================

  const NAV_KEYS = new Set([
    "arrowup", "arrowdown", "arrowleft", "arrowright",
    "w", "a", "s", "d", "e", "q",
    "z",  // Z = 末端上升  (原 Shift, 已改)
    "x",  // X = 末端下降  (原 Ctrl, 已改)
    // 注: shift/ctrl 已移除，避免触发浏览器扩展报错
  ]);

  function onKeyDown(e) {
    const key = e.key.toLowerCase();
    if (!NAV_KEYS.has(key)) return;
    // 文字输入框中不拦截（数字坐标输入等），但 range 滑块可以拦截
    const tag = e.target.tagName;
    if (tag === "TEXTAREA") return;
    if (tag === "INPUT" && e.target.type !== "range") return;
    e.preventDefault();
    if (heldKeys.has(key)) return; // 防止 repeat
    heldKeys.add(key);
    ensureAnimLoop();
  }

  function onKeyUp(e) {
    const key = e.key.toLowerCase();
    heldKeys.delete(key);
  }

  function onAnglesChanged() {
    state.angles = Kinematics.validateLimits(...state.angles);
    for (let i = 0; i < 4; i++) smoothAngles[i] = state.angles[i];
    resetTargetPos(); // 外部修改角度时重置浮点累加器
    syncUI();
    const endPos = viz ? viz.updateSkeleton(state.angles[0], state.angles[1], state.angles[2]) : null;
    updateEndPosDisplay(endPos);
    sendAngles();
  }

  // ==================== IK 前往 ====================
  function onGoto() {
    const x = parseFloat(document.getElementById("ik-x").value);
    const y = parseFloat(document.getElementById("ik-y").value);
    const z = parseFloat(document.getElementById("ik-z").value);
    if (isNaN(x) || isNaN(y) || isNaN(z)) { showStatus("请输入有效坐标", true); return; }

    const result = Kinematics.inverseKinematics(x, y, z);
    if (!result) {
      showStatus("目标不可达！", true);
      if (viz) viz.hideTarget();
      return;
    }

    if (viz) viz.showTarget(x, y, z);
    state.angles[0] = result[0];
    state.angles[1] = result[1];
    state.angles[2] = result[2];
    onAnglesChanged();
    showStatus(`前往 (${x.toFixed(0)}, ${y.toFixed(0)}, ${z.toFixed(0)})`, false);
  }

  // ==================== UI 同步 ====================
  function syncUI() {
    AXIS_NAMES.forEach((name, i) => {
      const slider  = document.getElementById(`slider-${name}`);
      const display = document.getElementById(`val-${name}`);
      if (i === 2) {
        const cr = Kinematics.csRange(state.angles[1]);
        slider.min = cr.min;
        slider.max = cr.max;
      }
      slider.value = state.angles[i];
      display.textContent = state.angles[i] + "°";
    });
  }

  function updateEndPosDisplay(pos) {
    const el = document.getElementById("end-pos");
    if (el && pos) {
      el.textContent = `X=${pos.x.toFixed(1)}  Y=${pos.y.toFixed(1)}  Z=${pos.z.toFixed(1)} mm`;
    }
  }

  // 底部 IK 区状态文字
  function showStatus(msg, isError) {
    const el = document.getElementById("ik-status");
    if (el) {
      el.textContent = msg;
      el.style.color = isError ? "#ff6666" : "#88ff88";
    }
  }

  // 顶部醒目横幅（连接失败 / 不支持 BLE）
  function showBanner(msg, isError) {
    let banner = document.getElementById("app-banner");
    if (!banner) {
      banner = document.createElement("div");
      banner.id = "app-banner";
      banner.style.cssText =
        "position:fixed;top:0;left:0;right:0;padding:9px 14px;font-size:13px;" +
        "z-index:9999;display:flex;justify-content:space-between;align-items:center";
      const close = document.createElement("button");
      close.textContent = "✕";
      close.style.cssText = "background:none;border:none;color:inherit;cursor:pointer;font-size:15px;margin-left:12px";
      close.onclick = () => banner.remove();
      const text = document.createElement("span");
      banner.appendChild(text);
      banner.appendChild(close);
      document.body.prepend(banner);
    }
    banner.style.background = isError ? "#8b1a1a" : "#1a5c1a";
    banner.style.color = "#fff";
    banner.querySelector("span").textContent = msg;
  }

  // ==================== 平面模式 ====================

  function rebuildPlaneIfActive() {
    if (!planeState.active || !planeState.plane || !viz) return;
    clearTimeout(_planeDebounce);
    _planeDebounce = setTimeout(() => {
      planeState.plane = Kinematics.buildPlane(planeState.plane.anchor, planeState.elevDeg, planeState.azDeg);
      const reachMap = Kinematics.computePlaneReachMap(planeState.plane, 250, 8);
      viz.showPlane(planeState.plane, reachMap);
    }, 80);
  }

  function enterPlaneMode() {
    if (!viz) { showStatus("3D 视图未加载", true); return; }
    // 当前末端位置作为 anchor
    const endPos = Kinematics.forwardKinematics(state.angles[0], state.angles[1], state.angles[2]).endPos;
    planeState.plane = Kinematics.buildPlane(endPos, planeState.elevDeg, planeState.azDeg);
    planeState.active = true;

    // 计算并显示可达区域
    const reachMap = Kinematics.computePlaneReachMap(planeState.plane, 250, 8);
    viz.showPlane(planeState.plane, reachMap);
    viz.updatePlaneCursor(endPos);

    // UI 更新
    document.getElementById("btn-plane-create").textContent = "重建平面";
    document.getElementById("btn-plane-exit").disabled = false;
    document.getElementById("plane-status").textContent = "平面模式已激活 — 点击3D画布或方向键移动";
    document.getElementById("plane-status").style.color = "#88ff88";
    // 平面模式下禁用 OrbitControls 的右键平移，保留旋转
    viz.controls.enablePan = false;
  }

  function exitPlaneMode() {
    planeState.active = false;
    planeState.plane = null;
    if (viz) {
      viz.hidePlane();
      viz.controls.enablePan = true;
    }
    document.getElementById("btn-plane-create").textContent = "创建平面";
    document.getElementById("btn-plane-exit").disabled = true;
    document.getElementById("plane-status").textContent = "";
  }

  function onCanvasClick(e) {
    if (!viz) return;
    const rect = viz.getDomElement().getBoundingClientRect();
    const ndcX = ((e.clientX - rect.left) / rect.width) * 2 - 1;
    const ndcY = -((e.clientY - rect.top) / rect.height) * 2 + 1;

    // 1. 尝试拣选标记点
    const wpId = viz.raycastWaypoint(ndcX, ndcY);
    if (wpId) {
      if (routeBuilder.active) { addPointToRouteBuilder(wpId); }
      else { gotoWaypoint(wpId); }
      return;
    }
    // 2. 平面模式射线求交
    if (planeState.active) {
      const hit = viz.intersectPlane(ndcX, ndcY);
      if (hit) {
        const ik = Kinematics.inverseKinematics(hit.x, hit.y, hit.z);
        if (ik) {
          state.angles[0] = ik[0]; state.angles[1] = ik[1]; state.angles[2] = ik[2];
          onAnglesChanged();
          if (viz) viz.updatePlaneCursor(hit);
          showStatus(`移动到 (${hit.x.toFixed(0)}, ${hit.y.toFixed(0)}, ${hit.z.toFixed(0)})`, false);
        } else {
          showStatus("该点不可达", true);
        }
      }
    }
  }

  // ==================== 标记点管理 ====================

  function loadWaypointsAndRoutes() {
    waypoints = WaypointStore.loadWaypoints();
    routes = WaypointStore.loadRoutes();
    wpCounter = waypoints.reduce((max, w) => {
      const m = w.name.match(/^P(\d+)$/);
      return m ? Math.max(max, parseInt(m[1])) : max;
    }, 0);
    renderWaypointList();
    renderRouteList();
    if (viz) viz.showWaypoints(waypoints);
  }

  function onMarkWaypoint() {
    const endPos = viz
      ? viz.updateSkeleton(state.angles[0], state.angles[1], state.angles[2])
      : Kinematics.forwardKinematics(state.angles[0], state.angles[1], state.angles[2]).endPos;
    wpCounter++;
    const wp = {
      id: Date.now().toString(36) + Math.random().toString(36).slice(2, 6),
      name: "P" + wpCounter,
      x: Math.round(endPos.x * 10) / 10,
      y: Math.round(endPos.y * 10) / 10,
      z: Math.round(endPos.z * 10) / 10,
      angles: [...state.angles],
    };
    waypoints = WaypointStore.addWaypoint(wp);
    renderWaypointList();
    if (viz) viz.showWaypoints(waypoints);
    showStatus(`已标记 ${wp.name} (${wp.x.toFixed(0)}, ${wp.y.toFixed(0)}, ${wp.z.toFixed(0)})`, false);
  }

  function deleteWaypoint(id) {
    const result = WaypointStore.removeWaypoint(id);
    waypoints = result.waypoints;
    routes = result.routes;
    renderWaypointList();
    renderRouteList();
    if (viz) { viz.showWaypoints(waypoints); viz.hideRouteLine(); }
  }

  function gotoWaypoint(id) {
    const wp = waypoints.find(w => w.id === id);
    if (!wp) return;
    if (wp.angles) {
      for (let i = 0; i < 4; i++) state.angles[i] = wp.angles[i];
    } else {
      const ik = Kinematics.inverseKinematics(wp.x, wp.y, wp.z);
      if (!ik) { showStatus("该点不可达", true); return; }
      state.angles[0] = ik[0]; state.angles[1] = ik[1]; state.angles[2] = ik[2];
    }
    onAnglesChanged();
    if (viz) { viz.showTarget(wp.x, wp.y, wp.z); viz.highlightWaypoint(id); }
    showStatus(`前往 ${wp.name}`, false);
  }

  function renderWaypointList() {
    const container = document.getElementById("waypoint-list");
    const countEl = document.getElementById("wp-count");
    if (countEl) countEl.textContent = waypoints.length;
    if (!container) return;
    container.innerHTML = "";
    waypoints.forEach(wp => {
      const div = document.createElement("div");
      div.className = "wp-item";
      div.innerHTML =
        `<span class="wp-name" title="点击前往">${wp.name}</span>` +
        `<span class="wp-coords">(${wp.x.toFixed(0)}, ${wp.y.toFixed(0)}, ${wp.z.toFixed(0)})</span>` +
        `<button class="wp-del" title="删除">✕</button>`;
      div.querySelector(".wp-name").addEventListener("click", () => {
        if (routeBuilder.active) addPointToRouteBuilder(wp.id);
        else gotoWaypoint(wp.id);
      });
      div.querySelector(".wp-del").addEventListener("click", (e) => {
        e.stopPropagation();
        deleteWaypoint(wp.id);
      });
      container.appendChild(div);
    });
  }

  // ==================== 线路管理 ====================

  function startRouteBuilder(editId) {
    routeBuilder.active = true;
    routeBuilder.editId = editId || null;
    if (routeBuilder.editId) {
      const rt = routes.find(r => r.id === routeBuilder.editId);
      routeBuilder.pointIds = rt ? [...rt.pointIds] : [];
    } else {
      routeBuilder.pointIds = [];
    }
    document.getElementById("route-builder").style.display = "";
    document.getElementById("btn-route-new").disabled = true;
    renderRouteBuilderPts();
    updateRoutePreview();
  }

  function finishRouteBuilder() {
    if (routeBuilder.pointIds.length < 2) {
      showStatus("线路至少需要 2 个点", true); return;
    }
    if (routeBuilder.editId) {
      routes = WaypointStore.updateRoutePoints(routeBuilder.editId, routeBuilder.pointIds);
    } else {
      const name = "R" + (routes.length + 1);
      routes = WaypointStore.addRoute({
        id: Date.now().toString(36) + Math.random().toString(36).slice(2, 6),
        name,
        pointIds: [...routeBuilder.pointIds],
      });
    }
    exitRouteBuilder();
    renderRouteList();
  }

  function cancelRouteBuilder() { exitRouteBuilder(); }

  function exitRouteBuilder() {
    routeBuilder.active = false;
    routeBuilder.editId = null;
    routeBuilder.pointIds = [];
    document.getElementById("route-builder").style.display = "none";
    document.getElementById("btn-route-new").disabled = false;
    if (viz) viz.hideRouteLine();
  }

  function addPointToRouteBuilder(wpId) {
    if (!routeBuilder.active) return;
    routeBuilder.pointIds.push(wpId);
    renderRouteBuilderPts();
    updateRoutePreview();
  }

  function removePointFromBuilder(index) {
    routeBuilder.pointIds.splice(index, 1);
    renderRouteBuilderPts();
    updateRoutePreview();
  }

  function renderRouteBuilderPts() {
    const container = document.getElementById("route-builder-pts");
    if (!container) return;
    container.innerHTML = "";
    routeBuilder.pointIds.forEach((pid, i) => {
      const wp = waypoints.find(w => w.id === pid);
      const div = document.createElement("div");
      div.className = "rb-pt";
      div.innerHTML = `<span>${i + 1}. ${wp ? wp.name : "?"}</span><button class="rb-pt-del">✕</button>`;
      div.querySelector(".rb-pt-del").addEventListener("click", () => removePointFromBuilder(i));
      container.appendChild(div);
    });
  }

  function updateRoutePreview() {
    if (viz && routeBuilder.pointIds.length >= 2) {
      viz.showRouteLine(waypoints, routeBuilder.pointIds);
    } else if (viz) {
      viz.hideRouteLine();
    }
  }

  function deleteRoute(id) {
    routes = WaypointStore.removeRoute(id);
    renderRouteList();
    if (viz) viz.hideRouteLine();
  }

  async function runRoute(id) {
    const rt = routes.find(r => r.id === id);
    if (!rt || rt.pointIds.length === 0) return;
    routeRunning = true;
    routeAbort = false;
    document.getElementById("btn-route-stop").disabled = false;
    document.getElementById("btn-route-stop").style.display = "";
    document.getElementById("btn-route-new").disabled = true;
    if (viz) viz.showRouteLine(waypoints, rt.pointIds);

    for (let i = 0; i < rt.pointIds.length; i++) {
      if (routeAbort) break;
      const wp = waypoints.find(w => w.id === rt.pointIds[i]);
      if (!wp) continue;
      const fromAngles = [...state.angles];
      if (wp.angles) {
        for (let j = 0; j < 4; j++) state.angles[j] = wp.angles[j];
      } else {
        const ik = Kinematics.inverseKinematics(wp.x, wp.y, wp.z);
        if (!ik) continue;
        state.angles[0] = ik[0]; state.angles[1] = ik[1]; state.angles[2] = ik[2];
      }
      onAnglesChanged();
      if (viz) viz.highlightWaypoint(wp.id);
      showStatus(`线路运行: ${wp.name} (${i + 1}/${rt.pointIds.length})`, false);
      const maxDiff = Math.max(
        Math.abs(state.angles[0] - fromAngles[0]),
        Math.abs(state.angles[1] - fromAngles[1]),
        Math.abs(state.angles[2] - fromAngles[2]),
        Math.abs(state.angles[3] - fromAngles[3])
      );
      await sleep(maxDiff * 15 + 300);
    }
    routeRunning = false;
    document.getElementById("btn-route-stop").disabled = true;
    document.getElementById("btn-route-stop").style.display = "none";
    document.getElementById("btn-route-new").disabled = false;
    if (viz) viz.highlightWaypoint(null);
    if (!routeAbort) showStatus("线路运行完成", false);
  }

  function stopRoute() {
    routeAbort = true;
    showStatus("线路已停止", true);
  }

  function sleep(ms) { return new Promise(r => setTimeout(r, ms)); }

  function renderRouteList() {
    const container = document.getElementById("route-list");
    if (!container) return;
    container.innerHTML = "";
    routes.forEach(rt => {
      const div = document.createElement("div");
      div.className = "rt-item";
      const ptNames = rt.pointIds.map(pid => {
        const wp = waypoints.find(w => w.id === pid);
        return wp ? wp.name : "?";
      }).join(" → ");
      div.innerHTML =
        `<div class="rt-header">` +
          `<span class="rt-name">${rt.name}</span>` +
          `<span class="rt-info">${rt.pointIds.length}点</span>` +
        `</div>` +
        `<div class="rt-path">${ptNames || "空"}</div>` +
        `<div class="rt-actions">` +
          `<button class="rt-btn rt-run">运行</button>` +
          `<button class="rt-btn rt-edit">编辑</button>` +
          `<button class="rt-btn rt-del">删除</button>` +
        `</div>`;
      div.querySelector(".rt-run").addEventListener("click", () => runRoute(rt.id));
      div.querySelector(".rt-edit").addEventListener("click", () => startRouteBuilder(rt.id));
      div.querySelector(".rt-del").addEventListener("click", () => deleteRoute(rt.id));
      container.appendChild(div);
    });
  }

  // ==================== 发送角度到 BLE (队列最新值) ====================
  let _bleSending = false;
  let _bleNext = null;

  function sendAngles() {
    if (!state.connected) return;
    const snap = [...state.angles];
    if (_bleSending) { _bleNext = snap; return; }
    _doBleSend(snap);
  }

  async function _doBleSend(angles) {
    _bleSending = true;
    try { await btManager.sendAngles(angles); } catch (e) { console.warn("BLE:", e); }
    _bleSending = false;
    if (_bleNext) {
      const next = _bleNext;
      _bleNext = null;
      _doBleSend(next);
    }
  }

})();
