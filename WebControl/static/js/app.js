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

(function () {
  "use strict";

  const btManager = new BluetoothManager();

  // ==================== 状态 ====================
  const state = {
    angles: [90, 30, 150, 120], // [As, Bs, Cs, Gs]
    connected: false,
  };

  const AXIS_NAMES = ["base", "upper", "lower", "gripper"];
  const STEP_SIZES = [2, 1, 1, 2];

  let viz = null;
  let btnInterval = null;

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
        onAnglesChanged();
      });

      const btnPlus  = document.getElementById(`btn-${name}-plus`);
      const btnMinus = document.getElementById(`btn-${name}-minus`);

      const startStep = (dir) => {
        doStep(i, dir);
        btnInterval = setInterval(() => doStep(i, dir), 60);
      };
      const stopStep = () => {
        if (btnInterval) { clearInterval(btnInterval); btnInterval = null; }
      };

      btnPlus.addEventListener("mousedown",  () => startStep(1));
      btnPlus.addEventListener("mouseup",    stopStep);
      btnPlus.addEventListener("mouseleave", stopStep);
      btnPlus.addEventListener("touchstart", (e) => { e.preventDefault(); startStep(1); });
      btnPlus.addEventListener("touchend",   stopStep);

      btnMinus.addEventListener("mousedown",  () => startStep(-1));
      btnMinus.addEventListener("mouseup",    stopStep);
      btnMinus.addEventListener("mouseleave", stopStep);
      btnMinus.addEventListener("touchstart", (e) => { e.preventDefault(); startStep(-1); });
      btnMinus.addEventListener("touchend",   stopStep);
    });

    // IK 目标输入
    document.getElementById("btn-goto").addEventListener("click", onGoto);

    // --- 3. 3D 视图初始化（失败不影响以上功能）---
    try {
      viz = new RobotVisualization("canvas-container");
      const idleFn = window.requestIdleCallback || ((cb) => setTimeout(cb, 300));
      idleFn(() => viz.buildReachableCloud());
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
    syncUI();
    if (viz) viz.updateSkeleton(state.angles[0], state.angles[1], state.angles[2]);
  }

  // ==================== 步进控制 ====================
  function doStep(axisIdx, dir) {
    state.angles[axisIdx] += dir * STEP_SIZES[axisIdx];
    state.angles = Kinematics.validateLimits(...state.angles);
    onAnglesChanged();
  }

  function onAnglesChanged() {
    state.angles = Kinematics.validateLimits(...state.angles);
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

  // ==================== 发送角度到 BLE ====================
  let sendPending = false;
  async function sendAngles() {
    if (!state.connected || sendPending) return;
    sendPending = true;
    try {
      await btManager.sendAngles(state.angles);
    } catch (e) {
      console.warn("BLE send error:", e);
    }
    sendPending = false;
  }

})();
