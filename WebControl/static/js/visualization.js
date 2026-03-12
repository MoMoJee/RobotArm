/**
 * visualization.js — Three.js 3D 骨架可视化 + 可达范围点云
 */

import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { Kinematics } from "./kinematics.js";

class RobotVisualization {
  constructor(containerId) {
    this.container = document.getElementById(containerId);
    this._initScene();
    this._initSkeleton();
    this._initGround();
    this._initAxes();
    this._animate = this._animate.bind(this);
    this._animate();
  }

  // ==================== 场景初始化 ====================
  _initScene() {
    const w = this.container.clientWidth;
    const h = this.container.clientHeight;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x1a1a2e);

    this.camera = new THREE.PerspectiveCamera(50, w / h, 1, 2000);
    this.camera.position.set(350, 300, 350);
    this.camera.lookAt(0, 80, 0);

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setSize(w, h);
    this.renderer.setPixelRatio(window.devicePixelRatio);
    this.container.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(0, 80, 0);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.1;

    // 灯光
    this.scene.add(new THREE.AmbientLight(0xffffff, 0.6));
    const dirLight = new THREE.DirectionalLight(0xffffff, 0.8);
    dirLight.position.set(200, 400, 300);
    this.scene.add(dirLight);

    // 响应窗口大小变化
    window.addEventListener("resize", () => {
      const w2 = this.container.clientWidth;
      const h2 = this.container.clientHeight;
      this.camera.aspect = w2 / h2;
      this.camera.updateProjectionMatrix();
      this.renderer.setSize(w2, h2);
    });
  }

  // ==================== 骨架线 ====================
  _initSkeleton() {
    // 5 个关节 → 4 段线段
    const positions = new Float32Array(5 * 3);
    this.skeletonGeom = new THREE.BufferGeometry();
    this.skeletonGeom.setAttribute("position", new THREE.BufferAttribute(positions, 3));

    const lineMat = new THREE.LineBasicMaterial({ color: 0x00ffcc, linewidth: 2 });
    this.skeletonLine = new THREE.Line(this.skeletonGeom, lineMat);
    this.scene.add(this.skeletonLine);

    // 关节球
    this.jointMeshes = [];
    const jointColors = [0x888888, 0xff6644, 0x44aaff, 0x44ff88, 0xffdd44];
    const jointSizes  = [6, 5, 5, 4, 3];
    for (let i = 0; i < 5; i++) {
      const geo = new THREE.SphereGeometry(jointSizes[i], 12, 12);
      const mat = new THREE.MeshStandardMaterial({ color: jointColors[i] });
      const mesh = new THREE.Mesh(geo, mat);
      this.scene.add(mesh);
      this.jointMeshes.push(mesh);
    }

    // 末端位置标签 (用 sprite)
    const canvas = document.createElement("canvas");
    canvas.width = 256;
    canvas.height = 64;
    this._labelCtx = canvas.getContext("2d");
    this._labelTexture = new THREE.CanvasTexture(canvas);
    const spriteMat = new THREE.SpriteMaterial({ map: this._labelTexture });
    this._labelSprite = new THREE.Sprite(spriteMat);
    this._labelSprite.scale.set(80, 20, 1);
    this.scene.add(this._labelSprite);
  }

  // ==================== 地面网格 ====================
  _initGround() {
    const gridHelper = new THREE.GridHelper(600, 30, 0x444466, 0x333355);
    this.scene.add(gridHelper);
  }

  // ==================== 坐标轴 ====================
  _initAxes() {
    const axes = new THREE.AxesHelper(120);
    this.scene.add(axes);
  }

  // ==================== 可达范围点云 ====================
  buildReachableCloud() {
    if (this.cloudMesh) {
      this.scene.remove(this.cloudMesh);
      this.cloudMesh.geometry.dispose();
    }

    const data = Kinematics.computeReachableCloud(5);
    const cloudGeom = new THREE.BufferGeometry();
    cloudGeom.setAttribute("position", new THREE.BufferAttribute(data, 3));

    const cloudMat = new THREE.PointsMaterial({
      color: 0xffcc44,
      size: 2,
      transparent: true,
      opacity: 0.15,
      depthWrite: false,
    });
    this.cloudMesh = new THREE.Points(cloudGeom, cloudMat);
    this.scene.add(this.cloudMesh);
  }

  // ==================== 更新骨架 ====================
  updateSkeleton(as, bs, cs) {
    const { joints, endPos } = Kinematics.forwardKinematics(as, bs, cs);

    const pos = this.skeletonGeom.attributes.position.array;
    for (let i = 0; i < 5; i++) {
      pos[i * 3 + 0] = joints[i].x;
      pos[i * 3 + 1] = joints[i].y;
      pos[i * 3 + 2] = joints[i].z;
      this.jointMeshes[i].position.set(joints[i].x, joints[i].y, joints[i].z);
    }
    this.skeletonGeom.attributes.position.needsUpdate = true;

    // 更新标签
    const ctx = this._labelCtx;
    ctx.clearRect(0, 0, 256, 64);
    ctx.fillStyle = "#ffffff";
    ctx.font = "16px monospace";
    ctx.fillText(
      `(${endPos.x.toFixed(0)}, ${endPos.y.toFixed(0)}, ${endPos.z.toFixed(0)})`,
      4, 22
    );
    this._labelTexture.needsUpdate = true;
    this._labelSprite.position.set(endPos.x, endPos.y + 20, endPos.z);

    return endPos;
  }

  // ==================== 添加目标标记 ====================
  showTarget(x, y, z) {
    if (!this._targetMesh) {
      const geo = new THREE.SphereGeometry(4, 8, 8);
      const mat = new THREE.MeshStandardMaterial({ color: 0xff0000, emissive: 0xff0000, emissiveIntensity: 0.5 });
      this._targetMesh = new THREE.Mesh(geo, mat);
      this.scene.add(this._targetMesh);
    }
    this._targetMesh.position.set(x, y, z);
    this._targetMesh.visible = true;
  }

  hideTarget() {
    if (this._targetMesh) this._targetMesh.visible = false;
  }

  // ==================== 平面模式 ====================

  /**
   * 显示切割平面 + 可达区域点
   * @param {object} plane — Kinematics.buildPlane 返回值
   * @param {Float32Array} reachMap — Kinematics.computePlaneReachMap 返回的 xyz 数组
   */
  showPlane(plane, reachMap) {
    this.hidePlane();

    // 半透明平面 (400x400 mm 方形)
    const planeSize = 400;
    const planeGeom = new THREE.PlaneGeometry(planeSize, planeSize);
    const planeMat = new THREE.MeshBasicMaterial({
      color: 0x4488ff,
      transparent: true,
      opacity: 0.12,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    this._planeMesh = new THREE.Mesh(planeGeom, planeMat);

    // 对齐平面: 默认 PlaneGeometry 法线 = +Z, 我们需要旋转到 plane.normal
    const defaultNormal = new THREE.Vector3(0, 0, 1);
    const targetNormal = new THREE.Vector3(plane.normal.x, plane.normal.y, plane.normal.z);
    const quat = new THREE.Quaternion().setFromUnitVectors(defaultNormal, targetNormal);
    this._planeMesh.quaternion.copy(quat);
    this._planeMesh.position.set(plane.anchor.x, plane.anchor.y, plane.anchor.z);
    this.scene.add(this._planeMesh);

    // 可达区域点
    if (reachMap.length > 0) {
      const reachGeom = new THREE.BufferGeometry();
      reachGeom.setAttribute("position", new THREE.BufferAttribute(reachMap, 3));
      const reachMat = new THREE.PointsMaterial({
        color: 0x44ff88,
        size: 3,
        transparent: true,
        opacity: 0.5,
        depthWrite: false,
      });
      this._planeReachPts = new THREE.Points(reachGeom, reachMat);
      this.scene.add(this._planeReachPts);
    }

    // 存储 THREE.Plane 用于 raycasting
    this._threePlane = new THREE.Plane(targetNormal,
      -(plane.anchor.x * plane.normal.x + plane.anchor.y * plane.normal.y + plane.anchor.z * plane.normal.z));

    // 平面光标
    if (!this._planeCursor) {
      const cGeo = new THREE.SphereGeometry(5, 10, 10);
      const cMat = new THREE.MeshStandardMaterial({ color: 0xff44ff, emissive: 0xff44ff, emissiveIntensity: 0.4 });
      this._planeCursor = new THREE.Mesh(cGeo, cMat);
      this.scene.add(this._planeCursor);
    }
    this._planeCursor.visible = false;
  }

  /**
   * 更新平面光标位置
   */
  updatePlaneCursor(worldPos) {
    if (!this._planeCursor) return;
    this._planeCursor.position.set(worldPos.x, worldPos.y, worldPos.z);
    this._planeCursor.visible = true;
  }

  hidePlaneCursor() {
    if (this._planeCursor) this._planeCursor.visible = false;
  }

  /**
   * 鼠标 NDC → 射线与平面交点 (世界坐标)
   * @param {number} ndcX — [-1, 1]
   * @param {number} ndcY — [-1, 1]
   * @returns {{x,y,z}|null}
   */
  intersectPlane(ndcX, ndcY) {
    if (!this._threePlane) return null;
    const raycaster = new THREE.Raycaster();
    raycaster.setFromCamera(new THREE.Vector2(ndcX, ndcY), this.camera);
    const intersect = new THREE.Vector3();
    const hit = raycaster.ray.intersectPlane(this._threePlane, intersect);
    return hit ? { x: intersect.x, y: intersect.y, z: intersect.z } : null;
  }

  /**
   * 清除平面相关元素
   */
  hidePlane() {
    if (this._planeMesh) {
      this.scene.remove(this._planeMesh);
      this._planeMesh.geometry.dispose();
      this._planeMesh.material.dispose();
      this._planeMesh = null;
    }
    if (this._planeReachPts) {
      this.scene.remove(this._planeReachPts);
      this._planeReachPts.geometry.dispose();
      this._planeReachPts.material.dispose();
      this._planeReachPts = null;
    }
    if (this._planeCursor) {
      this._planeCursor.visible = false;
    }
    this._threePlane = null;
  }

  /**
   * 获取 canvas DOM 元素 (app.js 用于绑定鼠标事件)
   */
  getDomElement() {
    return this.renderer.domElement;
  }

  // ==================== 标记点 ====================

  showWaypoints(waypoints) {
    this._clearWaypoints();
    this._wpMeshes = [];
    waypoints.forEach(wp => {
      const geo = new THREE.SphereGeometry(4, 8, 8);
      const mat = new THREE.MeshStandardMaterial({
        color: 0xff8800, emissive: 0xff6600, emissiveIntensity: 0.3
      });
      const mesh = new THREE.Mesh(geo, mat);
      mesh.position.set(wp.x, wp.y, wp.z);
      mesh.userData = { waypointId: wp.id };
      this.scene.add(mesh);
      this._wpMeshes.push(mesh);
    });
  }

  _clearWaypoints() {
    if (!this._wpMeshes) return;
    this._wpMeshes.forEach(m => {
      this.scene.remove(m);
      m.geometry.dispose();
      m.material.dispose();
    });
    this._wpMeshes = [];
  }

  highlightWaypoint(wpId) {
    if (!this._wpMeshes) return;
    this._wpMeshes.forEach(m => {
      m.material.emissiveIntensity = (m.userData.waypointId === wpId) ? 0.9 : 0.3;
    });
  }

  /**
   * 射线拣选标记点
   * @returns {string|null} waypointId
   */
  raycastWaypoint(ndcX, ndcY) {
    if (!this._wpMeshes || this._wpMeshes.length === 0) return null;
    const rc = new THREE.Raycaster();
    rc.setFromCamera(new THREE.Vector2(ndcX, ndcY), this.camera);
    const hits = rc.intersectObjects(this._wpMeshes);
    return hits.length > 0 ? hits[0].object.userData.waypointId : null;
  }

  // ==================== 线路可视化 ====================

  showRouteLine(waypoints, pointIds) {
    this.hideRouteLine();
    const ordered = pointIds.map(id => waypoints.find(w => w.id === id)).filter(Boolean);
    if (ordered.length < 2) return;
    const pts = ordered.map(w => new THREE.Vector3(w.x, w.y, w.z));
    const geom = new THREE.BufferGeometry().setFromPoints(pts);
    this._routeLine = new THREE.Line(geom, new THREE.LineBasicMaterial({ color: 0xff44aa, linewidth: 2 }));
    this.scene.add(this._routeLine);
  }

  hideRouteLine() {
    if (!this._routeLine) return;
    this.scene.remove(this._routeLine);
    this._routeLine.geometry.dispose();
    this._routeLine.material.dispose();
    this._routeLine = null;
  }

  // ==================== 渲染循环 ====================
  _animate() {
    requestAnimationFrame(this._animate);
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }
}

export { RobotVisualization };
