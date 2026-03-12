/**
 * kinematics.js — 运动学计算 (FK / IK) + 限位验证 + 可达范围点云
 *
 * 坐标系：机械臂竖直摆放时，向上 Y，底座归中时夹爪指向 X 负方向，右手系 Z
 *
 * 连杆参数 (mm):
 *   肩高 65.5    大臂 135    小臂 145    夹爪偏移 X-60 Y-30
 *
 * 舵机角度约定 (与文档一致):
 *   As = A轴舵机角度,  az = (As - 90) * 28/72  (底座实际旋转角, 0 为正 X 负方向)
 *   Bs = B轴舵机角度
 *   Cs = C轴舵机角度
 */

const DEG = Math.PI / 180;

// 连杆常数
const SHOULDER_HEIGHT = 65.5;     // 肩关节离地高度 (mm)
const UPPER_ARM = 135;            // 大臂长
const LOWER_ARM = 145;            // 小臂长
const GRIP_OFFSET_R = 60;        // 夹爪前端水平偏移
const GRIP_OFFSET_Y = 30;        // 夹爪前端垂直偏移
const WRIST_OFFSET_R = 67;       // 腕部水平偏移 (文档中 +67)

// 限位常数
const AS_MIN = 0, AS_MAX = 180;
const BS_MIN = 14, BS_MAX = 91;
const GS_MIN = 104, GS_MAX = 147;

// C 轴上限表 — 来自 calibration_data.json（csMax 校准值更宽松，按 bs 升序）
// 注: bs=70 的 csMax=180 可能是测量异常点，如有问题可将其改为 165
const CS_MAX_TABLE = [
  { bs: 14, csMax: 180 },
  { bs: 20, csMax: 180 },
  { bs: 40, csMax: 180 },
  { bs: 60, csMax: 170 },
  { bs: 70, csMax: 180 },
  { bs: 90, csMax: 155 },
];

/**
 * C轴动态限位
 *   csMin = max(0, 140 - Bs)  — 来自 example 公式，比实测更宽松
 *   csMax = 校准表插值       — 实测值比公式更大
 */
function csRange(bs) {
  const lo = Math.max(0, 140 - bs);

  const t = CS_MAX_TABLE;
  const n = t.length;
  let hi;
  if (bs <= t[0].bs) {
    hi = t[0].csMax;
  } else if (bs >= t[n - 1].bs) {
    hi = t[n - 1].csMax;
  } else {
    hi = t[n - 1].csMax;
    for (let i = 0; i < n - 1; i++) {
      if (bs >= t[i].bs && bs <= t[i + 1].bs) {
        const f = (bs - t[i].bs) / (t[i + 1].bs - t[i].bs);
        hi = Math.round(t[i].csMax + f * (t[i + 1].csMax - t[i].csMax));
        break;
      }
    }
  }
  return { min: lo, max: hi };
}

/**
 * 夹紧到合法角度
 */
function validateLimits(as, bs, cs, gs) {
  as = clamp(as, AS_MIN, AS_MAX);
  bs = clamp(bs, BS_MIN, BS_MAX);
  const cr = csRange(bs);
  cs = clamp(cs, cr.min, cr.max);
  gs = clamp(gs, GS_MIN, GS_MAX);
  return [as, bs, cs, gs];
}

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

/**
 * 正运动学 — 给定舵机角度，返回各关节世界坐标 (mm)
 * @returns {{ joints: {x,y,z}[], endPos: {x,y,z} }}
 *   joints[0] = 底座原点
 *   joints[1] = 肩关节
 *   joints[2] = 肘关节
 *   joints[3] = 腕关节 (夹爪从动旋转轴)
 *   joints[4] = 夹爪尖端
 */
function forwardKinematics(as, bs, cs) {
  const azDeg = -(as - 90) * (28 / 72); // 底座实际旋转角 (deg), 取负使 As↑ → 右旋
  const azRad = azDeg * DEG;

  // — 在 XoY 平面内先算径向 r 和高度 y —
  const r_shoulder = 0;
  const y_shoulder = SHOULDER_HEIGHT;

  // 肘
  const elbowR = UPPER_ARM * Math.cos((111 - bs) * DEG);
  const elbowY = UPPER_ARM * Math.sin((111 - bs) * DEG);
  const r_elbow = r_shoulder + elbowR;
  const y_elbow = y_shoulder + elbowY;

  // 腕 (夹爪从动旋转轴)
  const wristR = LOWER_ARM * Math.sin((cs - 75.5) * DEG);
  const wristY = -LOWER_ARM * Math.cos((cs - 75.5) * DEG);
  const r_wrist = r_elbow + wristR;
  const y_wrist = y_elbow + wristY;

  // 夹爪尖端 (从动平行四边形保证水平)
  const r_tip = r_wrist + GRIP_OFFSET_R;
  const y_tip = y_wrist - GRIP_OFFSET_Y;

  // 径向 → 世界坐标 (绕 Y 轴旋转 azRad)
  const cosA = Math.cos(azRad);
  const sinA = Math.sin(azRad);

  const toWorld = (r, y) => ({
    x: cosA * r,
    y: y,
    z: sinA * r,
  });

  const joints = [
    { x: 0, y: 0, z: 0 },               // 底座
    toWorld(r_shoulder, y_shoulder),      // 肩
    toWorld(r_elbow, y_elbow),            // 肘
    toWorld(r_wrist, y_wrist),            // 腕
    toWorld(r_tip, y_tip),                // 夹爪尖
  ];

  return { joints, endPos: joints[4] };
}

/**
 * 逆运动学 — 给定目标 (夹爪尖端) 坐标 (mm)，返回舵机角度
 * @returns {number[]|null} [As, Bs, Cs] 或 null (不可达)
 */
function inverseKinematics(x, y, z) {
  // 1) 底座角 — 由 x, z 平面方位决定
  const rTotal = Math.sqrt(x * x + z * z);
  const azRad = Math.atan2(z, x);
  const azDeg = azRad / DEG;
  const as = 90 - azDeg * (72 / 28);
  if (as < AS_MIN || as > AS_MAX) return null;

  // 2) 腕关节 = 夹爪尖端减去夹爪偏移 (水平 60mm, 垂直 30mm)
  const rWrist = rTotal - GRIP_OFFSET_R;
  const yWrist = y + GRIP_OFFSET_Y;

  return _solveIK(as, rWrist, yWrist);
}

/**
 * 内部: 在径向平面 (r, y) 求 Bs, Cs
 */
function _solveIK(as, rWrist, yWrist) {
  const L1 = UPPER_ARM, L2 = LOWER_ARM, H = SHOULDER_HEIGHT;
  const dr = rWrist;
  const dy = yWrist - H;
  const dSq = dr * dr + dy * dy;
  const d = Math.sqrt(dSq);

  if (d > L1 + L2 || d < Math.abs(L1 - L2)) return null;

  // 用二连杆 IK
  // phi = atan2(dy, dr)  (肩→腕 方向角, 相对水平)
  const phi = Math.atan2(dy, dr);

  // alpha = 三角形 (肩, 肘, 腕) 中肩角
  const cosAlpha = (L1 * L1 + dSq - L2 * L2) / (2 * L1 * d);
  const alpha = Math.acos(clamp(cosAlpha, -1, 1));

  // θb = phi + alpha  (大臂与水平的夹角)  — "肘在上" 解
  const thetaB = phi + alpha;

  // gamma = 三角形肘角 (大臂-小臂夹角)
  const cosGamma = (L1 * L1 + L2 * L2 - dSq) / (2 * L1 * L2);
  const gamma = Math.acos(clamp(cosGamma, -1, 1));

  // 小臂指向角 = thetaB - (PI - gamma) = thetaB - PI + gamma
  const thetaC = thetaB - Math.PI + gamma;

  // 映射到舵机角度
  // FK 定义: θb_fk = (111 - Bs)°  →  Bs = 111 - thetaB/DEG
  const bs = 111 - thetaB / DEG;
  // FK 定义: 小臂方向角 θ_c = (Cs - 165.5)°  →  Cs = thetaC/DEG + 165.5
  const cs = 165.5 + thetaC / DEG;

  // 限位检查
  if (bs < BS_MIN || bs > BS_MAX) return null;
  const cr = csRange(Math.round(bs));
  if (cs < cr.min || cs > cr.max) return null;

  return [Math.round(clamp(as, AS_MIN, AS_MAX)),
          Math.round(clamp(bs, BS_MIN, BS_MAX)),
          Math.round(clamp(cs, cr.min, cr.max))];
}

/**
 * 计算可达范围点云 (用于 Three.js 显示)
 * @param {number} step — 采样步长 (度)
 * @returns {Float32Array} — xyz 交错数组
 */
function computeReachableCloud(step = 4) {
  const points = [];
  for (let as = AS_MIN; as <= AS_MAX; as += step) {
    for (let bs = BS_MIN; bs <= BS_MAX; bs += step) {
      const cr = csRange(bs);
      for (let cs = cr.min; cs <= cr.max; cs += step) {
        const { endPos } = forwardKinematics(as, bs, cs);
        points.push(endPos.x, endPos.y, endPos.z);
      }
    }
  }
  return new Float32Array(points);
}

// ==================== 平面运动模式 ====================

/**
 * 构建一个通过 anchor 点、法线由球坐标给定的平面
 * @param {{x,y,z}} anchor — 平面过此点 (通常是当前末端位置)
 * @param {number} elevDeg — 法线仰角 (0=水平, 90=竖直朝上)
 * @param {number} azDeg   — 法线方位角 (deg, 0=+X, 90=+Z) 
 * @returns {{ anchor, normal, u, v, d }}
 *   u, v 为平面内正交单位向量, d = -dot(normal, anchor)
 */
function buildPlane(anchor, elevDeg, azDeg) {
  const elRad = elevDeg * DEG;
  const azRad = azDeg * DEG;
  // 法线 (球坐标 → 直角)
  const nx = Math.cos(elRad) * Math.cos(azRad);
  const ny = Math.sin(elRad);
  const nz = Math.cos(elRad) * Math.sin(azRad);
  const normal = { x: nx, y: ny, z: nz };

  // 构造平面内两个正交基向量 u, v
  // 选择与 normal 不平行的辅助向量
  const aux = Math.abs(ny) < 0.9 ? { x: 0, y: 1, z: 0 } : { x: 1, y: 0, z: 0 };
  // u = normalize(aux × normal)
  let u = cross(aux, normal);
  u = normalize3(u);
  // v = normal × u
  let v = cross(normal, u);
  v = normalize3(v);

  const d = -(nx * anchor.x + ny * anchor.y + nz * anchor.z);
  return { anchor: { ...anchor }, normal, u, v, d };
}

function cross(a, b) {
  return {
    x: a.y * b.z - a.z * b.y,
    y: a.z * b.x - a.x * b.z,
    z: a.x * b.y - a.y * b.x,
  };
}

function normalize3(v) {
  const len = Math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z) || 1;
  return { x: v.x / len, y: v.y / len, z: v.z / len };
}

/**
 * 将世界坐标投影到平面局部坐标 (s, t)
 * s = dot(pt - anchor, u),  t = dot(pt - anchor, v)
 */
function projectToPlane(worldPt, plane) {
  const dx = worldPt.x - plane.anchor.x;
  const dy = worldPt.y - plane.anchor.y;
  const dz = worldPt.z - plane.anchor.z;
  return {
    s: dx * plane.u.x + dy * plane.u.y + dz * plane.u.z,
    t: dx * plane.v.x + dy * plane.v.y + dz * plane.v.z,
  };
}

/**
 * 平面局部坐标 (s, t) → 世界坐标
 */
function planeToWorld(s, t, plane) {
  return {
    x: plane.anchor.x + s * plane.u.x + t * plane.v.x,
    y: plane.anchor.y + s * plane.u.y + t * plane.v.y,
    z: plane.anchor.z + s * plane.u.z + t * plane.v.z,
  };
}

/**
 * 计算平面上可达区域网格
 * 在 anchor 周围 [-extent, +extent] 范围内采样，返回可达格点的世界坐标
 * @param {object} plane — buildPlane 返回的平面
 * @param {number} extent — 采样半径 (mm), 默认 250
 * @param {number} step — 采样步长 (mm), 默认 8
 * @returns {Float32Array} — xyz 交错数组 (可达点)
 */
function computePlaneReachMap(plane, extent = 250, step = 8) {
  const pts = [];
  for (let s = -extent; s <= extent; s += step) {
    for (let t = -extent; t <= extent; t += step) {
      const w = planeToWorld(s, t, plane);
      const ik = inverseKinematics(w.x, w.y, w.z);
      if (ik) {
        pts.push(w.x, w.y, w.z);
      }
    }
  }
  return new Float32Array(pts);
}

// 导出到全局
export const Kinematics = {
  forwardKinematics,
  inverseKinematics,
  validateLimits,
  csRange,
  computeReachableCloud,
  buildPlane,
  projectToPlane,
  planeToWorld,
  computePlaneReachMap,
  AS_MIN, AS_MAX, BS_MIN, BS_MAX, GS_MIN, GS_MAX,
};
