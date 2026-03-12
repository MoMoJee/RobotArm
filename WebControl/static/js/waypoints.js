/**
 * waypoints.js — 标记点 & 线路数据管理 (localStorage)
 */

const WP_KEY = "robotarm_waypoints";
const RT_KEY = "robotarm_routes";

function load(key) {
  try { return JSON.parse(localStorage.getItem(key)) || []; }
  catch { return []; }
}
function save(key, data) { localStorage.setItem(key, JSON.stringify(data)); }

const loadWaypoints = () => load(WP_KEY);
const saveWaypoints = (list) => save(WP_KEY, list);
const loadRoutes = () => load(RT_KEY);
const saveRoutes = (list) => save(RT_KEY, list);

function addWaypoint(wp) {
  const list = loadWaypoints();
  list.push(wp);
  saveWaypoints(list);
  return list;
}

/**
 * 删除标记点，同时清理所有引用该点的线路
 * 如果线路变空则一并删除
 */
function removeWaypoint(id) {
  const wps = loadWaypoints().filter(w => w.id !== id);
  saveWaypoints(wps);
  let rts = loadRoutes();
  let changed = false;
  rts = rts.map(r => {
    const filtered = r.pointIds.filter(pid => pid !== id);
    if (filtered.length !== r.pointIds.length) {
      changed = true;
      return { ...r, pointIds: filtered };
    }
    return r;
  }).filter(r => r.pointIds.length > 0);
  if (changed) saveRoutes(rts);
  return { waypoints: wps, routes: rts };
}

function addRoute(route) {
  const list = loadRoutes();
  list.push(route);
  saveRoutes(list);
  return list;
}

function removeRoute(id) {
  const list = loadRoutes().filter(r => r.id !== id);
  saveRoutes(list);
  return list;
}

function updateRoutePoints(id, pointIds) {
  const list = loadRoutes();
  const rt = list.find(r => r.id === id);
  if (rt) { rt.pointIds = pointIds; saveRoutes(list); }
  return list;
}

export const WaypointStore = {
  loadWaypoints, saveWaypoints, addWaypoint, removeWaypoint,
  loadRoutes, saveRoutes, addRoute, removeRoute, updateRoutePoints,
};
