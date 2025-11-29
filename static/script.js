// --- Map setup ----------------------------------------------------
let map = L.map("map", {
  zoomControl: true,
});

// Default center: Boston, will be recentered once we know the tower
map.setView([42.3588, -71.11], 12);

L.tileLayer("https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png", {
  maxZoom: 19,
  attribution:
    '&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> contributors',
}).addTo(map);

// Icons
const trueTowerIcon = L.divIcon({
  className: "",
  html: '<div class="tower-true-icon"></div>',
  iconSize: [18, 18],
  iconAnchor: [9, 9],
});

const estTowerIcon = L.divIcon({
  className: "",
  html: '<div class="tower-est-icon"></div>',
  iconSize: [16, 16],
  iconAnchor: [8, 8],
});

// UAV markers (circle markers with different colors)
const uavColors = ["#0ea5e9", "#22c55e", "#f97316"];

let towerTrueMarker = null;
let towerEstMarker = null;
let uavMarkers = {}; // id -> marker

// --- UI elements --------------------------------------------------
const btnStart = document.getElementById("btn-start");
const btnPause = document.getElementById("btn-pause");
const btnReset = document.getElementById("btn-reset");
const statusPill = document.getElementById("status-pill");

const simTimeEl = document.getElementById("sim-time");
const trueTowerEl = document.getElementById("true-tower");
const estTowerEl = document.getElementById("est-tower");
const posErrorEl = document.getElementById("pos-error");
const rfErrorEl = document.getElementById("rf-error");
const uavBodyEl = document.getElementById("uav-body");

// --- Control commands --------------------------------------------
async function sendCommand(cmd) {
  try {
    await fetch(`/api/control?command=${cmd}`, {
      method: "POST",
    });
  } catch (err) {
    console.error("Control error:", err);
  }
}

btnStart.onclick = () => sendCommand("start");
btnPause.onclick = () => sendCommand("pause");
btnReset.onclick = () => sendCommand("reset");

// --- State polling -----------------------------------------------
async function fetchState() {
  try {
    const res = await fetch("/api/state");
    if (!res.ok) return;
    const state = await res.json();
    updateUI(state);
  } catch (err) {
    console.error("State polling error:", err);
  }
}

setInterval(fetchState, 1000);

// --- UI Update ----------------------------------------------------
function updateUI(state) {
  // Status pill
  if (state.status === "running") {
    statusPill.textContent = "Running";
    statusPill.classList.remove("pill-paused");
    statusPill.classList.add("pill-running");
  } else {
    statusPill.textContent = "Paused";
    statusPill.classList.remove("pill-running");
    statusPill.classList.add("pill-paused");
  }

  // RF section
  simTimeEl.textContent = state.sim_time_s.toFixed(1);

  trueTowerEl.textContent = `${state.true_tower.lat.toFixed(
    6
  )}, ${state.true_tower.lon.toFixed(6)}`;

  if (state.estimated_tower) {
    estTowerEl.textContent = `${state.estimated_tower.lat.toFixed(
      6
    )}, ${state.estimated_tower.lon.toFixed(6)}`;
    posErrorEl.textContent = state.estimated_tower.pos_error_m.toFixed(1);
    rfErrorEl.textContent = state.estimated_tower.rf_fit_error.toFixed(3);
  } else {
    estTowerEl.textContent = "–";
    posErrorEl.textContent = "–";
    rfErrorEl.textContent = "–";
  }

  // Map: tower markers
  const tLat = state.true_tower.lat;
  const tLon = state.true_tower.lon;

  if (!towerTrueMarker) {
    towerTrueMarker = L.marker([tLat, tLon], { icon: trueTowerIcon })
      .addTo(map)
      .bindTooltip("TRUE TOWER", { permanent: true, direction: "top" });

    // Center map on tower initially
    map.setView([tLat, tLon], 13);
  } else {
    towerTrueMarker.setLatLng([tLat, tLon]);
  }

  if (state.estimated_tower) {
    const eLat = state.estimated_tower.lat;
    const eLon = state.estimated_tower.lon;
    if (!towerEstMarker) {
      towerEstMarker = L.marker([eLat, eLon], { icon: estTowerIcon })
        .addTo(map)
        .bindTooltip("ESTIMATE", { permanent: true, direction: "top" });
    } else {
      towerEstMarker.setLatLng([eLat, eLon]);
    }
  } else if (towerEstMarker) {
    map.removeLayer(towerEstMarker);
    towerEstMarker = null;
  }

  // UAV markers + table
  uavBodyEl.innerHTML = "";
  state.uavs.forEach((uav, idx) => {
    // markers
    let marker = uavMarkers[uav.id];
    if (!marker) {
      marker = L.circleMarker([uav.lat, uav.lon], {
        radius: 6,
        color: uavColors[idx % uavColors.length],
        weight: 1,
        fillColor: uavColors[idx % uavColors.length],
        fillOpacity: 1.0,
      })
        .addTo(map)
        .bindTooltip(uav.id, {
          permanent: true,
          direction: "top",
          className: "uav-label",
        });
      uavMarkers[uav.id] = marker;
    } else {
      marker.setLatLng([uav.lat, uav.lon]);
    }

    // table row
    const tr = document.createElement("tr");
    tr.innerHTML = `
      <td>${uav.id}</td>
      <td>${uav.lat.toFixed(5)}</td>
      <td>${uav.lon.toFixed(5)}</td>
      <td>${uav.alt_m.toFixed(0)}</td>
      <td>${uav.heading_deg.toFixed(1)}</td>
      <td>${uav.distance_km.toFixed(2)}</td>
      <td>${uav.rsrp_dbm.toFixed(1)}</td>
      <td>${uav.rsrq_db.toFixed(1)}</td>
      <td>${uav.rssi_dbm.toFixed(1)}</td>
      <td>${uav.reached ? "Yes" : "No"}</td>
    `;
    uavBodyEl.appendChild(tr);
  });
}

