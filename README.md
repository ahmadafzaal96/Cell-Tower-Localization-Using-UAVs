# Multi-UAV RF-Based Cellular Tower Localization Simulator

This project implements an end-to-end **multi-UAV RF localization system** in simulation.

Three UAVs fly around an **unknown LTE/5G cell tower**, measure synthetic RF metrics (RSRP/RSRQ/RSSI), send them to a **FastAPI mission-control server**, and receive heading commands based on a **grid-search localization algorithm**. A web dashboard built with **Leaflet.js** visualizes the true tower, estimated tower, UAV positions, and localization error over time.

---

## ✨ Features

- **Realistic RF model**
  - COST-231 / free-space inspired path-loss with log-normal shadowing.
  - Synthetic LTE-like RSRP, RSRQ, RSSI generation.

- **Multi-UAV simulation**
  - 3 UAVs with positions in local ENU (x,y) coordinates.
  - Constant-speed motion (40 m/s) with heading computed toward the current tower estimate.
  - Automatic “mission complete” when all UAVs are within 20 m of each other.

- **Grid-search RF localization**
  - Brute-force search over a configurable 2D grid (default ±8 km, 0.4 km step).
  - Cost = sum of squared error between measured and modeled RSRP.
  - Exponential smoothing of the tower estimate to reduce jitter.

- **Mission-control web UI**
  - Interactive **Leaflet** map showing:
    - True tower (red marker)
    - Estimated tower (blue marker)
    - UAVs as coloured circle markers with labels
  - Live telemetry table
  - Localization error plot served from backend

---

## 📁 Project Structure

```
.
├── app.py
├── us_towers.csv
└── static/
    ├── index.html
    ├── style.css
    └── script.js
```

---

## 🚀 Getting Started

### 1. Install dependencies

```
pip install fastapi uvicorn matplotlib pydantic
```

### 2. Run the server

```
uvicorn app:app --reload
```

---

## 🔌 API Endpoints

- `GET /` — dashboard  
- `GET /api/state` — simulation state  
- `POST /api/control?command=start|pause|reset`  
- `GET /api/error_history`  
- `GET /api/plot_error`

---

## 🧠 Algorithms

### RF Model

Path-loss:

```
PL(d) = 32.44 + 20log10(f_MHz) + 20log10(d_km) + 20log10(d_km)
```

### Localization

```
J(x,y) = Σ (RSRP_meas - RSRP_model(d_i(x,y)))^2
```

### UAV Motion

- Heading = atan2(dx, dy)
- Speed = 40 m/s

---

## 🧪 Future Work

- Replace synthetic RF with SDR-based LTE measurements  
- Add more UAVs  
- Add realistic multipath and NLOS models  

---

## 👤 Author

**Afzaal Ahmad**
