import asyncio
import contextlib
import csv
import io
import logging
import math
import random
from pathlib import Path
from typing import List, Optional, Literal, Tuple

import matplotlib
matplotlib.use("Agg")  # headless backend for servers
import matplotlib.pyplot as plt
from fastapi import FastAPI, Query
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel
# ------------------------------------------------------------------
# Logging – to file only, overwrite every run
# ------------------------------------------------------------------

LOG_FILE = "simulation.log"
Path(LOG_FILE).unlink(missing_ok=True)

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s",
    handlers=[
        logging.FileHandler(LOG_FILE, mode="w", encoding="utf-8"),
    ],
    force=True,
)
logger = logging.getLogger("simulation")

# ------------------------------------------------------------------
# Helpers: geo <-> local ENU coordinates
# ------------------------------------------------------------------

EARTH_RADIUS_M = 6371000.0


def haversine_distance_km(lat1, lon1, lat2, lon2) -> float:
    """Great-circle distance in km."""
    rlat1 = math.radians(lat1)
    rlat2 = math.radians(lat2)
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)

    a = (
        math.sin(dlat / 2) ** 2
        + math.cos(rlat1) * math.cos(rlat2) * math.sin(dlon / 2) ** 2
    )
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
    return (EARTH_RADIUS_M * c) / 1000.0


def latlon_to_local_km(
    lat: float, lon: float, ref_lat: float, ref_lon: float
) -> Tuple[float, float]:
    """
    Very small-area approximation: x east, y north (km) relative to reference.
    """
    d_north = haversine_distance_km(ref_lat, ref_lon, lat, ref_lon)
    d_east = haversine_distance_km(ref_lat, ref_lon, ref_lat, lon)
    if lat < ref_lat:
        d_north *= -1
    if lon < ref_lon:
        d_east *= -1
    return d_east, d_north


def local_km_to_latlon(
    x_km: float, y_km: float, ref_lat: float, ref_lon: float
) -> Tuple[float, float]:
    """Inverse of latlon_to_local_km for small areas."""
    # north/south
    dlat = (y_km * 1000.0) / EARTH_RADIUS_M
    dlat_deg = math.degrees(dlat)
    lat = ref_lat + dlat_deg

    # east/west – adjust by cos(latitude)
    r = EARTH_RADIUS_M * math.cos(math.radians(ref_lat))
    dlon = (x_km * 1000.0) / r
    dlon_deg = math.degrees(dlon)
    lon = ref_lon + dlon_deg

    return lat, lon


# ------------------------------------------------------------------
# RF MODEL
# ------------------------------------------------------------------

def pathloss_db(d_km: float, freq_mhz: float = 1800.0) -> float:
    """
    Simple COST-231 / free-space inspired pathloss. Valid for d >= ~0.05 km.
    """
    d_km = max(d_km, 0.05)

    # FSPL ~ 32.44 + 20log(f_MHz) + 20log(d_km)
    pl_fs = 32.44 + 20 * math.log10(freq_mhz) + 20 * math.log10(d_km)

    # Extra loss factor for urban macro
    extra = 20.0 * math.log10(d_km)
    return pl_fs + extra


def simulate_rsrp_rsrq_rssi(
    d_km: float,
    tx_power_dbm: float = 46.0,
) -> Tuple[float, float, float]:
    """Generate synthetic LTE-like RSRP, RSRQ, RSSI."""
    pl = pathloss_db(d_km)
    shadow = random.gauss(0.0, 4.0)  # lognormal shadowing ~ 4 dB std

    rsrp = tx_power_dbm - pl + shadow

    # Assume RSSI about 10 dB above RSRP with some noise
    rssi = rsrp + 10.0 + random.gauss(0.0, 2.0)

    # RSRQ ~ -3 to -15 dB, worse further away
    rsrq = -3.0 - 6.0 * (d_km / 5.0) + random.gauss(0.0, 1.0)
    rsrq = max(min(rsrq, -3.0), -18.0)

    return rsrp, rsrq, rssi


# ------------------------------------------------------------------
# Data structures
# ------------------------------------------------------------------

class UAVMeasurement(BaseModel):
    id: str
    x_km: float
    y_km: float
    distance_km: float
    rsrp_dbm: float
    rsrq_db: float
    rssi_dbm: float


class UAVState(BaseModel):
    id: str
    lat: float
    lon: float
    alt_m: float
    heading_deg: float
    distance_km: float
    rsrp_dbm: float
    rsrq_db: float
    rssi_dbm: float
    reached: bool


class TowerState(BaseModel):
    lat: float
    lon: float


class EstimatedTowerState(BaseModel):
    lat: float
    lon: float
    pos_error_m: float
    rf_fit_error: float


class SimState(BaseModel):
    sim_time_s: float
    status: Literal["running", "paused"]
    true_tower: TowerState
    estimated_tower: Optional[EstimatedTowerState]
    uavs: List[UAVState]


class ErrorHistoryResponse(BaseModel):
    times: List[float]
    errors_m: List[float]


# ------------------------------------------------------------------
# Simulation engine
# ------------------------------------------------------------------

class UAV:
    def __init__(
        self,
        uav_id: str,
        x_km: float,
        y_km: float,
        alt_m: float,
        heading_deg: float,
    ):
        self.id = uav_id
        self.x_km = x_km
        self.y_km = y_km
        self.alt_m = alt_m
        self.heading_deg = heading_deg
        self.speed_mps = 40.0  # 40 m/s ~ 144 km/h
        self.reached_tower = False  # Will mean "hovering with others"

        # last RF readings
        self.distance_km = 0.0
        self.rsrp_dbm = 0.0
        self.rsrq_db = 0.0
        self.rssi_dbm = 0.0

    def update_position(self, dt: float, target_x_km: float, target_y_km: float):
        """
        Simple 'navigate towards target' kinematics.

        NOTE: The UAV never decides on its own to stop. Stopping / hovering is
        controlled by the SimulationEngine when all UAVs are co-located.
        """
        if self.reached_tower:
            # Keep hovering at current position
            return

        dx = target_x_km - self.x_km
        dy = target_y_km - self.y_km
        distance_km = math.sqrt(dx * dx + dy * dy)
        distance_m = distance_km * 1000.0

        # Desired heading
        desired_heading_rad = math.atan2(dx, dy)  # y = north, x = east
        desired_heading_deg = math.degrees(desired_heading_rad)
        if desired_heading_deg < 0:
            desired_heading_deg += 360.0

        # Distance we will move this tick
        distance_step_km = (self.speed_mps * dt) / 1000.0

        logger.info(
            "[SERVER -> %s] Heading command: %.1f°; step distance: %.1f m "
            "(current distance to target: %.1f m)",
            self.id,
            desired_heading_deg,
            distance_step_km * 1000.0,
            distance_m,
        )

        self.heading_deg = desired_heading_deg

        # Move towards target (no overshoot)
        move_ratio = min(1.0, distance_step_km / max(distance_km, 1e-6))
        self.x_km += dx * move_ratio
        self.y_km += dy * move_ratio


class SimulationEngine:
    def __init__(self):
        # true tower from OpenCellID or fallback
        tower_lat, tower_lon = self._load_tower_from_csv()
        self.true_tower_lat = tower_lat
        self.true_tower_lon = tower_lon

        logger.info(
            "Using TRUE tower from OpenCellID (or fallback): lat=%.6f, lon=%.6f",
            self.true_tower_lat,
            self.true_tower_lon,
        )

        self.dt = 1.0  # control tick in seconds
        self.running = False
        self.time_s = 0.0
        self.uavs: List[UAV] = []

        self.estimated_x_km: Optional[float] = None
        self.estimated_y_km: Optional[float] = None
        self.last_rf_fit_error: float = 0.0

        # (time_s, localization_error_m)
        self.error_history: List[Tuple[float, float]] = []

        self.reset()

    # -------------------- tower loading -------------------------

    def _load_tower_from_csv(self) -> Tuple[float, float]:
        """
        Try to load a tower from us_towers.csv (OpenCellID-like).
        If anything fails, use a hard-coded tower near Boston.
        """
        csv_path = Path("us_towers.csv")
        if not csv_path.exists():
            return 42.3588, -71.11  # fallback

        with csv_path.open("r", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            for row in reader:
                try:
                    lat = float(row.get("lat"))
                    lon = float(row.get("lon"))
                    # quick sanity bounds for US
                    if 18.0 <= lat <= 50.0 and -170.0 <= lon <= -50.0:
                        return lat, lon
                except Exception:
                    continue

        # fallback again
        return 42.3588, -71.11

    # -------------------- lifecycle ----------------------------

    def reset(self):
        self.running = False
        self.time_s = 0.0
        self.estimated_x_km = None
        self.estimated_y_km = None
        self.last_rf_fit_error = 0.0
        self.error_history = []

        # Re-seed RNG for per-run randomness
        random.seed()

        # Create 3 UAVs at different distances and headings (local ENU km)
        self.uavs = []
        configs = [
            ("UAV_1", -4.0, -1.0, 150.0),
            ("UAV_2", 3.0, 3.0, 160.0),
            ("UAV_3", 2.0, -3.0, 140.0),
        ]
        for uid, x, y, alt in configs:
            heading = random.uniform(0, 360)
            uav = UAV(uid, x, y, alt, heading)
            self.uavs.append(uav)
            logger.info(
                "INIT %s: pos_local=(%.2f km, %.2f km), alt=%.1f m, heading=%.1f°",
                uid,
                x,
                y,
                alt,
                heading,
            )

        logger.info("===== SIMULATION RESET =====")

    def start(self):
        if not self.running:
            self.running = True
            logger.info("===== SIMULATION STARTED =====")

    def pause(self):
        if self.running:
            self.running = False
            logger.info("===== SIMULATION PAUSED =====")

    # -------------------- RF + localization ---------------------

    def _collect_measurements(self) -> List[UAVMeasurement]:
        meas: List[UAVMeasurement] = []
        for uav in self.uavs:
            dx = uav.x_km
            dy = uav.y_km
            d_km = math.sqrt(dx * dx + dy * dy)
            rsrp, rsrq, rssi = simulate_rsrp_rsrq_rssi(d_km)

            uav.distance_km = d_km
            uav.rsrp_dbm = rsrp
            uav.rsrq_db = rsrq
            uav.rssi_dbm = rssi

            logger.info(
                "[UAV -> SERVER] Measurement from %s: pos_local=(%.2f km, %.2f km), "
                "d_true=%.2f km, RSRP=%.1f dBm, RSRQ=%.1f dB, RSSI=%.1f dBm",
                uav.id,
                dx,
                dy,
                d_km,
                rsrp,
                rsrq,
                rssi,
            )

            meas.append(
                UAVMeasurement(
                    id=uav.id,
                    x_km=dx,
                    y_km=dy,
                    distance_km=d_km,
                    rsrp_dbm=rsrp,
                    rsrq_db=rsrq,
                    rssi_dbm=rssi,
                )
            )

        return meas

    def _rssp_cost(self, x_km: float, y_km: float, meas: List[UAVMeasurement]) -> float:
        """Cost = sum of squared difference between measured and model RSRP."""
        cost = 0.0
        for m in meas:
            dx = m.x_km - x_km
            dy = m.y_km - y_km
            d_km = math.sqrt(dx * dx + dy * dy)
            model_rsrp, _, _ = simulate_rsrp_rsrq_rssi(d_km)
            diff = m.rsrp_dbm - model_rsrp
            cost += diff * diff
        return cost

    def _run_localization(self, meas: List[UAVMeasurement]):
        """Grid-search localization + exponential smoothing."""
        if not meas:
            return

        search_radius_km = 8.0
        step_km = 0.4

        best_cost = float("inf")
        best_x = 0.0
        best_y = 0.0

        x = -search_radius_km
        while x <= search_radius_km:
            y = -search_radius_km
            while y <= search_radius_km:
                c = self._rssp_cost(x, y, meas)
                if c < best_cost:
                    best_cost = c
                    best_x = x
                    best_y = y
                y += step_km
            x += step_km

        # exponential smoothing in local coordinates
        alpha = 0.4
        if self.estimated_x_km is None:
            self.estimated_x_km = best_x
            self.estimated_y_km = best_y
        else:
            self.estimated_x_km = alpha * best_x + (1 - alpha) * self.estimated_x_km
            self.estimated_y_km = alpha * best_y + (1 - alpha) * self.estimated_y_km

        self.last_rf_fit_error = best_cost

        # Localization error relative to TRUE tower at (0, 0) in local frame
        pos_err_m = math.sqrt(
            self.estimated_x_km ** 2 + self.estimated_y_km ** 2
        ) * 1000.0

        # Store for plotting
        self.error_history.append((self.time_s, pos_err_m))

        logger.info("SERVER LOCALIZATION RESULT:")
        logger.info("  Raw estimate local      : (%.2f km, %.2f km)", best_x, best_y)
        logger.info(
            "  Smoothed estimate local : (%.2f km, %.2f km)",
            self.estimated_x_km,
            self.estimated_y_km,
        )
        logger.info("  True tower (local)      : (0.00 km, 0.00 km)")
        logger.info("  Position error          : %.1f m", pos_err_m)
        logger.info("  Internal RSRP-fit error : %.3f", best_cost)

    # -------------------- UAV co-location / stop condition -----

    def _uavs_co_located(self, radius_m: float = 20.0) -> bool:
        """
        Returns True if all UAVs are within `radius_m` of each other in the local plane.
        Implements the "hovering above each other" convergence condition.
        """
        if len(self.uavs) < 2:
            return False

        max_dist_km = 0.0
        for i in range(len(self.uavs)):
            for j in range(i + 1, len(self.uavs)):
                dx = self.uavs[i].x_km - self.uavs[j].x_km
                dy = self.uavs[i].y_km - self.uavs[j].y_km
                d_km = math.sqrt(dx * dx + dy * dy)
                if d_km > max_dist_km:
                    max_dist_km = d_km

        max_dist_m = max_dist_km * 1000.0
        return max_dist_m <= radius_m

    # -------------------- main step -----------------------------

    def step(self):
        if not self.running:
            return

        self.time_s += self.dt
        logger.info("----- T=%.1f s: CONTROL TICK -----", self.time_s)

        # Decide what all UAVs are navigating towards
        if self.estimated_x_km is None:
            target_x = 0.0
            target_y = 0.0
            logger.info(
                "SERVER -> ALL UAVs: navigate towards TRUE tower at (0.00 km, 0.00 km)"
            )
        else:
            target_x = self.estimated_x_km
            target_y = self.estimated_y_km
            logger.info(
                "SERVER -> ALL UAVs: navigate towards ESTIMATED tower at (%.2f km, %.2f km)",
                target_x,
                target_y,
            )

        # Move UAVs
        for uav in self.uavs:
            uav.update_position(self.dt, target_x, target_y)

        # Collect RF measurements
        meas = self._collect_measurements()

        # Run localization every 3 seconds
        if int(self.time_s) % 3 == 0:
            self._run_localization(meas)

        # NEW stop condition: UAVs are co-located (hovering above each other)
        if self._uavs_co_located(radius_m=20.0):
            for u in self.uavs:
                u.reached_tower = True
                u.speed_mps = 0.0
            self.running = False
            logger.info(
                "===== ALL UAVs ARE CO-LOCATED (within 20 m). SIMULATION STOPPED. ====="
            )

    # -------------------- expose state to API -------------------

    def get_state(self) -> SimState:
        tower = TowerState(lat=self.true_tower_lat, lon=self.true_tower_lon)

        est_state: Optional[EstimatedTowerState] = None
        if self.estimated_x_km is not None:
            est_lat, est_lon = local_km_to_latlon(
                self.estimated_x_km,
                self.estimated_y_km,
                self.true_tower_lat,
                self.true_tower_lon,
            )
            pos_err_m = math.sqrt(
                self.estimated_x_km ** 2 + self.estimated_y_km ** 2
            ) * 1000.0
            est_state = EstimatedTowerState(
                lat=est_lat,
                lon=est_lon,
                pos_error_m=pos_err_m,
                rf_fit_error=self.last_rf_fit_error,
            )

        uavs_state: List[UAVState] = []
        for uav in self.uavs:
            lat, lon = local_km_to_latlon(
                uav.x_km,
                uav.y_km,
                self.true_tower_lat,
                self.true_tower_lon,
            )
            uavs_state.append(
                UAVState(
                    id=uav.id,
                    lat=lat,
                    lon=lon,
                    alt_m=uav.alt_m,
                    heading_deg=uav.heading_deg,
                    distance_km=uav.distance_km,
                    rsrp_dbm=uav.rsrp_dbm,
                    rsrq_db=uav.rsrq_db,
                    rssi_dbm=uav.rssi_dbm,
                    reached=uav.reached_tower,
                )
            )

        return SimState(
            sim_time_s=self.time_s,
            status="running" if self.running else "paused",
            true_tower=tower,
            estimated_tower=est_state,
            uavs=uavs_state,
        )

    def get_error_history(self) -> ErrorHistoryResponse:
        times = [t for t, _ in self.error_history]
        errors = [e for _, e in self.error_history]
        return ErrorHistoryResponse(times=times, errors_m=errors)


# ------------------------------------------------------------------
# FastAPI app + background loop
# ------------------------------------------------------------------

app = FastAPI(title="RF Multi-UAV Localization Simulator")

# mount static folder (index.html, css, js, icons)
static_dir = Path(__file__).parent / "static"
static_dir.mkdir(exist_ok=True)
app.mount("/static", StaticFiles(directory=str(static_dir)), name="static")


@app.on_event("startup")
async def _startup():
    engine = SimulationEngine()
    app.state.engine = engine

    async def _loop():
        while True:
            try:
                engine.step()
            except Exception as e:
                logger.exception("Error in simulation loop: %s", e)
            await asyncio.sleep(engine.dt)

    app.state.loop_task = asyncio.create_task(_loop())


@app.on_event("shutdown")
async def _shutdown():
    task: asyncio.Task = app.state.loop_task
    task.cancel()
    with contextlib.suppress(asyncio.CancelledError):
        await task


# ------------------------------------------------------------------
# API endpoints
# ------------------------------------------------------------------

@app.get("/api/state", response_model=SimState)
async def get_state():
    engine: SimulationEngine = app.state.engine
    return engine.get_state()


@app.post("/api/control")
async def control(
    command: Literal["start", "pause", "reset"] = Query(
        ..., description="start | pause | reset"
    ),
):
    """
    Control endpoint – expects a query parameter:
      /api/control?command=start (or pause/reset)
    """
    engine: SimulationEngine = app.state.engine
    if command == "start":
        engine.start()
    elif command == "pause":
        engine.pause()
    elif command == "reset":
        engine.reset()

    return JSONResponse({"status": engine.get_state().status})


@app.get("/api/error_history", response_model=ErrorHistoryResponse)
async def api_error_history():
    engine: SimulationEngine = app.state.engine
    return engine.get_error_history()


@app.get("/api/plot_error")
async def api_plot_error():
    """
    Returns a PNG plot of localization error vs time.
    """
    engine: SimulationEngine = app.state.engine
    times = [t for t, _ in engine.error_history]
    errs = [e for _, e in engine.error_history]

    fig, ax = plt.subplots(figsize=(6, 4))
    if times:
        ax.plot(times, errs, marker="o", linestyle="-")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Localization error (m)")
    ax.set_title("Localization Error vs Time")
    ax.grid(True)

    buf = io.BytesIO()
    fig.tight_layout()
    fig.savefig(buf, format="png")
    plt.close(fig)
    buf.seek(0)

    return Response(content=buf.getvalue(), media_type="image/png")


@app.get("/")
async def root():
    return FileResponse(static_dir / "index.html")

