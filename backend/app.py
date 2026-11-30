"""FastAPI adapter for the C++ OpenMP simulation engine (JSON-lines IPC)."""

import asyncio
import json
import os
import subprocess
from pathlib import Path
from typing import Optional

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import HTMLResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

try:
    import psutil
except ImportError:
    psutil = None

ROOT = Path(__file__).resolve().parent.parent
DATA_NETWORK = ROOT / "data" / "manhattan_network.json"
FRONTEND = ROOT / "frontend"


class ConfigRequest(BaseModel):
    threads: Optional[int] = Field(default=None, ge=1, le=64)
    policy: Optional[str] = None
    vehicles: Optional[int] = Field(default=None, ge=1, le=10000)
    signal_mode: Optional[str] = None
    speed_multiplier: Optional[float] = Field(default=None, ge=0.1, le=10.0)


class ScenarioRequest(BaseModel):
    scenario: str


class BlockRoadRequest(BaseModel):
    edge_id: int
    blocked: bool


class EmergencyRequest(BaseModel):
    start_x: float = 0.0
    start_y: float = 0.0
    dest_x: float = 500.0
    dest_y: float = 500.0


class CompareRequest(BaseModel):
    scenario: str = "BASELINE"
    steps: int = Field(default=100, ge=1, le=1000)


class EngineBridge:
    """One persistent C++ engine process. Each stdin JSON line yields one stdout JSON line."""

    def __init__(self):
        self.process: Optional[asyncio.subprocess.Process] = None
        self.lock = asyncio.Lock()
        self.stderr_tail = ""

    def executable(self) -> Path:
        override = os.environ.get("TRAFFIC_ENGINE_EXE")
        candidates = [Path(override)] if override else []
        candidates += [ROOT / "build" / "Release" / "traffic_simulation.exe",
                      ROOT / "build" / "traffic_simulation.exe",
                      ROOT / "build" / "traffic_simulation"]
        for candidate in candidates:
            if candidate and candidate.is_file():
                return candidate.resolve()
        raise RuntimeError("C++ engine executable is missing. Build traffic_simulation and restart FastAPI.")

    async def start(self):
        exe = self.executable()
        args = [str(exe), "--engine-service", "--vehicles", "1200", "--threads", "8", "--network", str(DATA_NETWORK)]
        kwargs = {"cwd": str(exe.parent), "stdin": asyncio.subprocess.PIPE,
                  "stdout": asyncio.subprocess.PIPE, "stderr": asyncio.subprocess.PIPE,
                  "limit": 16 * 1024 * 1024}
        if os.name == "nt":
            kwargs["creationflags"] = subprocess.CREATE_NO_WINDOW
        self.process = await asyncio.create_subprocess_exec(*args, **kwargs)
        asyncio.create_task(self._drain_stderr())
        try:
            await self.request({"command": "snapshot"}, timeout=30)
        except Exception:
            await self.stop()
            raise RuntimeError("C++ engine service failed to start. Rebuild the C++ executable with the current source. " + self.stderr_tail)

    async def _drain_stderr(self):
        proc = self.process
        if not proc or not proc.stderr:
            return
        while True:
            line = await proc.stderr.readline()
            if not line:
                break
            self.stderr_tail = (self.stderr_tail + line.decode(errors="replace"))[-4000:]

    async def request(self, command: dict, timeout: float = 15.0) -> dict:
        async with self.lock:
            proc = self.process
            if not proc or proc.returncode is not None or not proc.stdin or not proc.stdout:
                raise RuntimeError("C++ simulation engine process is not running. " + self.stderr_tail)
            proc.stdin.write((json.dumps(command, separators=(",", ":")) + "\n").encode())
            await proc.stdin.drain()
            raw = await asyncio.wait_for(proc.stdout.readline(), timeout)
            if not raw:
                raise RuntimeError("C++ engine closed its output stream. " + self.stderr_tail)
            try:
                return json.loads(raw)
            except json.JSONDecodeError as error:
                raise RuntimeError(f"C++ engine returned invalid JSON: {raw[:250]!r}") from error

    async def stop(self):
        proc = self.process
        self.process = None
        if not proc:
            return
        if proc.returncode is None and proc.stdin:
            try:
                proc.stdin.write(b'{"command":"quit"}\n')
                await proc.stdin.drain()
            except (BrokenPipeError, ConnectionError):
                pass
        try:
            await asyncio.wait_for(proc.wait(), timeout=3)
        except asyncio.TimeoutError:
            proc.kill()
            await proc.wait()


app = FastAPI(title="Traffic Simulation Engine API", version="3.0.0")
app.add_middleware(CORSMiddleware, allow_origins=["http://127.0.0.1:5173", "http://localhost:5173"],
                   allow_credentials=False, allow_methods=["*"], allow_headers=["*"])
engine = EngineBridge()
runtime = {"is_running": False, "scenario": "BASELINE", "threads": 8,
           "policy": "CONGESTION_ADAPTIVE", "signal_mode": "ACTUATED_ADAPTIVE",
           "speed_multiplier": 1.0, "vehicles": 1200, "frame": {}}
tick_task: Optional[asyncio.Task] = None


async def refresh_frame(command: dict) -> dict:
    frame = await engine.request(command)
    runtime["frame"] = frame
    return frame


async def tick_engine():
    while True:
        try:
            if runtime["is_running"]:
                await refresh_frame({"command": "step", "dt": 0.1 * runtime["speed_multiplier"]})
            else:
                await refresh_frame({"command": "snapshot"})
        except asyncio.CancelledError:
            raise
        except Exception as error:
            runtime["frame"] = {"error": str(error), "step": 0, "vehicles": [], "edges": [], "signals": []}
            runtime["is_running"] = False
        await asyncio.sleep(0.04)


@app.on_event("startup")
async def startup():
    global tick_task
    await engine.start()
    await refresh_frame({"command": "configure", "threads": runtime["threads"],
                         "policy": runtime["policy"], "signal_mode": runtime["signal_mode"]})
    tick_task = asyncio.create_task(tick_engine())


@app.on_event("shutdown")
async def shutdown():
    if tick_task:
        tick_task.cancel()
        try:
            await tick_task
        except asyncio.CancelledError:
            pass
    await engine.stop()


def require_engine_frame() -> dict:
    frame = dict(runtime["frame"])
    frame["is_running"] = runtime["is_running"]
    frame["scenario"] = runtime["scenario"]
    if psutil:
        frame["cpu_core_pct"] = psutil.cpu_percent(interval=None, percpu=True)
    else:
        frame["cpu_core_pct"] = []
    return frame


@app.get("/api/status")
async def status():
    frame = require_engine_frame()
    return {"status": "online" if "error" not in frame else "engine_error",
            "engine": "C++17 OpenMP ParallelSimulationEngine", "is_running": runtime["is_running"],
            "threads": frame.get("threads", 0), "configured_threads": frame.get("configured_threads", runtime["threads"]),
            "policy": frame.get("policy", runtime["policy"]),
            "signal_mode": frame.get("signal_mode", runtime["signal_mode"]),
            "vehicles": frame.get("active_vehicles", 0), "total_vehicles": frame.get("vehicle_count", 0),
            "simulated_time": frame.get("simulated_time", 0.0),
            "step_count": frame.get("step", 0), "active_scenario": runtime["scenario"],
            "actual_worker_threads": frame.get("actual_worker_threads", 0),
            "vehicle_updates_per_second": frame.get("vehicle_updates_per_second", 0.0),
            "step_time_ms": frame.get("step_time_ms", 0.0),
            "load_imbalance": frame.get("load_imbalance", 0.0),
            "work_count_imbalance": frame.get("work_count_imbalance", 0.0),
            "worker_work_counts": frame.get("worker_work_counts", []),
            "engine_error": frame.get("error")}


@app.get("/api/network")
async def network():
    frame = require_engine_frame()
    return {"nodes": frame.get("nodes", []), "edges": frame.get("edges", []),
            "signals": frame.get("signals", []), "source": "data/manhattan_network.json"}


@app.get("/api/scenarios")
async def scenarios():
    return [
        {"id": "BASELINE", "name": "Weekday baseline"},
        {"id": "PEAK_HOUR", "name": "Peak hour"},
        {"id": "ACCIDENT", "name": "Road closure"},
        {"id": "EMERGENCY", "name": "Emergency response"},
        {"id": "ADAPTIVE_SIGNALS", "name": "Adaptive signals"},
    ]


@app.post("/api/simulation/start")
async def start_simulation():
    runtime["is_running"] = True
    return {"is_running": True}


@app.post("/api/simulation/pause")
async def pause_simulation():
    runtime["is_running"] = False
    return {"is_running": False}


@app.post("/api/simulation/reset")
async def reset_simulation():
    frame = await refresh_frame({"command": "reset", "scenario": runtime["scenario"], "vehicles": runtime["vehicles"]})
    return {"status": "reset", "simulated_time": frame.get("simulated_time", 0.0)}


@app.post("/api/simulation/config")
async def configure_simulation(request: ConfigRequest):
    values = request.dict(exclude_unset=True)
    if "policy" in values and values["policy"] not in {"STATIC", "DYNAMIC", "GUIDED", "CONGESTION_ADAPTIVE"}:
        raise HTTPException(422, "Unsupported OpenMP schedule")
    if "signal_mode" in values and values["signal_mode"] not in {"FIXED_TIME", "ACTUATED_ADAPTIVE", "MAX_PRESSURE"}:
        raise HTTPException(422, "Unsupported signal mode")
    vehicles = values.pop("vehicles", None)
    if vehicles is not None:
        runtime["vehicles"] = vehicles
        await refresh_frame({"command": "reset", "scenario": runtime["scenario"], "vehicles": vehicles})
    for key, value in values.items():
        runtime[key] = value
    frame = await refresh_frame({"command": "configure", "threads": runtime["threads"],
                                 "policy": runtime["policy"], "signal_mode": runtime["signal_mode"]})
    return {"status": "configured", "config": {key: runtime[key] for key in
            ("threads", "policy", "vehicles", "signal_mode", "speed_multiplier")},
            "configured_threads": frame.get("configured_threads"),
            "workers_in_last_step": frame.get("actual_worker_threads", 0)}


@app.post("/api/scenarios/select")
async def select_scenario(request: ScenarioRequest):
    if request.scenario not in {"BASELINE", "PEAK_HOUR", "ACCIDENT", "EMERGENCY", "ADAPTIVE_SIGNALS"}:
        raise HTTPException(422, "Unknown scenario")
    runtime["scenario"] = request.scenario
    if request.scenario == "PEAK_HOUR": runtime["vehicles"] = 2400
    elif request.scenario in {"ACCIDENT", "EMERGENCY"}: runtime["vehicles"] = 1500
    elif request.scenario == "BASELINE": runtime["vehicles"] = 1200
    frame = await refresh_frame({"command": "scenario", "scenario": runtime["scenario"],
                                 "vehicles": runtime["vehicles"]})
    if request.scenario == "ADAPTIVE_SIGNALS": runtime["signal_mode"] = "ACTUATED_ADAPTIVE"
    await refresh_frame({"command": "configure", "threads": runtime["threads"],
                         "policy": runtime["policy"], "signal_mode": runtime["signal_mode"]})
    return {"status": "ok", "selected": request.scenario, "vehicles": frame.get("vehicle_count", 0)}


@app.post("/api/incident/block_road")
async def block_road(request: BlockRoadRequest):
    edges = runtime["frame"].get("edges", [])
    if not any(edge["id"] == request.edge_id for edge in edges):
        raise HTTPException(404, "Road segment not found")
    frame = await refresh_frame({"command": "block_road", "edge_id": request.edge_id,
                                 "blocked": request.blocked})
    return {"edge_id": request.edge_id, "blocked": request.blocked,
            "engine_step": frame.get("step")}


@app.post("/api/incident/emergency")
async def dispatch_emergency(request: EmergencyRequest):
    before = runtime["frame"].get("vehicle_count", 0)
    frame = await refresh_frame({"command": "dispatch_emergency", "start_x": request.start_x,
        "start_y": request.start_y, "dest_x": request.dest_x, "dest_y": request.dest_y})
    if frame.get("vehicle_count", 0) <= before:
        raise HTTPException(422, "No emergency route was found between those network nodes.")
    return {"status": "dispatched", "vehicle_count": frame.get("vehicle_count"),
            "engine_step": frame.get("step")}


@app.post("/api/scenarios/compare")
async def compare_scenarios(request: CompareRequest):
    if request.scenario not in {"BASELINE", "PEAK_HOUR", "ACCIDENT", "EMERGENCY", "ADAPTIVE_SIGNALS"}:
        raise HTTPException(422, "Unknown scenario")
    result = await engine.request({"command": "compare", "scenario": request.scenario, "steps": request.steps}, timeout=120)
    if "results" not in result:
        raise HTTPException(502, "C++ engine comparison failed")
    return result


@app.websocket("/ws/simulation")
async def websocket_simulation(websocket: WebSocket):
    await websocket.accept()
    try:
        while True:
            await websocket.send_text(json.dumps(require_engine_frame(), separators=(",", ":")))
            await asyncio.sleep(0.04)
    except WebSocketDisconnect:
        return


FRONTEND_DIST = FRONTEND / "dist"


@app.get("/", response_class=HTMLResponse)
async def dashboard():
    index = FRONTEND_DIST / "index.html"
    if not index.is_file():
        return HTMLResponse("Run npm install and npm run build in frontend/ first.", status_code=503)
    return HTMLResponse(index.read_text(encoding="utf-8"))


if (FRONTEND_DIST / "assets").is_dir():
    app.mount("/assets", StaticFiles(directory=FRONTEND_DIST / "assets"), name="dashboard-assets")
if (FRONTEND_DIST / "favicon.svg").is_file():
    app.mount("/favicon.svg", StaticFiles(directory=FRONTEND_DIST), name="dashboard-favicon")
