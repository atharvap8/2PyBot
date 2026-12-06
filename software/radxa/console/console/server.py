"""
server.py — the console. One HTTP/WS API, two clients: the browser GUI
that runs on the Radxa's own hotspot, and the Android app.

Everything the app needs is here; the GUI is just the first consumer.
"""
import asyncio, json, os
import copy
import hashlib
from typing import Optional

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException, Request
from fastapi.responses import FileResponse, Response, JSONResponse, RedirectResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from .config import HTTP_PORT, SNAPSHOT_PATH, SYSMAP_PORT
from .readiness import HOTSPOT_ADDRESS, publish_ready, readiness
from .serial_link import link
from .tof import tof
from . import camera, stream
from .calibration import Calibration
from . import calibration_api
from . import vision
from .object_detection import ObjectDetector
from .firmware import FirmwareManager
from .autonomy import Autonomy
from .deployment_status import STATE_DIR as DEPLOY_STATE, RUN_DIR as DEPLOY_RUN, indicator, read as deployment_read

UI_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ui")

app = FastAPI(title="2PyBot Console", version="2.0")


def calibration_frame():
    image, metadata = vision.snapshot_frame(SNAPSHOT_PATH)
    if image:
        metadata["tof_pair"] = vision.nearest_depth(tof.history, metadata)
    return image, metadata


def calibration_metadata():
    return {"device": camera.CAMERA_DEV, "stream": stream.streamer.status(),
            "telemetry": copy.deepcopy(link.tel), "debug": dict(link.debug),
            "tof": tof.status(link), "payload_pose": "commanded joint state is not in telemetry"}


calibration = Calibration(calibration_frame, calibration_metadata)
calibration_api.register(app, calibration)


def active_intrinsics():
    try:
        identifier = json.loads((calibration.directory / "active.json").read_text())["id"]
        return json.loads((calibration.folder(identifier) / "intrinsics.json").read_text())
    except (OSError, ValueError, KeyError):
        return None


detector = ObjectDetector(calibration_frame, active_intrinsics)


def firmware_snapshot():
    files={}
    active=calibration.directory/"active.json"
    if active.is_file():
        files[str(active)]=hashlib.sha256(active.read_bytes()).hexdigest()
        identifier=json.loads(active.read_text())["id"]
        intrinsics=calibration.folder(identifier)/"intrinsics.json"
        files[str(intrinsics)]=hashlib.sha256(intrinsics.read_bytes()).hexdigest()
    native=camera.native_camera.status() or {}
    return {"params":link.params_list(),"derived":dict(link.derived),"debug":dict(link.debug),"telemetry":copy.deepcopy(link.tel),
            "camera_profile":native.get("colour_profile"),"calibration":files}


firmware=FirmwareManager(link,firmware_snapshot,host_ready=lambda:host_ready().get("ready",False))
autonomy=Autonomy(link,lambda:tof.status(link),firmware.blocked)


def require_loopback(request):
    if not request.client or request.client.host not in ("127.0.0.1","::1"):
        raise HTTPException(403,"Deployment control is local to the bot")


class DeploymentLock(BaseModel):
    token: str
    commit: str


class DeploymentToken(BaseModel):
    token: str


class DeploymentBuild(BaseModel):
    token: str
    build_id: str


class DeploymentLed(BaseModel):
    phase: int
    progress: int
    ttl_ms: int=1500


@app.get("/api/deployment/status")
def deployment_status():
    return {"protocol":1,"progress":deployment_read(DEPLOY_STATE/"progress.json",{}),
        "applied":deployment_read(DEPLOY_STATE/"state.json",{}),
        "indicator":indicator(DEPLOY_STATE,DEPLOY_RUN,firmware.root),
        "maintenance":firmware.blocked(),"deployment_maintenance":bool(firmware.deployment_hold()),"firmware":firmware.status()}


@app.post("/api/internal/deployment/lock")
async def deployment_lock(body:DeploymentLock,request:Request):
    require_loopback(request)
    try:
        hold=await firmware.acquire_deployment(body.token,body.commit)
        return {"locked":True,"token":hold["token"],"commit":hold["commit"]}
    except ValueError as error:raise HTTPException(409,str(error)) from error


@app.post("/api/internal/deployment/release")
async def deployment_release(body:DeploymentToken,request:Request):
    require_loopback(request)
    try:await firmware.release_deployment(body.token);return {"released":True}
    except ValueError as error:raise HTTPException(409,str(error)) from error


@app.post("/api/internal/deployment/firmware")
async def deployment_firmware(body:DeploymentBuild,request:Request):
    require_loopback(request)
    try:return await firmware.queue_deployment_build(body.token,body.build_id)
    except ValueError as error:raise HTTPException(409,str(error)) from error


@app.post("/api/internal/deployment/led")
def deployment_led(body:DeploymentLed,request:Request):
    require_loopback(request)
    return {"sent":link.send_indicator(body.phase,body.progress,body.ttl_ms),
            "backend":"firmware","available_during_esp32_flash":False}


@app.get("/api/autonomy/status")
async def autonomy_status():return autonomy.status()


class RouteInput(BaseModel):
    name: str
    points: list


class TeachInput(BaseModel):
    name: str


class ReplayInput(BaseModel):
    route_id: str
    speed_mps: Optional[float]=None


class SupervisionInput(BaseModel):
    mission_id: str
    lease_key: str


@app.post("/api/autonomy/routes")
async def autonomy_save(body: RouteInput):
    try:return autonomy.save(body.name,body.points)
    except ValueError as error:raise HTTPException(400,str(error)) from error


@app.post("/api/autonomy/teach/start")
async def autonomy_teach(body: TeachInput):
    try:autonomy.begin_teach(body.name);return autonomy.status()
    except ValueError as error:raise HTTPException(409,str(error)) from error


@app.post("/api/autonomy/teach/point")
async def autonomy_teach_point():
    try:autonomy.add_teach_point();return autonomy.status()
    except ValueError as error:raise HTTPException(409,str(error)) from error


@app.post("/api/autonomy/teach/save")
async def autonomy_teach_save():
    try:return autonomy.finish_teach()
    except ValueError as error:raise HTTPException(409,str(error)) from error


@app.post("/api/autonomy/teach/cancel")
async def autonomy_teach_cancel():autonomy.teach=None;return autonomy.status()


@app.post("/api/autonomy/start")
async def autonomy_start(body: ReplayInput):
    try:return await autonomy.start(body.route_id,body.speed_mps)
    except ValueError as error:raise HTTPException(409,str(error)) from error


@app.post("/api/autonomy/resume")
async def autonomy_resume():
    try:return await autonomy.resume()
    except ValueError as error:raise HTTPException(409,str(error)) from error


@app.post("/api/autonomy/heartbeat")
async def autonomy_heartbeat(body: SupervisionInput):
    try:autonomy.heartbeat(body.mission_id,body.lease_key);return {"ok":True}
    except ValueError as error:raise HTTPException(409,str(error)) from error


@app.post("/api/autonomy/pause")
async def autonomy_pause():autonomy.pause();return autonomy.status()


@app.post("/api/autonomy/stop")
async def autonomy_stop():autonomy.stop();return autonomy.status()


class MissionInput(BaseModel):
    kind: str                       # roam | goto | explore
    speed_mps: Optional[float]=None
    duration_s: Optional[float]=None
    goal: Optional[dict]=None       # {"label": name} or {"x": m, "y": m, "name": str}
    goals: Optional[list]=None      # several of those, visited in this order (go-to only)


@app.post("/api/autonomy/mission/start")
async def autonomy_mission(body: MissionInput):
    try:return await autonomy.start_task(body.kind,body.speed_mps,body.duration_s,body.goal,body.goals)
    except ValueError as error:raise HTTPException(409,str(error)) from error


@app.get("/api/autonomy/mission")
async def autonomy_mission_status():
    m=autonomy.mission
    return {"mission":None if not m else {k:v for k,v in m.items() if k not in ("points","samples","origin")},
            "blocked_reasons":{k:autonomy.mission_prerequisites(k) for k in ("roam","goto","explore")},
            "bubble":bubble_guard.status()}


class RecordInput(BaseModel):
    seconds: float = 20
    label: str = "rec"
    fast: bool = True               # also ask the controller for the 100 Hz HV stream


@app.post("/api/debug/record")
def debug_record(body: RecordInput):
    path=link.record_start(body.seconds,body.label)
    if body.fast:link.send(f"HF,{int(min(60,max(1,body.seconds)))}")
    return {"ok":True,"path":path}


@app.get("/api/debug/record")
def debug_record_status():return link.record_status()


@app.post("/api/gamepad/repair")
def gamepad_repair():
    """Clear every gamepad pairing on the controller so a pad can pair again (HOME + A)."""
    if not link.connected or link.tel.get("stale",True):raise HTTPException(409,"Controller is not connected")
    if link.tel.get("balancing") or link.tel.get("self_righting"):raise HTTPException(409,"Press SELECT to stop the motors first")
    if power.asleep:raise HTTPException(409,"The robot is powered down; wake it first")
    version=link.derived.get("PADREPAIR")
    if version not in (1,2):raise HTTPException(409,"Controller firmware is too old for re-pairing (needs 4.7.6)")
    if not link.send("BT,FORGET"):raise HTTPException(503,"Serial command unavailable")
    if version==2:
        # 4.7.7+: the controller restarts and wipes its Bluetooth storage before Bluetooth starts.
        return {"ok":True,"restart":True,"message":"The controller restarts to clear all pairings (about 10 s). "
                "When the ring shows ready, hold HOME + A on the gamepad until it connects."}
    return {"ok":True,"restart":False,"message":"Pairing keys cleared. Hold HOME + A on the gamepad until it connects."}


class PowerInput(BaseModel):
    mode: str


@app.get("/api/power")
def power_status():
    return power.status()


class VisualPairInput(BaseModel):
    enabled: bool


@app.get("/api/doctor")
def doctor_status():
    doctor.refresh()
    return doctor.status()


class DoctorHeal(BaseModel):
    action: str


@app.post("/api/doctor/heal")
async def doctor_heal(body: DoctorHeal):
    fn = doctor.actions.get(body.action)
    if not fn:
        raise HTTPException(400, "unknown recovery action")
    import asyncio as _asyncio
    result = await fn() if _asyncio.iscoroutinefunction(fn) else fn()
    ok, note = result if isinstance(result, tuple) else (bool(result), "")
    return {"ok": ok, "note": note}


@app.get("/api/visual_pair")
def visual_pair_status():
    return visual_pair.status()


@app.post("/api/visual_pair")
def visual_pair_set(body: VisualPairInput):
    """Enable or disable showing the gamepad to the camera to clear pairings."""
    return visual_pair.set_enabled(body.enabled)


@app.post("/api/power")
async def power_set(body: PowerInput):
    """Power-down mode: camera, lidar, depth sensor and controller outputs off; wake from the console."""
    if body.mode not in ("sleep", "wake"):
        raise HTTPException(400, "mode must be sleep or wake")
    try:
        return await (power.sleep() if body.mode == "sleep" else power.wake())
    except ValueError as exc:
        raise HTTPException(409, str(exc)) from exc


class LedTestInput(BaseModel):
    mode: int                       # 0 off, 1 colour compass, 2 configured front


@app.post("/api/led/test")
def led_test(body: LedTestInput):
    if body.mode not in (0,1,2):raise HTTPException(400,"mode must be 0, 1 or 2")
    return {"ok":bool(link.send(f"LT,{body.mode}"))}


class BubbleInput(BaseModel):
    enabled: bool


@app.get("/api/bubble")
def bubble_status():return bubble_guard.status()


@app.post("/api/bubble")
def bubble_set(body: BubbleInput):return bubble_guard.set_enabled(body.enabled)


@app.middleware("http")
async def firmware_mutation_gate(request,call_next):
    internal=request.url.path.startswith("/api/internal/deployment/")
    if request.method not in ("GET","HEAD","OPTIONS") and not internal and request.url.path not in ("/api/firmware/reflash","/api/estop","/sysmap/api/estop","/slam/api/estop") and firmware.blocked():
        return JSONResponse({"detail":"Controller firmware maintenance is in progress"},status_code=409)
    return await call_next(request)


@app.get("/api/firmware/status")
def firmware_status():return firmware.status()


class FirmwareRequest(BaseModel):
    build_id: str


@app.post("/api/firmware/reflash")
async def firmware_reflash(body: FirmwareRequest):
    try:return await firmware.start(body.build_id)
    except ValueError as error:raise HTTPException(409,str(error)) from error


class DetectionOptions(BaseModel):
    enabled: bool
    threshold: float = .50
    people_only: bool = False
    corrected: bool = True


@app.get("/api/ml/status")
def detection_status():
    return detector.status()


@app.post("/api/ml/configure")
def detection_configure(body: DetectionOptions):
    try:
        return detector.configure(body.enabled, body.threshold, body.people_only, body.corrected)
    except ValueError as exc:
        raise HTTPException(409, str(exc)) from exc


class ModelInput(BaseModel):
    path: str


@app.post("/api/ml/model")
def detection_model(body: ModelInput):
    try:
        return detector.set_model(body.path)
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc


@app.get("/api/ml/preview.jpg")
def detection_preview():
    image = detector.preview
    if not image:
        image, _ = calibration_frame()
    if not image:raise HTTPException(404, "Camera preview is unavailable")
    return Response(image, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


@app.get("/api/vision/diagnostics")
def vision_diagnostics():
    _, frame = calibration_frame()
    return {"camera_frame": frame, "depth": vision.depth_diagnostics(tof.status(link)),
            "intrinsics_available": (calibration.directory / "active.json").exists(),
            "extrinsics_available": False}


# ============================================================
#  lifecycle
# ============================================================
@app.on_event("startup")
async def _startup():
    app.state.background_tasks = [asyncio.create_task(link.run()),
                                  asyncio.create_task(stream.streamer.supervise()),
                                  asyncio.create_task(tof.acquire()),
                                  asyncio.create_task(tof.publish(link)),
                                  asyncio.create_task(calibration.run()),
                                   asyncio.create_task(detector.run()),
                                   asyncio.create_task(firmware.monitor()),
                                   asyncio.create_task(autonomy.run()),
                                  asyncio.create_task(publish_ready(link, host_ready)),
                                  asyncio.create_task(power.run()),
                                  asyncio.create_task(visual_pair.run()),
                                  asyncio.create_task(doctor.run())]
    app.state.background_tasks.append(asyncio.create_task(camera.native_camera.restore()))
    app.state.background_tasks.append(asyncio.create_task(exposure_watch.run()))
    app.state.background_tasks.append(asyncio.create_task(auto_torch.run()))
    link.add_text_listener(auto_torch.on_line)
    # A / B / X / Y on the gamepad: the controller reports the key, the autopilot acts on it
    link.add_key_listener(lambda key: asyncio.ensure_future(autonomy.pad_key(key)))
    app.state.background_tasks.append(asyncio.create_task(bubble_guard.publish()))
    slam_engine.start()                      # listen-only SLAM (defined below)
    power.lidar_enabled = os.environ.get("BOT_LIDAR", "1") != "0"
    if power.lidar_enabled:
        lidar.start()


@app.on_event("shutdown")
async def _shutdown():
    for task in app.state.background_tasks:
        task.cancel()
    await asyncio.gather(*app.state.background_tasks, return_exceptions=True)
    stream.streamer.stop()
    lidar.stop()                             # sends STOP so the C1 motor spins down
    slam_engine.shutdown()
    link.close()


# ============================================================
#  telemetry + parameters
# ============================================================
@app.get("/api/status")
def status():
    return {
        "connected": link.connected,
        "dump_complete": link.dump_complete,
        "telemetry": link.tel,
        "debug": link.debug,
        "derived": link.derived,
        "stream": stream.streamer.status(),
        "param_count": len(link.params),
        "tof": tof.status(link),
        "host": host_ready(),
    }


@app.get("/api/ready")
def host_ready():
    ready = readiness(stream.streamer.status(), SNAPSHOT_PATH, HOTSPOT_ADDRESS)
    if power.asleep:
        # Camera off on purpose: the host is still ready to release the controller's start-up gate.
        ready = dict(ready, ready=bool(ready["hotspot"]), asleep=True)
    return ready


@app.get("/api/params")
def get_params():
    if not link.params:
        link.request_dump()
    return {"params": link.params_list(), "derived": link.derived,
            "groups": link.groups(), "complete": link.dump_complete}


class SetParam(BaseModel):
    key: str
    value: float


@app.post("/api/params/set")
async def set_param(body: SetParam):
    try:value=await link.set_param_confirmed(body.key,body.value)
    except ValueError as error:raise HTTPException(400,str(error)) from error
    return {"ok":True,"key":body.key,"value":value,"confirmed":True}


@app.post("/api/params/{action}")
async def param_action(action: str):
    if action not in {"save","load","defaults","refresh"}:
        raise HTTPException(404, "action must be save|load|defaults|refresh")
    try:return await link.parameter_action(action)
    except ValueError as error:raise HTTPException(409,str(error)) from error


class Cmd(BaseModel):
    line: str


# Commands the app/GUI may send. A remote link may STOP the robot but
# never START it, so 'E' (enable) is deliberately NOT in this list.
ALLOWED_CMDS = {"X", "C", "S", "L", "R", "N", "P?", "PS", "PL", "PD", "AC,0", "AC,1"}
ALLOWED_PREFIX = ("G,", "H,", "A,", "AT,", "K1=", "K2=", "K3=", "K4=", "K5=", "T=", "M=", "P,")


@app.post("/api/command")
async def command(body: Cmd):
    line = body.line.strip()
    if line not in ALLOWED_CMDS and not line.startswith(ALLOWED_PREFIX):
        raise HTTPException(403, f"'{line}' is not permitted from a remote client")
    action={"PS":"save","PL":"load","PD":"defaults","P?":"refresh"}.get(line)
    if action:return await param_action(action)
    if line.startswith("P,"):
        try:
            _,key,value=line.split(",",2)
            return await set_param(SetParam(key=key,value=float(value)))
        except ValueError as error:raise HTTPException(400,str(error)) from error
    if "=" in line and line.split("=",1)[0] in {"K1","K2","K3","K4","K5","T","M"}:
        key,value=line.split("=",1)
        try:return await set_param(SetParam(key={"T":"TRIM","M":"CURRENT"}.get(key,key),value=float(value)))
        except ValueError as error:raise HTTPException(400,str(error)) from error
    if line not in {"N","S","L","P?"}:
        autonomy.pause("operator controller command")
    link.send(line)
    return {"ok": True, "sent": line}


@app.post("/api/estop")
def estop():
    autonomy.stop("operator E-STOP","aborted")
    link.send("X")
    return {"ok": True}


@app.post("/api/pose/reset")
def pose_reset():
    autonomy.stop("operator reset odometry","aborted")
    link.reset_pose()
    return {"ok": True}


@app.get("/api/path")
def path():
    return {"path": list(link.path), "pose": {"x": link.tel.get("x_m", 0),
            "y": link.tel.get("y_m", 0), "heading": link.tel.get("heading", 0)}}


@app.get("/api/log")
def get_log(n: int = 200):
    return {"log": list(link.log)[-n:]}


@app.get("/api/tof")
def tof_status():
    return tof.status(link)


class ToFCalibration(BaseModel):
    reference_m: float


@app.post("/api/tof/calibrate")
def tof_calibrate(body: ToFCalibration):
    try:
        tof.calibrate(body.reference_m)
    except ValueError as exc:
        raise HTTPException(409, str(exc)) from exc
    except OSError as exc:
        raise HTTPException(500, "Could not persist ToF calibration") from exc
    return tof.status(link)


class ToFGuard(BaseModel):
    enabled: bool


@app.post("/api/tof/guard")
async def tof_guard(body: ToFGuard):
    if body.enabled and (not link.connected or link.derived.get("TOFGUARD") != 1):
        raise HTTPException(409, "Install ToF-guard firmware and connect the ESP32 first")
    tof.guard_enabled = body.enabled
    if not body.enabled:
        link.send("TG,0,0")
    else:
        link.send(f"TG,1,{tof.status(link)['forward_limit_mps']:.3f}")
    return tof.status(link)


# ============================================================
#  camera
# ============================================================
@app.get("/api/camera/controls")
def cam_controls():
    native = camera.native_camera.status() or {}
    return {"device": camera.CAMERA_DEV, "controls": camera.list_controls(),
            "values": camera.current_values(),
            "colour_profile": native.get("colour_profile"), "ccm_enabled": native.get("ccm_enabled"),
            "profiles": camera.profile_names(),
            "formats": stream.probe_formats()}


class CamCtrl(BaseModel):
    name: str
    value: int


@app.post("/api/camera/set")
def cam_set(body: CamCtrl):
    ok, msg = camera.set_control(body.name, body.value)
    if not ok:
        raise HTTPException(400, msg or "v4l2 rejected the value")
    return {"ok": True}


class SaveProfile(BaseModel):
    name: str


@app.post("/api/camera/profile/save")
def cam_profile_save(body: SaveProfile):
    camera.save_profile(body.name, camera.current_values())
    return {"ok": True, "saved": body.name}


@app.post("/api/camera/profile/{name}")
def cam_profile(name: str):
    user = camera.load_profiles()
    if name in user:
        if camera.native_camera.status():
            return {"ok": True, **camera.native_camera.apply_values(user[name])}
        applied = {}
        for k, v in user[name].items():
            ok, _ = camera.set_control(k, v)
            if ok:
                applied[k] = v
        return {"ok": True, "applied": applied}
    ok, res = camera.apply_profile(name)
    if not ok:
        raise HTTPException(404, res.get("error", "unknown profile"))
    return {"ok": True, **res}


@app.post("/api/camera/autocalibrate")
async def cam_autocal(target: float = 110.0):
    loop = asyncio.get_running_loop()
    res = await loop.run_in_executor(None, lambda: camera.autocalibrate(target=target))
    return res


from .torch import AutoTorch
# The flashlight looks after itself in the dark; the exposure watch steps back while it can act.
auto_torch = AutoTorch(link, camera.ExposureWatch.fresh_luma, log=link._log,
                       front_m=lambda: slam_engine.bubble.status().get("front_m"))
exposure_watch = camera.ExposureWatch(log=link._log, defer=auto_torch.handles)   # re-exposes when the light changes


class AutoTorchInput(BaseModel):
    enabled: Optional[bool] = None
    aim: Optional[bool] = None


@app.get("/api/torch/auto")
def torch_auto():
    return auto_torch.status()


@app.post("/api/torch/auto")
def torch_auto_set(body: AutoTorchInput):
    return auto_torch.set(body.enabled, body.aim)



class AutoExposureInput(BaseModel):
    enabled: bool


@app.get("/api/camera/auto_exposure")
def cam_auto_exposure():
    return exposure_watch.status()


@app.post("/api/camera/auto_exposure")
def cam_auto_exposure_set(body: AutoExposureInput):
    return exposure_watch.set_enabled(body.enabled)


@app.get("/api/camera/snapshot")
def cam_snapshot():
    b = camera.snapshot_bytes()
    if not b:
        raise HTTPException(503, "no snapshot yet — is the stream running?")
    return Response(b, media_type="image/jpeg",
                    headers={"Cache-Control": "no-store"})


@app.get("/api/camera/luma")
def cam_luma():
    return {"luma": camera.measure_luma()}


# ============================================================
#  stream control
# ============================================================
@app.get("/api/stream")
def stream_status():
    return stream.streamer.status()


class StreamCfg(BaseModel):
    width: Optional[int] = None
    bitrate: Optional[str] = None


@app.post("/api/stream/restart")
def stream_restart(body: StreamCfg):
    ok, msg = stream.streamer.start(width=body.width, bitrate=body.bitrate)
    if not ok:
        raise HTTPException(500, msg)
    return {"ok": True, "detail": msg}


@app.post("/api/stream/stop")
def stream_stop():
    stream.streamer.stop()
    return {"ok": True}


# ============================================================
#  websocket — telemetry + param acks + log, 10 Hz
# ============================================================
@app.websocket("/ws")
async def ws(sock: WebSocket):
    await sock.accept()
    q = link.subscribe()
    try:
        await sock.send_text(json.dumps({"type": "hello", "status": status()},
                                        default=str))
        while True:
            msg = await q.get()
            await sock.send_text(json.dumps(msg, default=str))
    except (WebSocketDisconnect, RuntimeError):
        pass
    finally:
        link.unsubscribe(q)


# ============================================================
#  system map — own port (SYSMAP_PORT, default 6969) and /sysmap/
# ============================================================
# Imported here because create_app needs estop() and host_ready() from above.
from . import sysmap

sysmap_app = sysmap.create_app(link, tof, stream.streamer, host_ready, estop,
                               lidar_status=lambda: dict(lidar.status, slam_hz=slam_engine.rate_hz.get("scan", 0.0)))


@app.get("/sysmap")
def sysmap_redirect():
    return RedirectResponse("/sysmap/")


app.mount("/sysmap", sysmap_app, name="sysmap")


# ============================================================
#  lidar SLAM — own port (SLAM_PORT, default 6970) and /slam/
# ============================================================
from . import slam_app
from .lidar_c1 import LidarC1
from .slam.engine import SlamEngine
from .config import LIDAR_PORT, LIDAR_BAUD, LIDAR_RPM, MAPS_DIR, SLAM_PORT

slam_engine = SlamEngine(MAPS_DIR)
slam_engine.tof_source = tof                     # read-only: latest depth frames for the 3D layer
# Cliff stop: the ToF guard sees the SLAM layer's robot-frame drop-offs and
# treats one in the drive corridor as an obstacle at that distance (TG cap).
tof.cliff_source = lambda: (slam_engine.tof_layer.cliffs_robot, slam_engine.tof_layer.last_t)
lidar = LidarC1(LIDAR_PORT, LIDAR_BAUD, on_scan=slam_engine.on_scan, rpm=LIDAR_RPM)
link.add_line_listener(slam_engine.on_line)      # read-only raw O/D lines
autonomy.slam = slam_engine                      # map pose + safety bubble for lidar missions
from .bubble_guard import BubbleGuard
bubble_guard = BubbleGuard(slam_engine, link)    # BG caps to the controller (started in _startup)
from .power import Power
power = Power(link, stream.streamer, lidar, tof, autonomy, detector, link._log)   # console power-down mode
from .visual_pair import VisualPair
visual_pair = VisualPair(link, power, log=link._log)   # show the gamepad to the camera to re-pair
from .doctor import Doctor
doctor = Doctor(link, power, stream.streamer, visual_pair, link._log)   # root-cause + bounded self-heal
# Threads start in _startup(), not at import: the deployer's import check
# must not open /dev/ttyAS4 next to the running console.
slam_web = slam_app.create_app(slam_engine, lidar, estop)


@app.get("/slam")
def slam_redirect():
    return RedirectResponse("/slam/")


app.mount("/slam", slam_web, name="slam")


# ============================================================
#  UI
# ============================================================
if os.path.isdir(UI_DIR):
    @app.get("/ui/android.apk")
    def latest_apk():
        from pathlib import Path
        latest=deployment_read(Path(os.environ.get("BOT_DOWNLOAD_DIR","/var/lib/2pybot/downloads"))/'latest.json',{})
        if not latest.get('version'):raise HTTPException(404,'No checked APK has been published yet')
        return published_apk(latest['version'])

    @app.get("/ui/2PyBot-v{version}-debug.apk")
    def published_apk(version:str):
        from pathlib import Path
        from .versioning import validate_version
        try:validate_version(version,allow_legacy=True,allow_prerelease=True)
        except ValueError:raise HTTPException(404,"Unknown build")
        path=Path(os.environ.get("BOT_DOWNLOAD_DIR","/var/lib/2pybot/downloads"))/f"2PyBot-v{version}-debug.apk"
        # Old checkout installations keep their existing downloads until migrated.
        if not path.is_file():path=Path(UI_DIR)/f"2PyBot-v{version}-debug.apk"
        if not path.is_file():raise HTTPException(404,"APK is not published")
        return FileResponse(path,media_type="application/vnd.android.package-archive",filename=path.name)

    @app.get("/ui/2PyBot-v{version}-manifest.json")
    def published_apk_manifest(version:str):
        from pathlib import Path
        from .versioning import validate_version
        try:validate_version(version,allow_legacy=True,allow_prerelease=True)
        except ValueError:raise HTTPException(404,"Unknown build")
        path=Path(os.environ.get("BOT_DOWNLOAD_DIR","/var/lib/2pybot/downloads"))/f"2PyBot-v{version}-manifest.json"
        if not path.is_file():path=Path(UI_DIR)/f"2PyBot-v{version}-manifest.json"
        if not path.is_file():raise HTTPException(404,'Manifest is not published')
        return FileResponse(path,media_type='application/json')

    app.mount("/ui", StaticFiles(directory=UI_DIR), name="ui")


@app.get("/deploy")
def deploy_redirect():
    return RedirectResponse("/deploy/")


@app.get("/deploy/")
def deploy_page():
    return FileResponse(os.path.join(UI_DIR, "deployment.html"))


@app.get("/terminal")
def terminal_redirect():
    return RedirectResponse("/terminal/")


@app.get("/terminal/")
def terminal_page():
    return FileResponse(os.path.join(UI_DIR, "terminal.html"))


from . import webterm  # noqa: E402

webterm.register(app, enabled=os.environ.get("BOT_TERMINAL", "1") != "0")


@app.get("/")
def index():
    return FileResponse(os.path.join(UI_DIR, "index.html"))


def main():
    import contextlib
    import signal

    import uvicorn

    class _Server(uvicorn.Server):
        # Two servers share one process; signals are handled once, below.
        def install_signal_handlers(self):  # uvicorn < 0.29
            pass

        @contextlib.contextmanager
        def capture_signals(self):  # uvicorn >= 0.29
            yield

    servers = [_Server(uvicorn.Config(app, host="0.0.0.0", port=HTTP_PORT, log_level="warning"))]
    if SYSMAP_PORT > 0 and SYSMAP_PORT != HTTP_PORT:
        servers.append(_Server(uvicorn.Config(sysmap_app, host="0.0.0.0", port=SYSMAP_PORT,
                                              log_level="warning", lifespan="off")))
    if SLAM_PORT > 0 and SLAM_PORT not in (HTTP_PORT, SYSMAP_PORT):
        servers.append(_Server(uvicorn.Config(slam_web, host="0.0.0.0", port=SLAM_PORT,
                                              log_level="warning", lifespan="off")))

    async def serve():
        loop = asyncio.get_running_loop()

        def stop():
            for server in servers:
                server.should_exit = True

        for sig in (signal.SIGINT, signal.SIGTERM):
            with contextlib.suppress(NotImplementedError):
                loop.add_signal_handler(sig, stop)
        async def optional(server):
            try:
                await server.serve()
            except (SystemExit, Exception) as exc:  # uvicorn exits on a bind error
                link._log(f"[console] system map on :{server.config.port} stopped: {exc!r}")

        console = asyncio.ensure_future(servers[0].serve())
        extra = [asyncio.ensure_future(optional(s)) for s in servers[1:]]
        await console  # the console is the service; the map must never take it down
        for server in servers[1:]:
            server.should_exit = True
        await asyncio.gather(*extra, return_exceptions=True)

    asyncio.run(serve())


if __name__ == "__main__":
    main()
