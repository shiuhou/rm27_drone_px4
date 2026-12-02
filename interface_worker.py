"""Synthetic JSONL interface endpoint. No hardware, backend estimator or training is started."""
import contextlib
import importlib.metadata
import json
from pathlib import Path
import sys

def identity():
    modules = {n: str(Path(m.__file__).resolve()) for n, m in sys.modules.items()
               if getattr(m, "__file__", None) and (n == "interface_worker" or n.startswith(("rm27.", "rm27_contact_")))}
    versions = {}
    for name in ("numpy", "scipy", "mujoco", "pymavlink", "torch", "gymnasium", "stable-baselines3"):
        try:
            versions[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            pass
    return {"source": SOURCE, "worker": str(Path(__file__).resolve()), "python": sys.executable,
            "python_version": sys.version, "modules": modules, "versions": versions,
            "qualification": "SYNTHETIC_INTERFACE_ONLY"}

SOURCE = "px4"

import numpy as np
from types import SimpleNamespace
from rm27.perception.vision.localization.schema import LocalizationEstimate
from rm27.autopilot.px4.odometry import OdometryAdapter, Registration
from rm27.autopilot.px4.control import ForceMapping, PX4Adapter
from pymavlink.dialects.v20 import common as mavlink
odometry = None
registration_key = None

def wire(message):
    data = message.pack(mavlink.MAVLink(None))
    decoded = mavlink.MAVLink(None).parse_char(data)
    if decoded is None: raise ValueError("MAVLink roundtrip failed")
    return {"message": decoded.to_dict(), "bytes_hex": data.hex()}

def handle(kind, p):
    global odometry, registration_key
    if kind == "hello": return identity()
    if kind == "register":
        key = (p["registration"], p["max_age_s"])
        if odometry is None or registration_key != key or p.get("reset_stream", True):
            odometry = OdometryAdapter(Registration(**p["registration"]), max_age_s=p["max_age_s"],
                                      allow_unqualified_simulation=True)
            registration_key = key
        return {"registered": True, "simulation_only": True}
    if kind == "localization":
        if odometry is None: raise ValueError("registration required")
        return wire(odometry.packet(LocalizationEstimate.from_dict(p["estimate"]), p["now_ns"]))
    if kind == "ctbr":
        if p.get("frame") != "FLU" or p.get("units") != ["N", "rad/s"]:
            raise ValueError("control units/frame mismatch")
        if "maximum_collective_N" not in p: raise ValueError("explicit force mapping required")
        action = SimpleNamespace(collective_force_N=p["action"][0], body_rates_flu_rad_s=np.array(p["action"][1:]))
        adapter = PX4Adapter(ForceMapping(p["maximum_collective_N"]))
        fields = adapter.packet(action, p["time_ns"] / 1e9)
        return wire(mavlink.MAVLink_set_attitude_target_message(**fields))
    raise ValueError("unsupported kind")

def main():
    previous = -1
    for line in sys.stdin:
        request = None
        try:
            request = json.loads(line, parse_constant=lambda x: (_ for _ in ()).throw(ValueError("nonfinite JSON")))
            if (type(request.get("version")) is not int or request.get("version") != 1 or request.get("source") != "coordinator"
                    or type(request.get("seq")) is not int or request["seq"] <= previous
                    or request.get("input_kind") != "synthetic"):
                raise ValueError("invalid envelope/source/sequence/input_kind")
            previous = request["seq"]
            with contextlib.redirect_stdout(sys.stderr):
                result = handle(request["kind"], request["payload"])
            reply = {"version": 1, "source": SOURCE, "seq": request["seq"],
                     "input_kind": "synthetic", "kind": request["kind"], "ok": True, "payload": result}
        except Exception as exc:
            reply = {"version": 1, "source": SOURCE, "seq": request.get("seq") if isinstance(request, dict) else None,
                     "input_kind": "synthetic", "kind": request.get("kind") if isinstance(request, dict) else None,
                     "ok": False, "error": str(exc), "error_type": type(exc).__name__}
        print(json.dumps(reply, allow_nan=False), flush=True)

if __name__ == "__main__":
    main()
