"""Inspect an ifm O3R system and record raw 3D frames from its camera heads."""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import socket
import sys

import numpy as np


def ifm_api():
    try:
        from ifm3dpy.device import O3R
        from ifm3dpy.framegrabber import FrameGrabber, buffer_id
    except ImportError as error:
        raise RuntimeError("ifm3dpy is missing; rebuild the brick-vision image") from error
    return O3R, FrameGrabber, buffer_id


def port_record(port):
    return {"port": port.port, "type": port.type, "pcic_port": port.pcic_port}


def three_d_ports(o3r, requested=None):
    ports = [port for port in o3r.ports() if port.type == "3D"]
    if requested:
        ports = [port for port in ports if port.port == requested]
        if not ports:
            raise ValueError(f"{requested} is not a connected 3D port")
    if not ports:
        raise RuntimeError("the OVP reports no connected 3D camera ports")
    return ports


def tcp_check(ip, port, timeout):
    try:
        with socket.create_connection((ip, port), timeout):
            return True
    except OSError:
        return False


def connect(ip, timeout):
    if not tcp_check(ip, 80, timeout):
        raise ConnectionError(
            f"cannot reach OVP at {ip}:80; verify power, Ethernet, the Windows adapter IP, "
            "and IFM3D_IP"
        )
    O3R, _, _ = ifm_api()
    return O3R(ip=ip)


def check(args):
    o3r = connect(args.ip, args.timeout / 1000)
    ports = [port_record(port) for port in o3r.ports()]
    report = {
        "ip": args.ip,
        "device_type": o3r.device_type(),
        "firmware": str(o3r.firmware_version()),
        "ports": ports,
        "stream_ports_reachable": {
            str(port["pcic_port"]): tcp_check(args.ip, port["pcic_port"], args.timeout / 1000)
            for port in ports if port["type"] == "3D"
        },
    }
    print(json.dumps(report, indent=2))
    if not any(port["type"] == "3D" for port in ports):
        raise RuntimeError("OVP is reachable, but it reports no 3D heads; reboot after changing head wiring")
    if not all(report["stream_ports_reachable"].values()):
        raise RuntimeError("a 3D PCIC stream is unavailable; set that camera port to RUN")


def capture_port(o3r, port, output, frame_count, timeout):
    _, FrameGrabber, buffer_id = ifm_api()
    buffers = [buffer_id.XYZ, buffer_id.RADIAL_DISTANCE_IMAGE,
               buffer_id.NORM_AMPLITUDE_IMAGE, buffer_id.CONFIDENCE_IMAGE]
    grabber = FrameGrabber(cam=o3r, pcic_port=port.pcic_port)
    grabber.start(buffers)
    records = []
    try:
        for sequence in range(frame_count):
            ok, frame = grabber.wait_for_frame().wait_for(timeout)
            if not ok:
                raise TimeoutError(
                    f"no frame from {port.port} on TCP {port.pcic_port}; set the port to RUN"
                )
            arrays = {
                "xyz": np.asarray(frame.get_buffer(buffer_id.XYZ)),
                "distance": np.asarray(frame.get_buffer(buffer_id.RADIAL_DISTANCE_IMAGE)),
                "amplitude": np.asarray(frame.get_buffer(buffer_id.NORM_AMPLITUDE_IMAGE)),
                "confidence": np.asarray(frame.get_buffer(buffer_id.CONFIDENCE_IMAGE)),
            }
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
            target = output / f"{stamp}-{port.port}-{sequence:04d}.npz"
            np.savez_compressed(target, **arrays)
            confidence = np.squeeze(arrays["confidence"])
            xyz = arrays["xyz"]
            valid = ((confidence & 1) == 0) & np.isfinite(xyz).all(axis=-1)
            records.append({"file": target.name, "shape": list(xyz.shape),
                            "valid_points": int(np.count_nonzero(valid))})
    finally:
        grabber.stop().wait()
    return records


def capture(args):
    o3r = connect(args.ip, args.timeout / 1000)
    ports = three_d_ports(o3r, args.port)
    args.output.mkdir(parents=True, exist_ok=True)
    report = {"ip": args.ip, "firmware": str(o3r.firmware_version()), "captures": {}}
    for port in ports:
        report["captures"][port.port] = capture_port(
            o3r, port, args.output, args.frames, args.timeout
        )
    report_path = args.output / "last-capture.json"
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


def parser():
    result = argparse.ArgumentParser(description="Connect to an ifm OVP8xx and fetch O3R 3D data")
    result.add_argument("--ip", default=os.environ.get("IFM3D_IP", "192.168.0.69"))
    result.add_argument("--timeout", type=int, default=3000, help="Timeout in milliseconds")
    commands = result.add_subparsers(dest="command", required=True)
    commands.add_parser("check", help="List connected camera ports and test their TCP streams")
    capture_parser = commands.add_parser("capture", help="Save raw frames from all 3D heads")
    capture_parser.add_argument("--output", type=Path, default=Path("/data/captures"))
    capture_parser.add_argument("--port", help="Physical port such as port2; default captures all 3D ports")
    capture_parser.add_argument("--frames", type=int, default=1)
    return result


def main():
    args = parser().parse_args()
    if args.timeout < 1 or getattr(args, "frames", 1) < 1:
        raise SystemExit("timeout and frame count must be positive")
    try:
        {"check": check, "capture": capture}[args.command](args)
    except (ConnectionError, RuntimeError, TimeoutError, ValueError) as error:
        print(f"ifm camera: {error}", file=sys.stderr)
        raise SystemExit(1) from error


if __name__ == "__main__":
    main()
