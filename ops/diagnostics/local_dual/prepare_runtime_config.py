#!/usr/bin/env python3
"""Build an ignored GELLO runtime config from local identities and snapshots."""
from __future__ import annotations

import copy
from ipaddress import ip_address
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[3]
LOCAL = ROOT / "config" / "local_dual"
OUTPUT = LOCAL / "gello-runtime.yaml"
WORKCELL_OUTPUT = LOCAL / "workcell-dual.yaml"
CAMERA_OUTPUT = ROOT / "data_collection" / "config" / "cameras.yaml"
HAND_OUTPUT = LOCAL / "franka-hand.yaml"


def load_yaml(path: Path) -> dict:
    value = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"{path} must contain a YAML mapping")
    return value


def build_runtime_config() -> dict:
    devices = load_yaml(LOCAL / "devices.yaml")
    baseline = load_yaml(LOCAL / "left-baseline" / "gello-left.yaml")
    proposal = load_yaml(LOCAL / "right-proposed.yaml")
    try:
        left_identity = str(devices["gello"]["left"]["serial"])
        right_identity = str(devices["gello"]["right"]["serial"])
        baseline_left = copy.deepcopy(baseline["left"])
        candidate = proposal["gello_right_candidate"]
        right_device_verified = devices["gello"]["right"]["direction_and_zero_verified"]
        proposal_flags = {
            key: proposal.get(key)
            for key in (
                "motion_authorized",
                "right_direction_verified",
                "right_home_verified",
                "right_hand_input_verified",
            )
        }
    except (KeyError, TypeError) as error:
        raise ValueError("local devices, left baseline, or right candidate is incomplete") from error

    if not isinstance(right_device_verified, bool):
        raise ValueError("devices.gello.right.direction_and_zero_verified must be boolean")
    if any(type(value) is not bool for value in proposal_flags.values()):
        raise ValueError("right-proposed.yaml must define all four verification flags as booleans")
    if str(baseline_left.get("expected_serial")) != left_identity:
        raise ValueError(
            "left GELLO identity differs from the preserved left baseline; "
            "refusing to alter or replace left settings"
        )
    if str(candidate.get("expected_serial")) != right_identity:
        raise ValueError("right candidate identity does not match the connected right GELLO")
    required_candidate = (
        "direction_correction",
        "joint_sensitivity",
        "max_relative_delta",
        "joint_limit_margin",
    )
    if any(key not in candidate for key in required_candidate):
        raise ValueError("right candidate is missing one or more seven-joint settings")

    right = {
        "port": (
            "/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_"
            f"{right_identity}-if00"
        ),
        "expected_serial": right_identity,
        "direction_correction": candidate["direction_correction"],
        "joint_sensitivity": candidate["joint_sensitivity"],
        "max_relative_delta": candidate["max_relative_delta"],
        "joint_limit_margin": candidate["joint_limit_margin"],
        # The operator authorized the symmetric left-side mapping for the
        # right GELLO and confirmed its axis numbering and hanging home pose.
        # Franka Hand input remains independently gated below until motor 8
        # endpoints and input direction have been verified.
        "motion_verified": (
            right_device_verified
            and proposal_flags["motion_authorized"]
            and proposal_flags["right_direction_verified"]
            and proposal_flags["right_home_verified"]
        ),
    }
    baseline_left["motion_verified"] = True
    result = {
        "left": baseline_left,
        "right": right,
        "smoothing_time_constant": proposal.get("smoothing_time_constant", 0.2),
    }
    for key in (
        "baudrate",
        "joint_ids",
        "standard_signs",
        "ready_timeout",
        "stale_timeout",
        "max_joint_jump",
        "max_target_velocity",
    ):
        if key not in baseline:
            raise ValueError(f"left baseline is missing shared GELLO setting {key}")
        result[key] = copy.deepcopy(baseline[key])
    return result


def build_workcell_config() -> dict:
    devices = load_yaml(LOCAL / "devices.yaml")
    workcell = load_yaml(ROOT / "config" / "workcell" / "current.yaml")
    try:
        left_ip = str(devices["franka"]["left"]["ip"])
        right_ip = str(devices["franka"]["right"]["ip"])
    except (KeyError, TypeError) as error:
        raise ValueError("local Franka IP mapping is incomplete") from error
    for address in (left_ip, right_ip):
        ip_address(address)
    if left_ip == right_ip:
        raise ValueError("left and right Franka IPs must be different")
    for side, address in (("LEFT", left_ip), ("RIGHT", right_ip)):
        entry = workcell.get(side)
        if not isinstance(entry, dict):
            raise ValueError(f"base workcell config is missing {side}")
        entry["robot_ip"] = address
    return workcell


def build_hand_config() -> dict:
    devices = load_yaml(LOCAL / "devices.yaml")
    proposal = load_yaml(LOCAL / "right-proposed.yaml")
    source = HAND_OUTPUT if HAND_OUTPUT.is_file() else (
        LOCAL / "franka-hand.yaml.example"
    )
    hand = load_yaml(source)
    try:
        gello_right = devices["gello"]["right"]
        hand_gello_right = hand.setdefault("gello", {}).setdefault("right", {})
        hand_gello_right["direction_and_zero_verified"] = copy.deepcopy(
            gello_right["direction_and_zero_verified"]
        )
        hand_gello_right["gripper_endpoints"] = copy.deepcopy(
            gello_right["gripper_endpoints"]
        )
        hand_gello_right["hand_input_verified"] = proposal[
            "right_hand_input_verified"
        ]
    except (KeyError, TypeError, AttributeError) as error:
        raise ValueError("local GELLO calibration is incomplete for the hand bridge") from error
    return hand


def build_camera_config() -> dict:
    devices = load_yaml(LOCAL / "devices.yaml")
    # Keep local tuning (exposure, start delays, log level, etc.) when a user
    # already has a deployed camera file; only replace physical identity data.
    source = CAMERA_OUTPUT if CAMERA_OUTPUT.is_file() else (
        ROOT / "data_collection" / "config" / "cameras.yaml.example"
    )
    template = load_yaml(source)
    try:
        roles = devices["cameras"]
        bindings = {
            "cam0": roles["head"],
            "cam1": roles["left_wrist"],
            "cam2": roles["right_wrist"],
        }
    except (KeyError, TypeError) as error:
        raise ValueError("local camera identities are incomplete") from error
    if any(not isinstance(item, dict) for item in bindings.values()):
        raise ValueError("camera identity entries must be mappings")
    serials = [str(item.get("serial", "")).strip() for item in bindings.values()]
    default_semantics = ["head", "left_wrist", "right_wrist"]
    semantics = [
        str(item.get("semantic", semantic)).strip()
        for item, semantic in zip(bindings.values(), default_semantics)
    ]
    models = [str(item.get("model", "")).strip() for item in bindings.values()]
    if not all(serials) or len(set(serials)) != 3:
        raise ValueError("three distinct local camera serial numbers are required")
    if len(set(semantics)) != 3:
        raise ValueError("camera semantics must be unique")
    if any(model not in {"gemini435_le", "gemini305"} for model in models):
        raise ValueError("camera model must be gemini435_le or gemini305")
    result = copy.deepcopy(template)
    camera_bringup = result.get("camera_bringup")
    if not isinstance(camera_bringup, dict):
        raise ValueError(f"{source} must define camera_bringup")
    for name, item, semantic in zip(
        ("cam0", "cam1", "cam2"), bindings.values(), semantics
    ):
        camera = camera_bringup.get(name)
        if not isinstance(camera, dict):
            raise ValueError(f"{source} must define camera_bringup.{name}")
        camera.update(
            serial_number=str(item["serial"]),
            semantic=semantic,
            model=str(item["model"]),
        )
    return result


def main() -> int:
    try:
        config = build_runtime_config()
        workcell = build_workcell_config()
        cameras = build_camera_config()
        hand = build_hand_config()
        OUTPUT.write_text(
            yaml.safe_dump(config, sort_keys=False, allow_unicode=True),
            encoding="utf-8",
        )
        WORKCELL_OUTPUT.write_text(
            yaml.safe_dump(workcell, sort_keys=False, allow_unicode=True),
            encoding="utf-8",
        )
        CAMERA_OUTPUT.write_text(
            yaml.safe_dump(cameras, sort_keys=False, allow_unicode=True),
            encoding="utf-8",
        )
        HAND_OUTPUT.write_text(
            yaml.safe_dump(hand, sort_keys=False, allow_unicode=True),
            encoding="utf-8",
        )
    except (OSError, ValueError, yaml.YAMLError) as error:
        print(f"Local GELLO config was not prepared: {error}", file=sys.stderr)
        return 2
    right_verified = config["right"]["motion_verified"]
    print(f"Wrote {OUTPUT}")
    print(f"Wrote {WORKCELL_OUTPUT} from local robot IPs and the repository workcell template")
    print(f"Wrote {CAMERA_OUTPUT}; preserved existing camera tuning when present")
    print(f"Wrote {HAND_OUTPUT}; retained local Franka Hand limits and synced GELLO calibration")
    print("Left GELLO settings copied from the read-only local baseline")
    print(f"Right GELLO arm follow: {'enabled' if right_verified else 'blocked pending verified mapping, direction/zero and Home'}")
    print(f"Right GELLO hand input verification: {'complete' if hand['gello']['right']['hand_input_verified'] else 'blocked pending repeated endpoint check'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
