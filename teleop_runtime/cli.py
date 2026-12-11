#!/usr/bin/env python3
import argparse
import os
import signal
import sys
from pathlib import Path

from pico_bimanual_franka_teleop.env_guard import ensure_ros_free_process

ensure_ros_free_process()

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import subprocess
from pico_bimanual_franka_teleop.config import load_config
from pico_bimanual_franka_teleop.hardware import DualFr3HardwareTeleop
from pico_bimanual_franka_teleop.preset_ik_client import invoke_preset_ik
from pico_bimanual_franka_teleop.relative_action import load_preset_actions
from operator_tasks import DEFAULT_OPERATOR_TASK, require_operator_task
from operator_hand_poses import HandHomeStore


def _invoke_trigger_service(service: str, timeout: float = 120.0) -> tuple[bool, str]:
    completed = subprocess.run(
        [
            "docker", "compose", "run", "--rm", "tools",
            "ros2", "service", "call", service, "std_srvs/srv/Trigger", "{}",
        ],
        cwd=REPO_ROOT / "docker",
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    output = (completed.stdout + completed.stderr).strip()
    succeeded = completed.returncode == 0 and "success=True" in completed.stdout
    return succeeded, output[-400:]


def invoke_reset(
    side: str | None = None, task: str = DEFAULT_OPERATOR_TASK
) -> tuple[bool, str]:
    """Call /reset_to_initial_pose (optionally one side) via the container.

    The operator process is deliberately ROS-free (env_guard), so the reset goes
    through the same `docker compose run` path the runbook documents. The
    trajectory itself can take ~20 s for large displacements, plus container
    startup; the timeout is generous because killing the call does not stop the
    controller-side trajectory anyway.
    """
    selected = require_operator_task(task)
    service = f"/reset_to_home/{selected}" + (f"/{side}" if side else "")
    return _invoke_trigger_service(service)


def invoke_capture_home(
    side: str, task: str = DEFAULT_OPERATOR_TASK
) -> tuple[bool, str]:
    """Persist one arm's current measured joints through its ROS service."""
    if side not in ("left", "right"):
        raise ValueError(f"invalid Home capture side: {side}")
    selected = require_operator_task(task)
    return _invoke_trigger_service(
        f"/capture_home/{selected}/{side}", timeout=30.0
    )


def invoke_ready(action: str) -> tuple[bool, str]:
    if action not in {"capture", "move"}:
        raise ValueError(f"invalid Ready action: {action}")
    service = "/capture_ready" if action == "capture" else "/reset_to_ready"
    return _invoke_trigger_service(service, timeout=30.0 if action == "capture" else 120.0)


def invoke_ready_to_home(task: str) -> tuple[bool, str]:
    return _invoke_trigger_service(
        f"/ready_to_home/{require_operator_task(task)}", timeout=180.0
    )


def main() -> None:
    # Bash starts asynchronous commands with SIGINT ignored when job control
    # is disabled. run_operator.sh deliberately backgrounds this process, so
    # explicitly restore an interrupt handler here; an ignored disposition is
    # inherited across exec and otherwise makes the supervisor wait for its
    # timeout before killing an otherwise healthy backend. Route SIGTERM
    # through the same KeyboardInterrupt/finally cleanup as Ctrl-C.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)

    parser = argparse.ArgumentParser(
        description=(
            "Unified FR3 and LinkerHand teleoperation. GELLO supplies incremental "
            "arm joints by default; legacy pose sources remain available. PICO "
            "optical tracking or MANUS may supply hand poses independently."
        )
    )
    parser.add_argument("--config", required=True)
    parser.add_argument(
        "--arm-source",
        required=True,
        choices=("gello",),
    )
    parser.add_argument(
        "--gello-config",
        default=str(REPO_ROOT / "config" / "modes" / "gello.yaml"),
        help="dual GELLO identities, directions, and incremental-control limits",
    )
    parser.add_argument(
        "--local-right-gripper-read-only",
        action="store_true",
        help="read right GELLO motor 8 without torque; right-arm follow also requires right.motion_verified in the selected GELLO config",
    )
    parser.add_argument(
        "--local-right-gripper-telemetry",
        action="store_true",
        help="send right GELLO gripper samples to loopback; requires read-only mode",
    )
    parser.add_argument(
        "--local-right-gripper-secret",
        type=Path,
        default=None,
        help="private local secret file for signed gripper telemetry",
    )
    parser.add_argument(
        "--preset-config",
        default=str(REPO_ROOT / "config" / "preset_actions.yaml"),
        help="Q/W/E preset action slot configuration",
    )
    parser.add_argument(
        "--preset-data-root",
        default=os.environ.get("TELEOP_DATA_ROOT", str(REPO_ROOT / "data")),
        help="host TELEOP_DATA_ROOT containing arm_ui/actions",
    )
    parser.add_argument("--control-host", default="127.0.0.1")
    parser.add_argument(
        "--control-port",
        type=int,
        default=5590,
        help="JSON-TCP operator control port; the PySide6 GUI "
        "(apps/operator_gui) connects here (default: 5590)",
    )
    # Hand options are CLI arguments rather than YAML, matching how --arm-source is
    # handled: what is being driven is an explicit choice per run, and this keeps
    # existing configuration files valid.
    parser.add_argument(
        "--debug-log",
        default=None,
        help="write one JSONL row per control tick, capturing tracker pose, "
        "mapped target, commanded and measured state, for offline analysis of "
        "following quality",
    )
    parser.add_argument(
        "--hand-source",
        default="none",
        choices=("none",),
        help="hand source integrated into this operator process (default: none)",
    )
    args = parser.parse_args()
    if args.local_right_gripper_read_only and args.arm_source != "gello":
        parser.error("--local-right-gripper-read-only requires --arm-source gello")
    if args.local_right_gripper_telemetry and not args.local_right_gripper_read_only:
        parser.error("--local-right-gripper-telemetry requires --local-right-gripper-read-only")
    if args.local_right_gripper_telemetry and args.hand_source != "none":
        parser.error("local gripper telemetry requires --hand-source none")
    if args.local_right_gripper_telemetry and args.local_right_gripper_secret is None:
        parser.error("local gripper telemetry requires --local-right-gripper-secret")
    preset_actions = load_preset_actions(
        args.preset_config, args.preset_data_root
    )
    debug_logger = None
    if args.debug_log:
        from pico_bimanual_franka_teleop.debug_log import FollowDebugLogger

        debug_logger = FollowDebugLogger(args.debug_log)
        print(f"debug log -> {args.debug_log}")

    config = load_config(args.config)

    from pico_bimanual_franka_teleop.control_server import (
        OperatorConsole,
        OperatorControlServer,
    )

    ui = OperatorConsole()
    server = OperatorControlServer((args.control_host, args.control_port), ui)
    server.start()
    print(
        f"operator control server on {args.control_host}:{args.control_port} "
        "- connect the GUI (apps/operator_gui) to engage"
    )

    arm_source = None
    hands = None
    local_gripper_sender = None
    try:
        from adapters.gello import DualGelloJointInput, load_gello_config

        gello_config = load_gello_config(args.gello_config)
        arm_source = DualGelloJointInput(
            gello_config, ui,
            read_right_gripper=args.local_right_gripper_read_only,
            right_motion_verified=(gello_config.right.motion_verified
                                   if args.local_right_gripper_read_only else None),
        )
        if args.local_right_gripper_telemetry:
            from teleop_runtime.local_dual.input_sender import InputSender, load_secret_file
            local_gripper_sender = InputSender(arm_source, ui, secret=load_secret_file(args.local_right_gripper_secret))
            local_gripper_sender.start()
            print("right GELLO gripper read-only telemetry -> 127.0.0.1:5603")
        teleop = DualFr3HardwareTeleop(
            command_host=config.udp.command_host,
            command_port=config.udp.command_port,
            state_host=config.udp.state_host,
            state_port=config.udp.state_port,
            state_timeout=config.udp.state_timeout,
            translation_scale=config.host.translation_scale,
            rotation_scale=config.host.rotation_scale,
            control_rate=config.host.control_rate,
            max_joint_speed=config.host.max_joint_speed,
            robot_state_wait_timeout=config.host.robot_state_wait_timeout,
            arm_source=arm_source,
            operator=ui,
            hands=hands,
            debug_logger=debug_logger,
            reset_invoker=invoke_reset,
            capture_home_invoker=invoke_capture_home,
            ready_invoker=invoke_ready,
            ready_to_home_invoker=invoke_ready_to_home,
            hand_home_store=HandHomeStore(args.preset_data_root),
            preset_actions=preset_actions,
            preset_solver=lambda preset: invoke_preset_ik(
                preset, max_joint_speed=config.host.max_joint_speed
            ),
        )
        # A legacy terminal-backed input's `q` (and Ctrl-C) surface as
        # KeyboardInterrupt. Operator GUI `Q` is a preset request and never
        # reaches this path. run() has already closed hardware by this point.
        try:
            teleop.run()
        except KeyboardInterrupt:
            pass
    finally:
        try:
            if hands is not None:
                hands.close()
            if local_gripper_sender is not None:
                local_gripper_sender.close()
            if arm_source is not None:
                arm_source.close()
        finally:
            try:
                server.close()
            finally:
                if debug_logger is not None:
                    debug_logger.close()
    print("\nteleop stopped")


if __name__ == "__main__":
    main()
