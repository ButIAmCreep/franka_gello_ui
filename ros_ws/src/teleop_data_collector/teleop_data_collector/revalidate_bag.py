from __future__ import annotations

import argparse
import hashlib
import json
import os
import time
from pathlib import Path
from typing import Any, Callable
import zipfile

import yaml

from .bag_validation import inspect_bag
from .collector_contract import recording_outcome, topic_contracts
from .channel_stats import write_channel_stats
from .archive_manifest import verify_manifest, write_manifest
from .archive_compliance import inspect_archive_structure


InspectBag = Callable[..., tuple[tuple[str, ...], dict[str, Any]]]


def revalidate_bag(
    bag_path: Path,
    *,
    trim_start_sec: float | None = None,
    trim_end_sec: float | None = None,
    inspect: InspectBag = inspect_bag,
) -> dict[str, Any]:
    bag_path = bag_path.expanduser().resolve()
    if not (bag_path / "metadata.yaml").is_file():
        raise ValueError(f"Not a ROS bag directory: {bag_path}")
    state_path = bag_path / "collection_state.json"
    if not state_path.is_file():
        raise ValueError(f"Bag is missing collection_state.json: {bag_path}")

    state = json.loads(state_path.read_text(encoding="utf-8"))
    previous_state = str(state.get("state", ""))
    if previous_state not in {"incomplete", "finalized"}:
        raise ValueError(
            f"Refusing to revalidate bag in {previous_state!r} state: {bag_path}"
        )
    raw_contract = state.get("source_topic_contract")
    contracts = topic_contracts(raw_contract)
    raw_static_contract = state.get("source_static_topic_contract") or {}
    supplemental = topic_contracts(raw_static_contract) if raw_static_contract else ()
    video_enabled = any(
        item.topic.endswith('/color/image_h264') for item in (*contracts, *supplemental)
    )
    video_profiles = _archive_video_profiles(bag_path) if video_enabled else None
    if trim_start_sec is None:
        trim_start_sec = float(state.get("trim_start_sec", 0.0))
    if trim_end_sec is None:
        trim_end_sec = float(state.get("trim_end_sec", 0.0))
    if trim_start_sec < 0.0 or trim_end_sec < 0.0:
        raise ValueError("trim values must be non-negative")
    failures, report = inspect(
        bag_path,
        contracts,
        supplemental_topics=supplemental,
        require_archive_video=video_enabled,
        archive_video_profiles=video_profiles,
        trim_start_sec=trim_start_sec,
        trim_end_sec=trim_end_sec,
        source_window_start_ns=state.get('episode_source_start_time_ns'),
        source_window_end_ns=state.get('episode_source_end_time_ns'),
    )
    has_inventory = (bag_path / "manifest.json").exists() or (bag_path / "checksums.sha256").exists()
    is_local_archive = state.get("control_config_id") == "local-dual-franka-hand-v1"
    update_inventory = has_inventory or is_local_archive
    if update_inventory:
        # Any subsequent state change invalidates the old inventory. Remove it
        # first, so a failed update cannot leave convincing but stale hashes.
        for name in ("manifest.json", "checksums.sha256"):
            (bag_path / name).unlink(missing_ok=True)
        try:
            write_channel_stats(bag_path, report, tuple(failures))
        except Exception as error:
            failures = tuple(failures) + (f"channel statistics could not be written: {error}",)
    outcome = recording_outcome(exit_code=0, stream_failures=failures)

    history = list(state.get("revalidation_history") or [])
    history.append(
        {
            "revalidated_at_ns": time.time_ns(),
            "previous_state": previous_state,
            "previous_finalized": bool(state.get("finalized", False)),
            "previous_failures": list(state.get("failures") or []),
        }
    )
    state.update(
        {
            "state": outcome.state,
            "finalized": outcome.finalized,
            "failures": list(outcome.failures),
            "validation_report": report,
            "validation_policy": "source_header_continuity_explicit_episode_window_v4",
            "trim_start_sec": trim_start_sec,
            "trim_end_sec": trim_end_sec,
            "boundary_warnings": list(report.get("boundary_warnings") or []),
            "transport_warnings": list(report.get("transport_warnings") or []),
            "revalidation_history": history,
            "updated_at_ns": time.time_ns(),
        }
    )
    _write_json_atomic(state_path, state)
    if update_inventory:
        try:
            # First write a provisional inventory so the compliance audit sees
            # the required sidecar files. The subsequent audit/state write is
            # then re-inventoried before assigning a final manifest status.
            write_manifest(bag_path, status="incomplete")
            if is_local_archive:
                compliance = inspect_archive_structure(
                    bag_path,
                    validation_report=report,
                    validation_failures=tuple(failures),
                )
                state["native_archive_compliance"] = compliance
                _write_json_atomic(state_path, state)
                write_manifest(bag_path, status="incomplete")
            compliance = state.get("native_archive_compliance") or {}
            manifest_status = (
                "complete"
                if outcome.finalized and compliance.get("status") == "complete"
                else "incomplete"
            )
            write_manifest(
                bag_path,
                status=manifest_status,
                reason="native archive compliance audit is " + str(compliance.get("status", "unavailable")),
            )
            verify_manifest(bag_path)
        except Exception as error:
            for name in ("manifest.json", "checksums.sha256"):
                (bag_path / name).unlink(missing_ok=True)
            state["state"] = "incomplete"
            state["finalized"] = False
            state["failures"] = list(state["failures"]) + [f"archive inventory failed: {error}"]
            _write_json_atomic(state_path, state)
            raise RuntimeError("archive inventory regeneration failed") from error
    return state


def _archive_video_profiles(bag_path: Path) -> dict[str, Any] | None:
    """Load the exact profile bundled with this episode, if its hash matches."""
    episode_path = bag_path / 'episode.json'
    if not episode_path.is_file():
        return None
    try:
        episode = json.loads(episode_path.read_text(encoding='utf-8'))
        if not isinstance(episode, dict):
            return None
        assets = episode.get('assets')
        if not isinstance(assets, dict):
            return None
        reference = assets.get('config_ref')
        if not isinstance(reference, dict):
            return None
        relative = Path(str(reference['path']))
        if relative.is_absolute():
            return None
        config_bundle = (bag_path / relative).resolve()
        shared_root = (bag_path.parent / '_shared').resolve()
        if shared_root not in config_bundle.parents or config_bundle.is_symlink():
            return None
        if hashlib.sha256(config_bundle.read_bytes()).hexdigest() != reference.get('sha256'):
            return None
        with zipfile.ZipFile(config_bundle) as bundle:
            profile = yaml.safe_load(bundle.read('archive_video.yaml')) or {}
        cameras = profile.get('cameras')
        return cameras if isinstance(cameras, dict) else None
    except (AttributeError, KeyError, OSError, TypeError, ValueError, zipfile.BadZipFile, yaml.YAMLError):
        return None


def _write_json_atomic(path: Path, payload: dict[str, Any]) -> None:
    temporary = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    try:
        temporary.write_text(
            json.dumps(payload, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(
        description=(
            "Revalidate completed ROS bags with source-header continuity and "
            "atomically update collection_state.json."
        )
    )
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--trim-start-sec", type=float)
    parser.add_argument("--trim-end-sec", type=float)
    args = parser.parse_args(argv)
    if args.trim_start_sec is not None and args.trim_start_sec < 0.0:
        parser.error("--trim-start-sec must be non-negative")
    if args.trim_end_sec is not None and args.trim_end_sec < 0.0:
        parser.error("--trim-end-sec must be non-negative")

    failed = False
    for bag_path in args.bags:
        try:
            state = revalidate_bag(
                bag_path,
                trim_start_sec=args.trim_start_sec,
                trim_end_sec=args.trim_end_sec,
            )
        except Exception as error:
            failed = True
            print(f"ERROR {bag_path}: {error}")
            continue
        print(
            f"{bag_path}: state={state['state']} "
            f"finalized={state['finalized']} "
            f"boundary_warnings={len(state['boundary_warnings'])} "
            f"transport_warnings={len(state['transport_warnings'])}"
        )
        for warning in state["boundary_warnings"]:
            print(f"  BOUNDARY {warning}")
        for warning in state["transport_warnings"]:
            print(f"  WARNING {warning}")
        for failure in state["failures"]:
            print(f"  FAILURE {failure}")
    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
