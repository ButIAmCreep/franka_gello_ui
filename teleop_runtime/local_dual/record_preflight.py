"""Pure preflight helpers for raw recordings; no device control."""
from __future__ import annotations
import math
from pathlib import Path
from collections.abc import Iterable, Mapping


def missing_or_stale(received: Mapping[str, float], periodic: Iterable[str],
                     now: float, max_age_sec: float) -> tuple[str, ...]:
    if not math.isfinite(now) or not math.isfinite(max_age_sec) or max_age_sec <= 0:
        raise ValueError('invalid clock or freshness limit')
    failures = []
    for topic in periodic:
        stamp = received.get(topic)
        if stamp is None:
            failures.append(f'{topic}: no message')
        elif not math.isfinite(stamp) or not 0 <= now - stamp <= max_age_sec:
            failures.append(f'{topic}: stale')
    return tuple(failures)


def validate_output_dir(output: Path, repository: Path) -> Path:
    output = output.expanduser().resolve()
    repository = repository.resolve()
    if output == repository or repository in output.parents:
        raise ValueError('recordings must be outside the code repository')
    return output
