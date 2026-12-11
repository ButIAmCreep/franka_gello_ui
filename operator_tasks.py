"""Stable task identifiers shared by the operator and recording UIs."""

from __future__ import annotations


OPERATOR_TASKS = {
    "ice_cream": "挖冰淇淋",
}
DEFAULT_OPERATOR_TASK = "ice_cream"


def require_operator_task(value: object) -> str:
    task = str(value)
    if task not in OPERATOR_TASKS:
        raise ValueError(f"unknown operator task: {task!r}")
    return task
