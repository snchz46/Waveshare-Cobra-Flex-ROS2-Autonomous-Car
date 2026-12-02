"""Requirements and conflicts between launches, and the plan that resolves them.

launches.yaml declares, per launch, the launches it needs running first
(requires; "a | b" accepts either) and those it cannot run beside
(conflicts). Two more conflicts need no declaration: two launches that drive
the robot (both publish /cmd_vel, and nothing arbitrates between them) and
two launches that start Gazebo.

Free of Qt imports, so that the planning is testable without a display.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from cobraflex_launch_gui.model import Launch


def parse_requires(raw) -> List[List[str]]:
    """Return the requirements of a metadata value as lists of alternatives.

    Each entry is a launch key or several joined by "|" ("a | b"), or a list
    of keys; an empty or malformed entry is dropped.
    """
    out: List[List[str]] = []
    for entry in raw or []:
        if isinstance(entry, str):
            options = [k.strip() for k in entry.split("|")]
        elif isinstance(entry, (list, tuple)):
            options = [str(k).strip() for k in entry]
        else:
            continue
        options = [k for k in options if k]
        if options:
            out.append(options)
    return out


def is_up(launch: Launch) -> bool:
    """Return whether a launch counts as running for its dependants."""
    return launch.state == "running"


def conflict_reason(a: Launch, b: Launch) -> str:
    """Return why two launches cannot run together, or "" when they can."""
    if a is b:
        return ""
    if b.key in a.conflicts or a.key in b.conflicts:
        return "declared incompatible in launches.yaml"
    if a.moves_robot and b.moves_robot:
        return "both publish /cmd_vel"
    if a.starts_gazebo and b.starts_gazebo:
        return "both start Gazebo"
    return ""


@dataclass
class RunPlan:
    """What has to happen before a launch can start cleanly."""

    target: Launch
    #: Requirements to start first, in order; the target is not included.
    start: List[Launch] = field(default_factory=list)
    #: Running launches to stop first, with the reason.
    stop: List[Tuple[Launch, str]] = field(default_factory=list)
    #: Requirements that no discovered launch file satisfies, as "a | b".
    unavailable: List[str] = field(default_factory=list)

    @property
    def clean(self) -> bool:
        """Return whether the launch can start as it is."""
        return not (self.start or self.stop or self.unavailable)


def plan_run(target: Launch, launches: List[Launch]) -> RunPlan:
    """Plan the start of target: requirements first, conflicting launches stopped.

    An unmet requirement is satisfied by its first alternative that exists,
    whose own requirements are resolved first. The conflicts are checked
    against every launch that will run, the requirements included.
    """
    by_key: Dict[str, Launch] = {la.key: la for la in launches}
    plan = RunPlan(target)
    visiting: List[str] = []

    def resolve(la: Launch) -> None:
        visiting.append(la.key)
        for options in la.requires:
            present = [by_key[k] for k in options if k in by_key]
            if any(is_up(p) or p in plan.start for p in present):
                continue
            choice: Optional[Launch] = next((p for p in present if p.key not in visiting), None)
            if choice is None:
                label = " | ".join(options)
                if label not in plan.unavailable:
                    plan.unavailable.append(label)
                continue
            resolve(choice)
            if choice not in plan.start:
                plan.start.append(choice)
        visiting.pop()

    resolve(target)
    starting = [*plan.start, target]
    for running in launches:
        if not is_up(running) or running in starting:
            continue
        for la in starting:
            reason = conflict_reason(la, running)
            if reason:
                plan.stop.append((running, f"{reason} ({la.name})" if la is not target
                                  else reason))
                break
    return plan
