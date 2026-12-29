"""PhysX surface drive adapter for the validated stage-3 USD scene.

Receive existing USD attributes configured by simulation.scene.compose. Inject
Gf.Vec3f at runtime so that adapter unit tests need no OpenUSD installation.
"""
from __future__ import annotations

from collections.abc import Callable, Mapping

from .interface import TrackCommand


class PhysxSurfaceVelocityBackend:
    """Translate track commands to local +Y USD surface-velocity attributes."""

    def __init__(self, attrs: Mapping, vector_factory: Callable):
        if set(attrs) != {"PosX", "NegX"}:
            raise ValueError("Expected exactly PosX and NegX track attributes")
        self._attrs = dict(attrs)
        self._vector = vector_factory

    def write(self, command: TrackCommand) -> None:
        errors = []
        # Attempt both sides even if one fails. DifferentialDrive handles
        # immediate zeroing and latches the failure before another physics step.
        for side, speed in (("PosX", command.pos_x_mps), ("NegX", command.neg_x_mps)):
            try:
                if self._attrs[side].Set(self._vector(0, speed, 0)) is False:
                    raise RuntimeError("USD Set returned False")
            except Exception as exc:
                errors.append(f"{side}: {exc}")
        if errors:
            raise RuntimeError("Surface velocity write failed: " + "; ".join(errors))
