"""City Circuit: a tiny simulation for energetic particles at nanometric scale."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Union


_ALLOWED_TIME_SCALES = {
    "atto": 1e-18,
    "femto": 1e-15,
    "pico": 1e-12,
    "ps": 1e-12,
    "nano": 1e-9,
    "micro": 1e-6,
}


@dataclass(frozen=True)
class Electron:
    """Represents an energetic electron looking for a district in the city."""

    identifier: str
    energy_ev: float

    def __post_init__(self) -> None:
        if self.energy_ev <= 0:
            raise ValueError("Electron energy must be positive.")


@dataclass(frozen=True)
class Proton:
    """Represents an energetic proton that can be housed in the same city."""

    identifier: str
    energy_ev: float

    def __post_init__(self) -> None:
        if self.energy_ev <= 0:
            raise ValueError("Proton energy must be positive.")


@dataclass(frozen=True)
class Neutron:
    """Represents an energetic neutron (n) that can be housed in the city."""

    identifier: str
    energy_ev: float

    def __post_init__(self) -> None:
        if self.energy_ev <= 0:
            raise ValueError("Neutron energy must be positive.")


Particle = Union[Electron, Proton, Neutron]


@dataclass
class NanoDistrict:
    """District sized in nanometers with bounded particle capacity."""

    name: str
    width_nm: float
    height_nm: float
    max_particles: int
    residents: List[Particle] = field(default_factory=list)

    def __post_init__(self) -> None:
        if self.width_nm <= 0 or self.height_nm <= 0:
            raise ValueError("District dimensions must be positive nanometer values.")
        if self.max_particles <= 0:
            raise ValueError("District capacity must be positive.")

    @property
    def area_nm2(self) -> float:
        return self.width_nm * self.height_nm

    @property
    def occupancy(self) -> int:
        return len(self.residents)

    @property
    def available_slots(self) -> int:
        return max(0, self.max_particles - self.occupancy)

    def can_host(self, particle: Particle) -> bool:
        """Host particles if there's room and their energy density is compatible."""
        if self.available_slots <= 0:
            return False
        projected_total = sum(p.energy_ev for p in self.residents) + particle.energy_ev
        return (projected_total / self.area_nm2) <= 8.0

    def add_particle(self, particle: Particle) -> None:
        if not self.can_host(particle):
            raise ValueError(f"District {self.name} cannot host particle {particle.identifier}.")
        self.residents.append(particle)


class CityCircuit:
    """A city planner for energetic particles with configurable time scales."""

    def __init__(self, districts: Iterable[NanoDistrict], time_scale: str = "nano") -> None:
        self.districts: List[NanoDistrict] = list(districts)
        if not self.districts:
            raise ValueError("At least one district is required.")
        if time_scale not in _ALLOWED_TIME_SCALES:
            raise ValueError(f"Unsupported time scale '{time_scale}'.")
        self.time_scale = time_scale

    @property
    def dt_seconds(self) -> float:
        return _ALLOWED_TIME_SCALES[self.time_scale]

    def place_particles(self, particles: Iterable[Particle]) -> Dict[str, str]:
        """Greedy placement into districts with most remaining slots first."""
        assignments: Dict[str, str] = {}
        for particle in particles:
            placed = False
            for district in sorted(self.districts, key=lambda d: d.available_slots, reverse=True):
                if district.can_host(particle):
                    district.add_particle(particle)
                    assignments[particle.identifier] = district.name
                    placed = True
                    break
            if not placed:
                assignments[particle.identifier] = "unhoused"
        return assignments

    def place_electrons(self, electrons: Iterable[Electron]) -> Dict[str, str]:
        """Backward-compatible helper for electron-only placement."""
        return self.place_particles(electrons)

    def evolve_steps(self, steps: int, oddity_factor: float = 1.0) -> float:
        """Return simulated elapsed time for odd time-scale behavior experimentation."""
        if steps < 0:
            raise ValueError("steps must be non-negative")
        if oddity_factor <= 0:
            raise ValueError("oddity_factor must be positive")
        return steps * self.dt_seconds * oddity_factor
