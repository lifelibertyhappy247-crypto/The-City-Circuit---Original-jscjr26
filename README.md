# The-City-Circuit---Original-jscjr26

A tiny simulation playground for building a **City Circuit** where energetic particles can find a home at **nanometric scale** while you experiment with different **time scales** (`atto` → `micro`, plus `ps` alias support).

## What this includes

- `city_circuit.py`: core model for electrons, protons, neutrons, nano districts, and city planning.
- `tests/test_city_circuit.py`: pytest suite covering placement logic and time-scale oddities.

## Quick start

```bash
python -m pip install -r requirements-dev.txt
pytest -q
```

## Concept

- Every `NanoDistrict` has dimensions in **nm** and a max particle capacity.
- `CityCircuit.place_particles(...)` can place energetic electrons, protons, and neutrons (n's) into districts.
- `CityCircuit.place_electrons(...)` remains available for electron-only usage.
- If no district can host a particle (capacity or energy-density limit), that particle is marked `"unhoused"`.
- `CityCircuit.evolve_steps(...)` simulates elapsed time while supporting oddity multipliers.
