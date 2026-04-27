import pytest

from city_circuit import CityCircuit, Electron, NanoDistrict, Neutron, Proton


def test_places_energetic_es_into_available_districts():
    downtown = NanoDistrict("Downtown", width_nm=4, height_nm=4, max_particles=3)
    riverside = NanoDistrict("Riverside", width_nm=5, height_nm=5, max_particles=2)
    city = CityCircuit([downtown, riverside], time_scale="nano")

    electrons = [
        Electron("e1", 3.0),
        Electron("e2", 2.5),
        Electron("e3", 1.5),
    ]

    assignments = city.place_electrons(electrons)

    assert assignments["e1"] in {"Downtown", "Riverside"}
    assert assignments["e2"] in {"Downtown", "Riverside"}
    assert assignments["e3"] in {"Downtown", "Riverside"}
    assert assignments["e1"] != "unhoused"
    assert assignments["e2"] != "unhoused"
    assert assignments["e3"] != "unhoused"


def test_add_proton_neutron_ps_flow_and_particle_housing():
    core = NanoDistrict("Core", width_nm=3, height_nm=3, max_particles=3)
    city = CityCircuit([core], time_scale="ps")

    assignments = city.place_particles([Electron("e", 2.0), Proton("p", 1.0), Neutron("n", 1.0)])

    assert assignments == {"e": "Core", "p": "Core", "n": "Core"}
    assert city.dt_seconds == 1e-12


def test_unhoused_when_energy_density_limit_exceeded():
    tiny = NanoDistrict("Tiny", width_nm=1, height_nm=1, max_particles=10)
    city = CityCircuit([tiny])

    assignments = city.place_particles([Electron("e-hot", 9.0)])

    assert assignments["e-hot"] == "unhoused"


@pytest.mark.parametrize(
    "time_scale,expected_dt",
    [
        ("atto", 1e-18),
        ("femto", 1e-15),
        ("pico", 1e-12),
        ("ps", 1e-12),
        ("nano", 1e-9),
        ("micro", 1e-6),
    ],
)
def test_all_supported_time_scales(time_scale, expected_dt):
    city = CityCircuit([NanoDistrict("Core", width_nm=5, height_nm=5, max_particles=5)], time_scale=time_scale)
    assert city.dt_seconds == expected_dt


def test_evolve_steps_handles_oddities_with_factor():
    city = CityCircuit([NanoDistrict("Core", width_nm=5, height_nm=5, max_particles=5)], time_scale="femto")
    elapsed = city.evolve_steps(steps=7, oddity_factor=1.5)
    assert elapsed == pytest.approx(7 * 1e-15 * 1.5)


def test_negative_steps_are_rejected():
    city = CityCircuit([NanoDistrict("Core", width_nm=5, height_nm=5, max_particles=5)])
    with pytest.raises(ValueError):
        city.evolve_steps(-1)
