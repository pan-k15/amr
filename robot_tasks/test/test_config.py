"""Static checks: every route references known stations; the dock entry has what mission_runner needs."""
import os

import yaml

CFG = os.path.join(os.path.dirname(__file__), "..", "config")


def test_routes_reference_known_stations():
    cfg = yaml.safe_load(open(os.path.join(CFG, "stations.yaml")))
    for name, legs in cfg["routes"].items():
        assert legs, name
        assert set(legs) <= set(cfg["stations"]), name


def test_dock_entry():
    dock = yaml.safe_load(open(os.path.join(CFG, "stations.yaml")))["stations"]["dock"]
    assert dock["dock_id"] and dock["dock_type"]


def test_default_route_exists():
    tasks = yaml.safe_load(open(os.path.join(CFG, "tasks.yaml")))
    routes = yaml.safe_load(open(os.path.join(CFG, "stations.yaml")))["routes"]
    assert tasks["mission_runner"]["ros__parameters"]["default_route"] in routes
