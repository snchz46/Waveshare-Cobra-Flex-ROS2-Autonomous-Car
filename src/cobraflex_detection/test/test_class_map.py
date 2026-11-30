"""Unit tests of the class map and of the label metadata of Ultralytics models."""

from pathlib import Path

import pytest

from cobraflex_detection.class_map import ClassMap, load_class_map, parse_names_metadata


CONFIG = Path(__file__).resolve().parents[1] / "config"


def test_shipped_coco_class_map():
    cmap = load_class_map(str(CONFIG / "coco_traffic.yaml"))
    assert cmap.num_classes == 80
    assert cmap.label(2) == "car" and cmap.label(11) == "stop sign"
    assert cmap.category(2) == "vehicle"
    assert cmap.category(11) == "traffic_sign"
    assert cmap.category(0) is None  # person is not published by default
    assert cmap.allowed_mask().sum() == 7
    assert cmap.categories() == ["traffic_light", "traffic_sign", "vehicle"]


def test_labels_from_the_model_when_the_file_has_none(tmp_path):
    path = tmp_path / "lab.yaml"
    path.write_text("categories:\n  vehicle: [cobraflex]\n  traffic_sign: [stop, give_way]\n")
    cmap = load_class_map(str(path), ["cobraflex", "stop", "give_way", "priority_road"])
    assert cmap.published_labels() == ["cobraflex", "stop", "give_way"]
    with pytest.raises(ValueError):
        load_class_map(str(path))  # neither the file nor the model has labels


def test_label_count_must_match_the_model(tmp_path):
    path = tmp_path / "bad.yaml"
    path.write_text("labels: [a, b]\ncategories:\n  x: [a]\n")
    with pytest.raises(ValueError):
        load_class_map(str(path), ["a", "b", "c"])


def test_invalid_class_maps_are_rejected():
    with pytest.raises(ValueError):
        ClassMap(["car"], {"vehicle": ["stop_sign"]})  # unknown label
    with pytest.raises(ValueError):
        ClassMap(["car"], {"vehicle": ["car"], "other": ["car"]})  # two categories
    with pytest.raises(ValueError):
        ClassMap(["car"], {})  # nothing published
    with pytest.raises(ValueError):
        ClassMap(["car", "car"], {"vehicle": ["car"]})  # duplicate labels
    with pytest.raises(ValueError):
        ClassMap(["car"], {"vehicle": ["car"]}, {"vehicle": [1.0, 2.0, 0.0]})


def test_colours():
    cmap = ClassMap(["car", "stop"], {"vehicle": ["car"], "lab_sign": ["stop"]},
                    {"vehicle": [0.0, 0.0, 1.0]})
    assert cmap.color("vehicle") == (0.0, 0.0, 1.0)
    derived = cmap.color("lab_sign")
    assert derived == cmap.color("lab_sign")  # stable
    assert all(0.0 <= c <= 1.0 for c in derived)


def test_ultralytics_names_metadata():
    assert parse_names_metadata("{0: 'person', 1: 'bicycle', 2: 'stop sign'}") == [
        "person", "bicycle", "stop sign",
    ]
    assert parse_names_metadata("['a', 'b']") == ["a", "b"]
    with pytest.raises(ValueError):
        parse_names_metadata("{0: 'a', 2: 'b'}")
