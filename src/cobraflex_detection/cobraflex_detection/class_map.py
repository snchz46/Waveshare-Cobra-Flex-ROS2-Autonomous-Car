"""
Class map: the labels of a model and the categories the detector publishes.

A class map is a YAML file next to the model (config/coco_traffic.yaml for
COCO-trained models):

    labels: [person, bicycle, car, ...]     # model output order; optional
    categories:                             # published classes, by category
      vehicle: [bicycle, car, motorcycle, bus, truck]
      traffic_sign: [stop sign]
    colors:                                 # optional, RGB in [0, 1]
      vehicle: [0.12, 0.56, 1.0]

``labels`` may be omitted for an ONNX model exported by Ultralytics, which
stores its class names in the model metadata. Classes that no category lists
are discarded by the detector. A category name is free text; the published
class_id of a detection is its model label, and the category determines the
colour in RViz and the annotated image.
"""

import ast
from typing import Dict, List, Mapping, Optional, Sequence, Tuple
import zlib

import numpy as np
import yaml


Color = Tuple[float, float, float]

DEFAULT_COLORS: Dict[str, Color] = {
    "vehicle": (0.12, 0.56, 1.00),
    "traffic_sign": (0.90, 0.10, 0.10),
    "traffic_light": (1.00, 0.70, 0.00),
    "pedestrian": (0.20, 0.80, 0.20),
}


class ClassMap:
    """Labels of a model and the category of each published class."""

    def __init__(
        self,
        labels: Sequence[str],
        categories: Mapping[str, Sequence[str]],
        colors: Optional[Mapping[str, Sequence[float]]] = None,
    ):
        """Validate the class map; raise ValueError on unknown or repeated labels."""
        self.labels: List[str] = [str(label) for label in labels]
        if not self.labels:
            raise ValueError("the class map has no labels")
        index = {label: i for i, label in enumerate(self.labels)}
        if len(index) != len(self.labels):
            raise ValueError("the labels of the class map are not unique")
        self._category_of: Dict[int, str] = {}
        unknown = []
        for category, names in (categories or {}).items():
            for name in names or []:
                name = str(name)
                if name not in index:
                    unknown.append(name)
                    continue
                class_id = index[name]
                if class_id in self._category_of:
                    raise ValueError(
                        f"label {name!r} is listed under {self._category_of[class_id]!r} "
                        f"and {category!r}"
                    )
                self._category_of[class_id] = str(category)
        if unknown:
            raise ValueError(
                f"categories list labels the model does not produce: {unknown}. "
                "Labels are matched exactly, e.g. 'stop sign' with a space for COCO."
            )
        if not self._category_of:
            raise ValueError("the class map selects no class: 'categories' is empty")
        self._colors: Dict[str, Color] = dict(DEFAULT_COLORS)
        for category, rgb in (colors or {}).items():
            values = tuple(float(v) for v in rgb)
            if len(values) != 3 or not all(0.0 <= v <= 1.0 for v in values):
                raise ValueError(f"colour of {category!r} must be three values in [0, 1]")
            self._colors[str(category)] = values

    @property
    def num_classes(self) -> int:
        """Return the number of classes of the model."""
        return len(self.labels)

    def allowed_mask(self) -> np.ndarray:
        """Return a boolean array, true for the classes that are published."""
        mask = np.zeros(self.num_classes, dtype=bool)
        mask[list(self._category_of)] = True
        return mask

    def label(self, class_id: int) -> str:
        """Return the model label of a class index."""
        return self.labels[int(class_id)]

    def category(self, class_id: int) -> Optional[str]:
        """Return the category of a class index, or None if it is not published."""
        return self._category_of.get(int(class_id))

    def categories(self) -> List[str]:
        """Return the published categories, sorted."""
        return sorted(set(self._category_of.values()))

    def published_labels(self) -> List[str]:
        """Return the labels of the published classes, in model order."""
        return [self.labels[i] for i in sorted(self._category_of)]

    def color(self, category: str) -> Color:
        """
        Return the RGB colour of a category, in [0, 1].

        Categories without a configured colour get a fixed colour derived from
        their name (CRC32, stable across runs, unlike hash()).
        """
        if category in self._colors:
            return self._colors[category]
        crc = zlib.crc32(category.encode("utf-8"))
        return (
            0.35 + 0.6 * ((crc & 0xFF) / 255.0),
            0.35 + 0.6 * (((crc >> 8) & 0xFF) / 255.0),
            0.35 + 0.6 * (((crc >> 16) & 0xFF) / 255.0),
        )


def parse_names_metadata(text: str) -> List[str]:
    """
    Return the class names that Ultralytics stores in the ONNX metadata.

    The ``names`` entry is the repr of a dict such as
    ``{0: 'person', 1: 'bicycle'}``; a list is accepted as well.
    """
    value = ast.literal_eval(text)
    if isinstance(value, dict):
        keys = sorted(int(k) for k in value)
        if keys != list(range(len(keys))):
            raise ValueError("class indices in the model metadata are not 0..n-1")
        return [str(value[k]) for k in keys]
    if isinstance(value, (list, tuple)):
        return [str(v) for v in value]
    raise ValueError(f"unsupported names metadata: {text[:80]!r}")


def load_class_map(path: str, model_labels: Optional[Sequence[str]] = None) -> ClassMap:
    """
    Load a class map YAML file.

    ``model_labels`` are the class names read from the model, used when the
    file has no ``labels`` list. A file whose ``labels`` list has a different
    length than the model's raises ValueError; equal lengths with different
    names are accepted (the file takes precedence), and the caller reports the
    difference.
    """
    with open(path, encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{path}: a mapping with 'labels' and 'categories' is expected")
    labels = data.get("labels") or model_labels
    if not labels:
        raise ValueError(
            f"{path} has no 'labels' list and the model carries no class names "
            "(TensorRT engines never do); add the labels in model output order"
        )
    if data.get("labels") and model_labels and len(data["labels"]) != len(model_labels):
        raise ValueError(
            f"{path} lists {len(data['labels'])} labels, the model has "
            f"{len(model_labels)} classes"
        )
    return ClassMap(labels, data.get("categories") or {}, data.get("colors"))
