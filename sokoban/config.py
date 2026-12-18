"""Loads config.yaml into a dict with attribute access (cfg.camera.index)."""
import copy
import os

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class Cfg(dict):
    """dict that also allows cfg.key access, recursively."""

    def __getattr__(self, key):
        try:
            return self[key]
        except KeyError as e:
            raise AttributeError(f"config key missing: {key}") from e

    def __setattr__(self, key, value):
        self[key] = value

    def __deepcopy__(self, memo):
        return Cfg(copy.deepcopy(dict(self), memo))


def _wrap(obj):
    if isinstance(obj, dict):
        return Cfg({k: _wrap(v) for k, v in obj.items()})
    if isinstance(obj, list):
        return [_wrap(v) for v in obj]
    return obj


def path(rel):
    """Path relative to the project root (where run.py lives)."""
    return rel if os.path.isabs(rel) else os.path.join(ROOT, rel)


def load(file=None):
    file = file or path("config.yaml")
    with open(file, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    cfg = _wrap(raw)
    cfg["_file"] = file
    # marker keys may be parsed as ints already; normalise heading_offset/corners keys to int
    cfg.markers["corners"] = Cfg({int(k): v for k, v in cfg.markers.corners.items()})
    cfg.markers["heading_offset"] = Cfg({int(k): v for k, v in (cfg.markers.get("heading_offset") or {}).items()})
    return cfg


def click_mode(cfg):
    return (cfg.get("field") or {}).get("calibration", "markers") == "click"


def colour_mode(cfg):
    return (cfg.get("objects") or {}).get("detect", "markers") == "colour"


def apply_lab_setup(cfg):
    """Real camera only (--sim keeps the printed-marker setup it draws itself).

    field.calibration: click  -> the arena corners are the 4 clicked field corners (field.corners),
                                 and the Petoi may use field.work_margin of floor around them.
    petoi_marker               -> use an existing marker on the Petoi (other id / dictionary).
    """
    if click_mode(cfg):
        cfg.markers["corners"] = Cfg({int(k): v for k, v in cfg.field.corners.items()})
        cfg.planner["arena_margin"] = float(cfg.field.get("work_margin", 0))
    if colour_mode(cfg):
        for n in ("cylinder", "target"):
            for k, v in (cfg.objects.get(n) or {}).items():
                cfg.markers[n][k] = v
    pm = cfg.get("petoi_marker")
    if pm and pm.get("id") is not None:
        cfg.markers.petoi["id"] = int(pm.id)
        if pm.get("dictionary"):
            cfg.markers.petoi["dictionary"] = pm.dictionary
        if pm.get("height") is not None:
            cfg.markers.petoi["height"] = pm.height
        cfg.markers.heading_offset[int(pm.id)] = pm.get("heading_offset", 0)
    return cfg


def object_ids(cfg):
    m = cfg.markers
    return {"petoi": m.petoi.id, "pocketbot": m.pocketbot.id, "cylinder": m.cylinder.id, "target": m.target.id}


def id_names(cfg):
    names = {v: k for k, v in object_ids(cfg).items()}
    for cid in cfg.markers.corners:
        names[cid] = f"corner{cid}"
    return names
