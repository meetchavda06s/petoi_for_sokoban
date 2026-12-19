"""Loads config.yaml into a dict with attribute access (cfg.camera.index)."""
import os

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class Cfg(dict):
    def __getattr__(self, key):
        try:
            return self[key]
        except KeyError as e:
            raise AttributeError(f"config key missing: {key}") from e


def _wrap(obj):
    if isinstance(obj, dict):
        return Cfg({k: _wrap(v) for k, v in obj.items()})
    if isinstance(obj, list):
        return [_wrap(v) for v in obj]
    return obj


def path(rel):
    """Path relative to the project folder."""
    return rel if os.path.isabs(rel) else os.path.join(ROOT, rel)


def load(file=None):
    with open(file or path("config.yaml"), "r", encoding="utf-8") as f:
        return _wrap(yaml.safe_load(f))
