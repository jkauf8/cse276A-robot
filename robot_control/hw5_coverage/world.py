"""The HW5 world from config/hw5_world.yaml, in the floor frame."""
import math
from dataclasses import dataclass

import yaml


@dataclass(frozen=True)
class World:
    arena: float
    landmarks: dict
    inset: float
    end_inset: float
    spacing: float
    body: float
    start: tuple
    start_heading: float


def load_world(path):
    with open(path) as f:
        cfg = yaml.safe_load(f)
    return World(arena=cfg['arena'],
                 landmarks={int(i): tuple(p) for i, p in cfg['landmarks'].items()},
                 inset=cfg['inset'], end_inset=cfg['end_inset'], spacing=cfg['lane_spacing'], body=cfg['body_width'],
                 start=tuple(cfg['start']), start_heading=math.radians(cfg['start_heading_deg']))
