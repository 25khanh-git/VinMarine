"""Pick the flare (pole) to hit (front camera).

Set the colour for this run, e.g. target_classes:="['red_flare']".
Order in the list = priority when several are visible.
"""
from rov_sensors.target_utils import ClassTargetNode, spin


class PoleDetector(ClassTargetNode):
    def __init__(self):
        super().__init__('pole_detector',
                         ['orange_flare', 'red_flare', 'yellow_flare', 'blue_flare'])


def main():
    spin(PoleDetector)
