"""Pick the drum to drop into (down camera).

target_classes:="['blue_drum']"            only the blue drum
target_classes:="['red_drum','blue_drum']" prefer red, fall back to blue
"""
from rov_sensors.target_utils import ClassTargetNode, spin


class BucketDetector(ClassTargetNode):
    def __init__(self):
        super().__init__('bucket_detector', ['blue_drum', 'red_drum'])


def main():
    spin(BucketDetector)
