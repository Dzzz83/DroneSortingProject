"""Bounded binary study capture pairing, independent of ROS and flight authority.

The caller owns synchronization and pins configuration/session/reset before input.
Only ``take`` decodes observations; callbacks merely validate and replace slots.
"""
from collections import OrderedDict
import copy
from dataclasses import dataclass
import hashlib
import json
import math

import numpy as np

from drone_sorting.mapping.study_capture import CaptureReadiness, validate_configuration


@dataclass(frozen=True)
class StudyImage:
    frame: str
    transport_sequence: int
    seconds: int
    nanoseconds: int
    width: int
    height: int
    encoding: str
    bigendian: int
    step: int
    data: bytes


def _integer(value, low, high):
    return type(value) is int and low <= value <= high


def transport_stride(head):
    """Only camera depth is subsampled. Range heads keep every beam."""
    if head['kind'] != 'camera':
        if 'depth_stride' in head:
            raise ValueError('study_transport_camera_stride')
        return 1
    stride = head.get('depth_stride', 4)
    if (type(stride) is not int or stride not in (2, 4)
            or head['width'] % stride or head['height'] % stride):
        raise ValueError('study_transport_camera_stride')
    return stride


class StudyTransport:
    """Exact identity join with four incomplete pairs and one live slot per head.

    A pinned run never adopts a different setup from incoming data. Reconstruct
    this object explicitly on reset/shape changes, discarding the old map too.
    """
    def __init__(self, configuration_bytes, session, reset_sequence, loaded, maximum_age=.5):
        if (not isinstance(session, str) or not session or type(loaded) is not bool
                or not _integer(reset_sequence, 0, 2147483647)
                or not math.isfinite(maximum_age) or maximum_age <= 0):
            raise ValueError('invalid_study_transport_run')
        self.configuration = json.loads(configuration_bytes)
        self.heads = validate_configuration(self.configuration)
        self.strides = {name: transport_stride(head) for name, head in self.heads.items()}
        self.configuration_sha256 = hashlib.sha256(configuration_bytes).hexdigest()
        self.readiness = CaptureReadiness(self.configuration, session, reset_sequence)
        self.loaded = loaded
        self.maximum_age = maximum_age
        self.pending = {name: OrderedDict() for name in self.heads}
        self.completed = {}
        self.frames = {'study_'+name+'_optical': name for name in self.heads}

    def _identity(self, frame, seconds, nanoseconds, now):
        name = self.frames.get(frame)
        if (name is None or not _integer(seconds, 0, 4294967295)
                or not _integer(nanoseconds, 0, 999999999)
                or not math.isfinite(now)):
            raise ValueError('invalid_study_transport_identity')
        stamp = seconds+nanoseconds/1e9
        if not 0 <= now-stamp <= self.maximum_age:
            raise ValueError('stale_or_future_study_transport')
        return name, (seconds, nanoseconds)

    def metadata(self, record, now):
        name, key = self._identity(record.get('frame'), record.get('seconds'), record.get('nanoseconds'), now)
        if (record.get('source') != name
                or not _integer(record.get('sequence'), 0, 2147483647)
                or record.get('configuration_sha256') != self.configuration_sha256
                or record.get('session') != self.readiness.session
                or record.get('reset_sequence') != self.readiness.reset_sequence
                or type(record.get('reset_sequence')) is not int
                or record.get('loaded') is not self.loaded
                or type(record.get('sample_stride')) is not int
                or record['sample_stride'] != self.strides[name]
                or record.get('acquired_utc_s') != key[0]+key[1]/1e9):
            self.readiness.unhealthy.add(name)
            raise ValueError('study_transport_metadata_mismatch')
        return self._put(name, key, 'record', copy.deepcopy(record), now)

    def image(self, image, now):
        # rospy rewrites Image.header.seq with the shared topic's transport
        # counter. Source frame + exact acquisition stamp survives that hop.
        name, key = self._identity(image.frame, image.seconds, image.nanoseconds, now)
        head = self.heads[name]
        camera = head['kind'] == 'camera'
        stride = self.strides[name]
        channels = 1 if camera else 2
        width, height = head['width']//stride, head['height']//stride
        if (not _integer(image.transport_sequence, 0, 4294967295)
                or type(image.width) is not int or type(image.height) is not int
                or (image.width, image.height) != (width, height)
                or image.encoding != ('32FC1' if camera else '32FC2')
                or not _integer(image.bigendian, 0, 1)
                or type(image.step) is not int or image.step != width*channels*4
                or not isinstance(image.data, bytes) or len(image.data) != image.step*height):
            self.readiness.unhealthy.add(name)
            raise ValueError('study_transport_image_layout')
        return self._put(name, key, 'image', image, now)

    def _put(self, name, key, part, value, now):
        pending = self.pending[name]
        # Expiration uses acquisition time, never callback arrival time.
        for old in list(pending):
            if now-(old[0]+old[1]/1e9) > self.maximum_age:
                del pending[old]
        pair = pending.setdefault(key, {})
        if part in pair:
            raise ValueError('duplicate_study_transport_part')
        pair[part] = value
        while len(pending) > 4:
            pending.popitem(last=False)
        if len(pair) != 2:
            return False
        del pending[key]
        previous = self.completed.get(name)
        accepted = self.readiness.latest.get(name)
        sequence = pair['record']['sequence']
        seconds, nanoseconds = key
        stamp = seconds+nanoseconds/1e9
        if ((previous and (sequence <= previous[0]['sequence'] or stamp <= previous[0]['acquired_utc_s']))
                or (accepted and (sequence <= accepted.sequence or stamp <= accepted.stamp))):
            self.readiness.unhealthy.add(name)
            raise ValueError('reordered_study_transport')
        self.completed[name] = pair['record'], pair['image']
        return True

    def take(self, name, now):
        """Pop one source fairly at the caller; validate again at processing time."""
        pair = self.completed.pop(name, None)
        if pair is None:
            return None
        record, image = pair
        head = self.heads[name]
        stride = self.strides[name]
        values = np.frombuffer(image.data, dtype='>f4' if image.bigendian else '<f4')
        if head['kind'] == 'camera':
            samples = np.full((head['height'], head['width']), np.nan)
            samples[::stride, ::stride] = values.reshape(image.height, image.width)
            states = None
        else:
            samples, states = values[::2], values[1::2]
        observation = self.readiness.accept(record, samples, states, now, self.maximum_age, camera_stride=stride)
        return record, observation

    def completed_stamp(self, name):
        pair = self.completed.get(name)
        return None if pair is None else (pair[0]['seconds'], pair[0]['nanoseconds'])

    def oldest_required_stamp(self, now):
        return self.readiness.oldest_required_stamp(now, self.maximum_age, self.loaded)


class StudyRgbTransport:
    """One declared camera's same-acquisition RGB plus validated depth/metadata.

    Depth validation supplies the existing calibration/pose/run/order checks.
    RGB transport counters never replace the metadata's source capture sequence.
    Four pending RGB frames and one completed depth capture bound memory/work.
    """
    def __init__(self, configuration_bytes, session, reset_sequence, loaded, source):
        self.depth = StudyTransport(configuration_bytes, session, reset_sequence, loaded)
        if source not in self.depth.heads or self.depth.heads[source]['kind'] != 'camera':
            raise ValueError('study_rgb_requires_configured_camera')
        self.source = source
        self.head = self.depth.heads[source]
        self.pending_rgb = OrderedDict()
        self.last_stamp = -math.inf

    def metadata(self, record, now):
        if record.get('source') != self.source or record.get('rgb_encoding') != 'rgb8':
            raise ValueError('study_rgb_metadata_source')
        return self.depth.metadata(record, now)

    def image(self, image, now):
        if image.frame != 'study_'+self.source+'_optical':
            raise ValueError('study_rgb_depth_source')
        return self.depth.image(image, now)

    def rgb(self, image, now):
        name, key = self.depth._identity(image.frame, image.seconds, image.nanoseconds, now)
        width, height = self.head['width'], self.head['height']
        if (name != self.source or not _integer(image.transport_sequence, 0, 4294967295)
                or type(image.width) is not int or type(image.height) is not int
                or (image.width, image.height) != (width, height) or image.encoding != 'rgb8'
                or type(image.step) is not int or image.step != width*3 or not _integer(image.bigendian, 0, 0)
                or not isinstance(image.data, bytes) or len(image.data) != width*height*3):
            raise ValueError('study_rgb_layout')
        stamp = key[0]+key[1]/1e9
        if stamp <= self.last_stamp or key in self.pending_rgb:
            raise ValueError('reordered_or_duplicate_study_rgb')
        for old in list(self.pending_rgb):
            if now-(old[0]+old[1]/1e9) > self.depth.maximum_age:
                del self.pending_rgb[old]
        self.pending_rgb[key] = image
        while len(self.pending_rgb) > 4:
            self.pending_rgb.popitem(last=False)

    def take(self, now):
        triple = self.take_rgbd(now)
        return None if triple is None else triple[:2]

    def take_rgbd(self, now):
        key = self.depth.completed_stamp(self.source)
        if key is None or key not in self.pending_rgb:
            return None
        rgb = self.pending_rgb.pop(key)
        depth_image = self.depth.completed[self.source][1]
        pair = self.depth.take(self.source, now)
        if pair is None:
            return None
        record, _observation = pair
        self.last_stamp = record['acquired_utc_s']
        return record, rgb, depth_image
