"""Read-only RGB inference contract for the study; no localization or movement."""
import http.client
import json
import math


def validate_detections(payload, sequence, width, height):
    if not isinstance(payload, dict) or payload.get('sequence') != str(sequence) or not isinstance(payload.get('detections'), list):
        raise ValueError('Detector response does not match study acquisition')
    if len(payload['detections']) > 1000:
        raise ValueError('Too many detector boxes')
    detections = []
    for detection in payload['detections']:
        box, confidence = detection['xyxy'], detection['confidence']
        if not isinstance(box, list) or len(box) != 4:
            raise ValueError('Invalid detector box')
        if any(type(value) not in (int, float) or not math.isfinite(value) for value in box+[confidence]):
            raise ValueError('Nonfinite detector box/confidence')
        left, top, right, bottom = box
        if not 0 <= left < right <= width or not 0 <= top < bottom <= height or not 0 <= confidence <= 1:
            raise ValueError('Detector box outside image or confidence range')
        detections.append(dict(xyxy=box, confidence=confidence))
    return detections


def detect_rgb(rgb, sequence, port):
    """Use the existing loopback detector protocol, retaining source sequence."""
    connection = http.client.HTTPConnection('127.0.0.1', port, timeout=2)
    try:
        connection.request('POST', '/detect', body=rgb.data, headers={
            'X-Width': str(rgb.width), 'X-Height': str(rgb.height), 'X-Sequence': str(sequence)})
        response = connection.getresponse()
        if response.status != 200:
            raise OSError('Detector HTTP status '+str(response.status))
        body = response.read(1024*1024+1)
        if len(body) > 1024*1024:
            raise ValueError('Detector response exceeds bounded size')
        return validate_detections(json.loads(body), sequence, rgb.width, rgb.height)
    finally:
        connection.close()


def localize_sampled(record, depth, detections, area, heights):
    """Use the transmitted pixel centres exactly. No interpolated depth."""
    from drone_sorting.mapping.observations import vector
    from drone_sorting.perception.package_localization import localize_detections
    from drone_sorting.perception.package_grasp import estimate_grasp

    stride = record['sample_stride']
    intrinsics = [value/stride for value in record['intrinsics'][:6]] + [0, 0, 1]
    scaled = [dict(item, xyxy=[v/stride for v in item['xyxy']]) for item in detections]
    camera = ((depth.width, depth.height, depth.step, depth.bigendian, depth.data),
              intrinsics, vector(record['position']), vector(record['rotation'], 'xyzw'), area, heights)
    result = localize_detections(scaled, *camera)
    for candidate in result['candidates']:
        candidate['grasp'] = estimate_grasp(candidate['bbox'], *camera)
    return result
