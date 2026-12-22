import cv2


def open_camera(source, jetson_decoder=False):
    if jetson_decoder:
        if not source.startswith('rtsp://') or '"' in source:
            raise ValueError('Jetson decoder requires an RTSP URL')
        pipeline = (
            f'rtspsrc location="{source}" ! rtph264depay ! h264parse ! '
            'nvv4l2decoder ! nvvidconv ! video/x-raw,format=BGRx ! '
            'videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1')
        capture = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    else:
        capture = cv2.VideoCapture(int(source) if source.isdecimal() else source)
    if not capture.isOpened():
        raise RuntimeError('Cannot open camera source. Check source and OpenCV backend.')
    return capture
