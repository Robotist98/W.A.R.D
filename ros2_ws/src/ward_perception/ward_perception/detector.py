def load_detector(path):
    if not path.is_file():
        raise ValueError('Supply model_path pointing to local YOLO weights')
    from ultralytics import YOLO
    return YOLO(str(path), task='detect')
