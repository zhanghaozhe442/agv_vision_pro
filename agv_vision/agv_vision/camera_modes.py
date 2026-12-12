"""Native image sizes for the calibrated main camera modes."""

from agv_vision.runtime_config import get_section

MAIN_CAMERA_SIZES = {
    320: (320, 240),
    640: (640, 480),
    1920: (1920, 1080),
}
_camera_config = get_section('camera')
DEFAULT_MAIN_CAMERA_RES = _camera_config['main_camera_res']
ROI_REFERENCE_RES = _camera_config['roi_reference_res']
for _key in ('main_camera_res', 'roi_reference_res'):
    _resolution = _camera_config[_key]
    if type(_resolution) is not int or _resolution not in MAIN_CAMERA_SIZES:
        raise ValueError(f'camera.{_key} 必须是 {tuple(MAIN_CAMERA_SIZES)} 中的整数')


def scale_camera_roi(roi, frame_size):
    """Convert a configured pixel rectangle into the selected camera frame."""
    reference_width, reference_height = MAIN_CAMERA_SIZES[ROI_REFERENCE_RES]
    if (not isinstance(roi, (list, tuple)) or len(roi) != 4
            or any(type(value) is not int for value in roi)):
        raise ValueError(f'ROI 必须是四个整数 [x, y, w, h]，当前为 {roi}')
    x, y, w, h = roi
    if x < 0 or y < 0 or w <= 0 or h <= 0 or x + w > reference_width or y + h > reference_height:
        raise ValueError(f'ROI {roi} 超出参考画面 {reference_width}×{reference_height}')
    width, height = frame_size
    left = round(x * width / reference_width)
    top = round(y * height / reference_height)
    right = round((x + w) * width / reference_width)
    bottom = round((y + h) * height / reference_height)
    if right <= left or bottom <= top:
        raise ValueError(f'ROI {roi} 换算到 {width}×{height} 后为空')
    return [left, top, right - left, bottom - top]
