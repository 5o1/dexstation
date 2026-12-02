"""The calibrated v4.4 ego view, applied only to independent render replicas."""
import numpy as np


def color_to_rgb8(picture):
    """Preserve clip/scale/round pixels using contiguous RGB ufunc inputs."""
    import cv2
    rgb = cv2.cvtColor(picture, cv2.COLOR_RGBA2RGB)
    if rgb.dtype == np.uint8:
        return rgb
    np.clip(rgb, 0., 1., out=rgb)
    np.multiply(rgb, 255, out=rgb)
    np.rint(rgb, out=rgb)
    return rgb.astype(np.uint8)



def render_target_rgb8(picture):
    """Fuse scaling and saturation for the renderer's float32 color target."""
    import cv2
    if picture.dtype == np.float32:
        picture = cv2.addWeighted(picture, 255., picture, 0., 0., dtype=cv2.CV_8U)
    return color_to_rgb8(picture)
