"""Split live color exposure completion from the host pixel download."""
import time


class LiveColor:
    def __init__(self, scene):
        self.copy_to_host = None
        self.host = None
        if scene.render_system.device.is_cuda():
            from ctypes import CDLL, c_int, c_size_t, c_uint64, c_void_p

            copy = CDLL('libcuda.so.1').cuMemcpyDtoH_v2
            copy.argtypes = c_void_p, c_uint64, c_size_t
            copy.restype = c_int
            self.copy_to_host = copy

    def expose(self, camera, ready):
        start = time.monotonic_ns()
        camera.take_picture()
        submitted = time.monotonic_ns()
        if self.copy_to_host is None:
            # Other Vulkan devices expose completion only through CPU readback.
            color = camera.get_picture('Color')
            ready(start, submitted, time.monotonic_ns())
            return color

        # SAPIEN waits for rendering and the device-side image copy here.
        color = camera.get_picture_cuda('Color')
        ready(start, submitted, time.monotonic_ns())
        import numpy as np

        shape, dtype = tuple(color.shape), np.dtype(color.typestr)
        if self.host is None or self.host.shape != shape or self.host.dtype != dtype:
            self.host = np.empty(shape, dtype)
        result = self.copy_to_host(self.host.ctypes.data, color.ptr, self.host.nbytes)
        if result:
            raise RuntimeError(f'CUDA color download failed with error {result}')
        return self.host
