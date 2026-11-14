"""TensorRT 8.x fixed-shape YOLO execution; decoding stays in YoloDetector."""

import ctypes
import threading

import numpy as np


class TensorRTRunner:
    def __init__(self, model_path):
        import tensorrt as trt

        self._lock = threading.RLock()
        self._pointers = []
        self._closed = False
        self._cuda = ctypes.CDLL('libcudart.so')
        for name, arguments in (
                ('cudaSetDevice', [ctypes.c_int]),
                ('cudaMalloc', [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]),
                ('cudaFree', [ctypes.c_void_p]),
                ('cudaMemcpy', [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int])):
            function = getattr(self._cuda, name)
            function.restype = ctypes.c_int
            function.argtypes = arguments
        self._check(self._cuda.cudaSetDevice(0), 'cudaSetDevice')
        self.logger = trt.Logger(trt.Logger.WARNING)
        self.runtime = trt.Runtime(self.logger)
        with open(model_path, 'rb') as source:
            self.engine = self.runtime.deserialize_cuda_engine(source.read())
        if self.engine is None:
            raise RuntimeError('TensorRT engine cannot be deserialized: ' + str(model_path))
        if not hasattr(self.engine, 'num_bindings'):
            raise RuntimeError('This execution adapter requires the TensorRT 8.x binding API')
        self.context = self.engine.create_execution_context()
        if self.context is None:
            raise RuntimeError('TensorRT execution context creation failed')
        self.bindings = [0] * self.engine.num_bindings
        inputs, outputs = [], []
        dtypes = {trt.float32: np.float32, trt.float16: np.float16}
        try:
            for index in range(self.engine.num_bindings):
                shape = tuple(self.engine.get_binding_shape(index))
                dtype = dtypes.get(self.engine.get_binding_dtype(index))
                if not shape or min(shape) <= 0 or dtype is None:
                    raise ValueError('Expected a fixed-shape float32/float16 engine')
                host = np.empty(shape, dtype=dtype)
                pointer = ctypes.c_void_p()
                self._check(self._cuda.cudaMalloc(ctypes.byref(pointer), host.nbytes), 'cudaMalloc')
                self._pointers.append(pointer)
                self.bindings[index] = pointer.value
                (inputs if self.engine.binding_is_input(index) else outputs).append((host, pointer))
            if len(inputs) != 1 or len(outputs) != 1:
                raise ValueError('Expected one image input and one raw YOLO output')
            self.input_host, self.input_device = inputs[0]
            self.output_host, self.output_device = outputs[0]
            self.input_shape = self.input_host.shape
            self.output_shape = self.output_host.shape
            if (len(self.input_shape) != 4 or self.input_shape[:2] != (1, 3)
                    or self.input_shape[2] != self.input_shape[3]):
                raise ValueError('Expected a square 1x3xHxW YOLO image input')
            if len(self.output_shape) != 3 or self.output_shape[:2] != (1, 10):
                raise ValueError('Expected raw YOLO output [1, 10, N], got ' + str(self.output_shape))
        except Exception:
            self.close()
            raise

    @staticmethod
    def _check(status, operation):
        if status != 0:
            raise RuntimeError('%s failed: CUDA error %s' % (operation, status))

    def infer(self, blob):
        with self._lock:
            if self._closed:
                raise RuntimeError('TensorRT execution adapter is closed')
            if blob.shape != self.input_shape or not np.isfinite(blob).all():
                raise ValueError('Invalid YOLO image tensor: ' + str(blob.shape))
            self._check(self._cuda.cudaSetDevice(0), 'cudaSetDevice')
            np.copyto(self.input_host, blob, casting='same_kind')
            self._check(self._cuda.cudaMemcpy(
                self.input_device, self.input_host.ctypes.data_as(ctypes.c_void_p),
                self.input_host.nbytes, 1), 'CUDA copy to device')
            if not self.context.execute_v2(self.bindings):
                raise RuntimeError('TensorRT execution failed; no previous output is reused')
            self._check(self._cuda.cudaMemcpy(
                self.output_host.ctypes.data_as(ctypes.c_void_p), self.output_device,
                self.output_host.nbytes, 2), 'CUDA copy from device')
            result = self.output_host.astype(np.float32, copy=True)
            if not np.isfinite(result).all():
                raise RuntimeError('Non-finite TensorRT output')
            return result

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
            for pointer in self._pointers:
                self._cuda.cudaFree(pointer)
            self._pointers.clear()
            self.context = self.engine = self.runtime = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass
