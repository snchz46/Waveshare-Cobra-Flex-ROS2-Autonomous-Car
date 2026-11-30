"""
Inference runtimes of the detector, selected by the extension of the model.

``.onnx``
    ONNX Runtime. On the lab PCs the CPU build from pip; with a GPU build the
    TensorRT and CUDA execution providers are used when present. Ultralytics
    exports carry the class names and the input size in their metadata.

``.engine`` / ``.plan``
    A serialized TensorRT engine, executed with the TensorRT Python bindings
    of JetPack and the CUDA runtime library through ctypes. This is the GPU
    path of the Jetson: it needs no package beyond JetPack, whereas GPU builds
    of ONNX Runtime for JetPack 6 are only distributed by third-party pip
    indexes. An engine is specific to the GPU and to the TensorRT release that
    built it, and is rebuilt with trtexec after a JetPack update.

Each runtime module is imported only when a model of its type is loaded, so
that the package installs and its unit tests run without either.
"""

import ast
import ctypes
import os
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .class_map import parse_names_metadata


DEFAULT_ORT_PROVIDERS = (
    "TensorrtExecutionProvider",
    "CUDAExecutionProvider",
    "CPUExecutionProvider",
)
ENGINE_EXTENSIONS = (".engine", ".plan", ".trt")


class InferenceBackend:
    """Common interface: one float tensor in, the first output tensor out."""

    name = "base"

    def __init__(self):
        """Set the attributes every backend provides."""
        self.input_hw: Tuple[int, int] = (0, 0)
        self.input_dtype = np.float32
        self.labels: Optional[List[str]] = None
        self.description = ""

    def infer(self, tensor: np.ndarray) -> np.ndarray:
        """Run the network on a 1x3xHxW tensor; return its first output."""
        raise NotImplementedError

    def close(self) -> None:
        """Release the resources of the runtime."""


def _static_hw(shape) -> Optional[Tuple[int, int]]:
    """Return (H, W) of an NCHW shape if both are fixed positive integers."""
    if len(shape) != 4:
        return None
    h, w = shape[2], shape[3]
    if isinstance(h, (int, np.integer)) and isinstance(w, (int, np.integer)) and h > 0 and w > 0:
        return int(h), int(w)
    return None


def _requested_hw(input_size: Sequence[int]) -> Optional[Tuple[int, int]]:
    """Return the (H, W) of the input_size parameter, or None for [0, 0]."""
    values = [int(v) for v in input_size or []]
    if len(values) == 2 and values[0] > 0 and values[1] > 0:
        return values[0], values[1]
    return None


class OnnxRuntimeBackend(InferenceBackend):
    """ONNX model executed by ONNX Runtime."""

    name = "onnxruntime"

    def __init__(
        self,
        path: str,
        providers: Sequence[str] = (),
        intra_op_threads: int = 0,
        cache_dir: str = "",
        fp16: bool = True,
        input_size: Sequence[int] = (0, 0),
    ):
        """Open the session with the first available of the requested providers."""
        super().__init__()
        try:
            import onnxruntime as ort
        except ImportError as exc:
            raise ImportError(
                "ONNX Runtime is not installed: pip install onnxruntime "
                "(docs/1_INSTALLATION.md), or use a TensorRT .engine on the Jetson"
            ) from exc

        available = ort.get_available_providers()
        requested = [p for p in (providers or DEFAULT_ORT_PROVIDERS) if p]
        chosen = [p for p in requested if p in available] or ["CPUExecutionProvider"]
        provider_list = []
        for provider in chosen:
            if provider == "TensorrtExecutionProvider":
                options = {"trt_fp16_enable": bool(fp16)}
                if cache_dir:
                    os.makedirs(cache_dir, exist_ok=True)
                    options.update(
                        trt_engine_cache_enable=True, trt_engine_cache_path=cache_dir
                    )
                provider_list.append((provider, options))
            else:
                provider_list.append(provider)

        session_options = ort.SessionOptions()
        session_options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        if intra_op_threads > 0:
            session_options.intra_op_num_threads = int(intra_op_threads)
        self._session = ort.InferenceSession(
            path, sess_options=session_options, providers=provider_list
        )
        model_input = self._session.get_inputs()[0]
        self._input_name = model_input.name
        if model_input.type == "tensor(float16)":
            self.input_dtype = np.float16

        metadata = self._session.get_modelmeta().custom_metadata_map or {}
        if "names" in metadata:
            self.labels = parse_names_metadata(metadata["names"])
        hw = _static_hw(model_input.shape) or _requested_hw(input_size)
        if hw is None and "imgsz" in metadata:
            imgsz = ast.literal_eval(metadata["imgsz"])
            hw = (int(imgsz[0]), int(imgsz[1])) if isinstance(imgsz, (list, tuple)) else None
        if hw is None:
            raise ValueError(
                f"{path} has a dynamic input size and no imgsz metadata; set input_size [H, W]"
            )
        self.input_hw = hw
        self.description = (
            f"ONNX Runtime {ort.__version__}, providers {self._session.get_providers()}"
        )

    def infer(self, tensor: np.ndarray) -> np.ndarray:
        """Run the session; return the first output as float32."""
        output = self._session.run(None, {self._input_name: tensor})[0]
        return np.asarray(output, dtype=np.float32)


class _CudaRuntime:
    """Minimal ctypes binding of libcudart: device buffers, copies, one stream."""

    _LIBRARIES = (
        "libcudart.so",
        "libcudart.so.12",
        "libcudart.so.11.0",
        "/usr/local/cuda/lib64/libcudart.so",
    )
    _HOST_TO_DEVICE = 1
    _DEVICE_TO_HOST = 2

    def __init__(self):
        """Load the CUDA runtime library and declare the functions used."""
        lib = None
        for name in self._LIBRARIES:
            try:
                lib = ctypes.CDLL(name)
                break
            except OSError:
                continue
        if lib is None:
            raise RuntimeError(
                "CUDA runtime library (libcudart) not found; TensorRT engines need JetPack "
                "or a CUDA installation"
            )
        void_p, size_t = ctypes.c_void_p, ctypes.c_size_t
        lib.cudaMalloc.argtypes = [ctypes.POINTER(void_p), size_t]
        lib.cudaFree.argtypes = [void_p]
        lib.cudaMemcpyAsync.argtypes = [void_p, void_p, size_t, ctypes.c_int, void_p]
        lib.cudaStreamCreate.argtypes = [ctypes.POINTER(void_p)]
        lib.cudaStreamSynchronize.argtypes = [void_p]
        lib.cudaStreamDestroy.argtypes = [void_p]
        for function in (
            lib.cudaMalloc,
            lib.cudaFree,
            lib.cudaMemcpyAsync,
            lib.cudaStreamCreate,
            lib.cudaStreamSynchronize,
            lib.cudaStreamDestroy,
        ):
            function.restype = ctypes.c_int
        self._lib = lib

    @staticmethod
    def _check(status: int, what: str) -> None:
        if status != 0:
            raise RuntimeError(f"{what} failed with CUDA error {status}")

    def malloc(self, nbytes: int) -> int:
        """Allocate device memory; return its address."""
        ptr = ctypes.c_void_p()
        self._check(self._lib.cudaMalloc(ctypes.byref(ptr), max(int(nbytes), 1)), "cudaMalloc")
        return int(ptr.value)

    def free(self, ptr: int) -> None:
        """Free device memory."""
        self._lib.cudaFree(ctypes.c_void_p(ptr))

    def stream_create(self) -> int:
        """Create a CUDA stream; return its handle."""
        stream = ctypes.c_void_p()
        self._check(self._lib.cudaStreamCreate(ctypes.byref(stream)), "cudaStreamCreate")
        return int(stream.value or 0)

    def stream_destroy(self, stream: int) -> None:
        """Destroy a CUDA stream."""
        self._lib.cudaStreamDestroy(ctypes.c_void_p(stream))

    def upload(self, device_ptr: int, host: np.ndarray, stream: int) -> None:
        """Copy a contiguous host array to device memory."""
        self._check(
            self._lib.cudaMemcpyAsync(
                ctypes.c_void_p(device_ptr),
                ctypes.c_void_p(host.ctypes.data),
                host.nbytes,
                self._HOST_TO_DEVICE,
                ctypes.c_void_p(stream),
            ),
            "cudaMemcpyAsync (host to device)",
        )

    def download(self, host: np.ndarray, device_ptr: int, stream: int) -> None:
        """Copy device memory into a contiguous host array."""
        self._check(
            self._lib.cudaMemcpyAsync(
                ctypes.c_void_p(host.ctypes.data),
                ctypes.c_void_p(device_ptr),
                host.nbytes,
                self._DEVICE_TO_HOST,
                ctypes.c_void_p(stream),
            ),
            "cudaMemcpyAsync (device to host)",
        )

    def synchronize(self, stream: int) -> None:
        """Wait for all work queued on a stream."""
        self._check(self._lib.cudaStreamSynchronize(ctypes.c_void_p(stream)), "sync")


class TensorRTBackend(InferenceBackend):
    """Serialized TensorRT engine (TensorRT 8.6 of JetPack 6.0, or 10.x)."""

    name = "tensorrt"

    def __init__(self, path: str, input_size: Sequence[int] = (0, 0)):
        """Deserialize the engine and allocate its input and output buffers."""
        super().__init__()
        try:
            import tensorrt as trt
        except ImportError as exc:
            raise ImportError(
                "TensorRT Python bindings not found (python3-libnvinfer of JetPack); "
                "on a PC use the .onnx model with ONNX Runtime"
            ) from exc
        self._cuda = _CudaRuntime()
        self._buffers: List[int] = []
        self._stream = 0
        logger = trt.Logger(trt.Logger.WARNING)
        with open(path, "rb") as stream:
            serialized = stream.read()
        self._runtime = trt.Runtime(logger)
        self._engine = self._runtime.deserialize_cuda_engine(serialized)
        if self._engine is None:
            raise RuntimeError(
                f"{path} could not be deserialized: it was built by another TensorRT release "
                "or for another GPU; rebuild it with trtexec on this machine"
            )
        self._context = self._engine.create_execution_context()

        names = [self._engine.get_tensor_name(i) for i in range(self._engine.num_io_tensors)]
        inputs = [n for n in names if self._engine.get_tensor_mode(n) == trt.TensorIOMode.INPUT]
        outputs = [n for n in names if self._engine.get_tensor_mode(n) == trt.TensorIOMode.OUTPUT]
        if len(inputs) != 1 or not outputs:
            raise RuntimeError(f"{path}: one input and at least one output expected, got {names}")
        self._input_name = inputs[0]
        # Ultralytics names the detection output "output0"; other exports put
        # it first.
        self._output_name = "output0" if "output0" in outputs else outputs[0]

        shape = tuple(self._engine.get_tensor_shape(self._input_name))
        hw = _static_hw(shape)
        if hw is None:
            hw = _requested_hw(input_size)
            if hw is None:
                raise ValueError(f"{path} has a dynamic input shape; set input_size [H, W]")
            shape = (1, 3, hw[0], hw[1])
            self._context.set_input_shape(self._input_name, shape)
        self.input_hw = hw
        self.input_dtype = np.dtype(trt.nptype(self._engine.get_tensor_dtype(self._input_name)))

        self._stream = self._cuda.stream_create()
        self._host = {}
        self._device = {}
        for name in [self._input_name] + outputs:
            tensor_shape = tuple(self._context.get_tensor_shape(name))
            if any(d < 0 for d in tensor_shape):
                raise RuntimeError(f"{path}: unresolved shape {tensor_shape} of tensor {name}")
            dtype = np.dtype(trt.nptype(self._engine.get_tensor_dtype(name)))
            host = np.empty(tensor_shape, dtype=dtype)
            device = self._cuda.malloc(host.nbytes)
            self._buffers.append(device)
            self._host[name] = host
            self._device[name] = device
            self._context.set_tensor_address(name, device)
        self.description = f"TensorRT {trt.__version__}, engine {os.path.basename(path)}"

    def infer(self, tensor: np.ndarray) -> np.ndarray:
        """Copy the input to the GPU, execute the engine and copy the output back."""
        host_in = self._host[self._input_name]
        np.copyto(host_in, tensor.reshape(host_in.shape), casting="same_kind")
        self._cuda.upload(self._device[self._input_name], host_in, self._stream)
        if not self._context.execute_async_v3(self._stream):
            raise RuntimeError("TensorRT execution failed")
        host_out = self._host[self._output_name]
        self._cuda.download(host_out, self._device[self._output_name], self._stream)
        self._cuda.synchronize(self._stream)
        return host_out.astype(np.float32, copy=True)

    def close(self) -> None:
        """Free the device buffers and the stream."""
        for ptr in self._buffers:
            self._cuda.free(ptr)
        self._buffers = []
        if self._stream:
            self._cuda.stream_destroy(self._stream)
            self._stream = 0


def make_backend(
    path: str,
    providers: Sequence[str] = (),
    intra_op_threads: int = 0,
    cache_dir: str = "",
    input_size: Sequence[int] = (0, 0),
) -> InferenceBackend:
    """Open a model with the runtime that matches its file extension."""
    extension = os.path.splitext(path)[1].lower()
    if extension == ".onnx":
        return OnnxRuntimeBackend(
            path,
            providers=providers,
            intra_op_threads=intra_op_threads,
            cache_dir=cache_dir,
            input_size=input_size,
        )
    if extension in ENGINE_EXTENSIONS:
        return TensorRTBackend(path, input_size=input_size)
    raise ValueError(
        f"unsupported model file {path!r}: .onnx (ONNX Runtime) or "
        f"{'/'.join(ENGINE_EXTENSIONS)} (TensorRT) expected"
    )
