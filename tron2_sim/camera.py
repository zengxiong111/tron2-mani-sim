"""Bounded offscreen RGB capture for a MuJoCo host with a read-only model."""

import multiprocessing
import threading
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor

import numpy as np

# One GL context and MjData per executor. The functions are module-level so
# spawn only has to copy the model at startup, never the executor or live data.
_gl = threading.local()


def _open(model, width, height, camera):
    import mujoco

    _gl.mj = mujoco
    _gl.model = model
    _gl.data = mujoco.MjData(model)
    _gl.camera = camera
    _gl.renderer = mujoco.Renderer(model, height=height, width=width)


def _render(state, capture, args):
    mj = _gl.mj
    mj.mj_setState(_gl.model, _gl.data, state, mj.mjtState.mjSTATE_INTEGRATION)
    # Update lights, cameras and geometry without invoking the host's
    # control callback from a second thread or evaluating motor dynamics.
    mj.mj_fwdPosition(_gl.model, _gl.data)
    return capture(_gl.model, _gl.data, _gl.renderer, _gl.camera, *args)


def _rgb(model, data, renderer, camera):
    import mujoco as mj

    if b"d455_housing\x00" in getattr(model, "names", b""):
        options = mj.MjvOption()
        # The mobile chassis adds the housing even when cameras are disabled.
        head_id = mj.mj_name2id(model, mj.mjtObj.mjOBJ_CAMERA, "d455_depth")
        options.geomgroup[3] = int(head_id < 0 or camera not in ("d455_depth", head_id))
        renderer.update_scene(data, camera=camera, scene_option=options)
    else:
        renderer.update_scene(data, camera=camera)
    return renderer.render()


def _close():
    _gl.renderer.close()
    _gl.__dict__.clear()


class MuJoCoCamera:
    """Snapshot on the physics thread and render on a dedicated GL owner.

    Call try_capture(data) from the creating thread. Keep its Future and
    consume result() only after done(). A busy camera returns None instead
    of queuing stale frames. The model must stay alive and read-only until
    close(). Use process=True to isolate Python and the graphics driver
    in a spawned interpreter with its own copy of the model.
    """

    def __init__(self, model, *, width=320, height=240, camera=-1, process=False):
        import mujoco

        self._mj = mujoco
        self._model = model
        self._state = mujoco.mjtState.mjSTATE_INTEGRATION
        self._size = mujoco.mj_stateSize(model, self._state)
        self._owner = threading.get_ident()
        self._pending = None
        if process:
            self._executor = ProcessPoolExecutor(
                max_workers=1, mp_context=multiprocessing.get_context("spawn")
            )
        else:
            self._executor = ThreadPoolExecutor(
                max_workers=1, thread_name_prefix="mujoco-rgb"
            )
        try:
            self._executor.submit(_open, model, width, height, camera).result()
        except BaseException:
            self._executor.shutdown()
            raise

    def _check_owner(self):
        if threading.get_ident() != self._owner:
            raise RuntimeError("use the camera on its creating physics thread")

    def try_capture(self, data):
        """Return a Future for one independent RGB frame, or None when busy."""
        return self._submit(data, _rgb)

    def _submit(self, data, capture, *args):
        """Run a module-level capture function on one private exposure snapshot."""
        self._check_owner()
        if self._executor is None:
            raise RuntimeError("camera closed")
        if self._pending is not None and not self._pending.done():
            return None
        if data.model is not self._model:
            raise ValueError("camera and physics data must share a model")
        state = np.empty(self._size, dtype=np.float64)
        self._mj.mj_getState(self._model, data, state, self._state)
        self._pending = self._executor.submit(_render, state, capture, args)
        return self._pending

    def close(self):
        self._check_owner()
        if self._executor is not None:
            executor, self._executor = self._executor, None
            try:
                executor.submit(_close).result()
            finally:
                executor.shutdown()
                self._pending = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
