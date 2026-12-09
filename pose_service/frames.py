"""
Fallback for dust3r.utils.image.load_frames: builds DUSt3R input views from in-memory
images instead of file paths. It follows the preprocessing of dust3r.utils.image.load_images
(long-edge resize, centre crop to multiples of 16, normalisation to [-1, 1]).

pose_service.py prefers the load_frames in the local DUSt3R copy, which is the version used
in the experiments, and uses this module only when that function is not available.
"""
from __future__ import annotations

import numpy as np
import PIL.Image
import torchvision.transforms as tvf

ImgNorm = tvf.Compose([tvf.ToTensor(), tvf.Normalize((0.5, 0.5, 0.5), (0.5, 0.5, 0.5))])


def _resize_long_edge(img: PIL.Image.Image, long_edge: int) -> PIL.Image.Image:
    S = max(img.size)
    interp = PIL.Image.LANCZOS if S > long_edge else PIL.Image.BICUBIC
    new_size = tuple(int(round(x * long_edge / S)) for x in img.size)
    return img.resize(new_size, interp)


def load_frames(frames, size: int, square_ok: bool = False):
    """frames: list of greyscale (H x W) or BGR (H x W x 3) uint8 arrays."""
    views = []
    for frame in frames:
        arr = np.asarray(frame)
        if arr.ndim == 2:
            arr = np.stack([arr] * 3, axis=-1)
        else:
            arr = arr[..., ::-1]  # BGR -> RGB
        img = _resize_long_edge(PIL.Image.fromarray(np.ascontiguousarray(arr)), size)

        W, H = img.size
        cx, cy = W // 2, H // 2
        halfw, halfh = ((2 * cx) // 16) * 8, ((2 * cy) // 16) * 8
        if not square_ok and W == H:
            halfh = 3 * halfw / 4
        img = img.crop((cx - halfw, cy - halfh, cx + halfw, cy + halfh))

        views.append(dict(img=ImgNorm(img)[None],
                          true_shape=np.int32([img.size[::-1]]),
                          idx=len(views),
                          instance=str(len(views))))
    return views
