"""Render the official ORCA visual meshes from the camera's retargeted angles."""
from concurrent.futures import ThreadPoolExecutor
import math
from time import monotonic

import numpy as np
from PIL import Image, ImageDraw, ImageTk


BACKGROUND = '#14243b'
PREVIEW_INTERVAL_S = 1 / 5
PREVIEW_MAX_PIXELS = 420


def compact_mesh(geometry):
    vertices = np.asarray(geometry.vertices)
    _, index = np.unique(np.rint(vertices / .003).astype(int), axis=0, return_inverse=True)
    compact = np.zeros((int(index.max()) + 1, 3))
    np.add.at(compact, index, vertices)
    compact /= np.bincount(index)[:, None]
    faces = index[np.asarray(geometry.faces)]
    a, b, c = faces.T
    faces = faces[(a != b) & (a != c) & (b != c)]
    _, keep = np.unique(np.sort(faces, axis=1), axis=0, return_index=True)
    return compact, faces[keep]


class RetargetRenderer:
    def __init__(self, settings_path):
        from ..live_view import load_right_urdf

        self.model = load_right_urdf(settings_path)
        self.names = self.model.actuated_joint_names
        self.ranges = {joint.name.removeprefix('right_'): (math.degrees(joint.limit.lower),
                                                        math.degrees(joint.limit.upper))
                       for joint in self.model.actuated_joints}
        self.meshes = []
        for node in self.model.scene.graph.nodes_geometry:
            _, name = self.model.scene.graph[node]
            self.meshes.append((node, *compact_mesh(self.model.scene.geometry[name])))

        self.eye = np.array([.08, .14, -.46])
        look = np.array([0., .11, -.015]) - self.eye
        look /= np.linalg.norm(look)
        right = np.cross(look, [0., 1., 0.])
        right /= np.linalg.norm(right)
        self.axes = np.array([right, np.cross(right, look), look])
        projected, _ = self.project(self.geometry())
        lo, hi = projected.min(axis=(0, 1)), projected.max(axis=(0, 1))
        self.center, self.span = (lo + hi) * .5, hi - lo

    def geometry(self):
        triangles = []
        for node, vertices, faces in self.meshes:
            transform, _ = self.model.scene.graph[node]
            world = vertices @ transform[:3, :3].T + transform[:3, 3]
            triangles.append(world[faces])
        return np.concatenate(triangles)

    def project(self, xyz):
        camera = np.einsum('...j,ij->...i', xyz - self.eye, self.axes)
        return camera[..., :2] / camera[..., 2, None], camera[..., 2]

    def render(self, targets, size):
        from ..live_view import camera_model_angles

        radians = np.radians(camera_model_angles(targets, self.ranges))
        self.model.update_cfg(dict(zip(self.names, radians)))
        xyz = self.geometry()
        projected, depth = self.project(xyz)
        normals = np.cross(xyz[:, 1] - xyz[:, 0], xyz[:, 2] - xyz[:, 0])
        visible = np.einsum('ij,ij->i', normals, self.eye - xyz[:, 0]) > 0
        scale = .84 * min(np.asarray(size) / self.span)
        screen = (projected[visible] - self.center) * [scale, -scale] + np.asarray(size) * .5
        normal = normals[visible]
        light = np.einsum('ij,j->i', normal, [-.28, .48, -.82]) / np.linalg.norm(normal, axis=1)
        brightness = .40 + .60 * np.clip(light, 0, 1)
        colors = (brightness[:, None] * [210, 228, 242]).astype(int).tolist()
        image = Image.new('RGB', size, BACKGROUND)
        draw = ImageDraw.Draw(image)
        for index in np.argsort(depth[visible].mean(axis=1))[::-1]:
            draw.polygon(screen[index].reshape(-1).tolist(), fill=tuple(colors[index]))
        return image


class RetargetPreview:
    """Render off the Tk thread, with at most one outstanding frame."""
    def __init__(self, canvas, settings_path):
        self.canvas, self.settings_path = canvas, settings_path
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='orca-retarget-preview')
        self.renderer = self.pending = self.image = self.request = None
        self.error = None
        self.next_render = 0.0

    def _render(self, angles, size):
        if self.renderer is None:
            self.renderer = RetargetRenderer(self.settings_path)
        scale = min(1.0, PREVIEW_MAX_PIXELS / max(size))
        pixels = tuple(max(1, round(n * scale)) for n in size)
        image = self.renderer.render(angles, pixels)
        return image if pixels == size else image.resize(size, Image.Resampling.BILINEAR)

    def refresh(self, angles, sequence):
        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        if min(width, height) < 20:
            return
        if self.pending is not None and self.pending.done():
            try:
                self.image = ImageTk.PhotoImage(self.pending.result(), master=self.canvas)
                self.canvas.delete('preview')
                self.canvas.create_image(width / 2, height / 2, image=self.image, tags='preview')
            except (ImportError, FileNotFoundError):
                self.error = 'ORCA model assets are not ready'
            except Exception as exc:
                self.error = f'ORCA model preview failed: {exc}'
            self.pending = None
            self.next_render = max(self.next_render, monotonic() + .05)
        now = monotonic()
        if angles is not None and sequence is not None and not self.error and self.pending is None and now >= self.next_render:
            pose = tuple((joint, round(angle * 4) / 4) for joint, angle in angles.items())
            request = (pose, width, height)
            if request != self.request:
                self.request = request
                self.next_render = now + PREVIEW_INTERVAL_S
                self.pending = self.executor.submit(self._render, dict(pose), (width, height))
        self.canvas.delete('preview_status')
        if self.error or angles is None or self.image is None:
            message = self.error or ('Waiting for a valid skeleton' if angles is None else 'Loading ORCA model...')
            y = 24 if self.image is not None else height / 2
            self.canvas.create_text(width / 2, y, text=message, fill='#dce8f2',
                                    width=max(1, width - 24), tags='preview_status')

    def close(self):
        self.executor.shutdown(wait=False, cancel_futures=True)
