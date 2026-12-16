"""Study adapters: reproducible inference caching and 3RScan annotation transfer."""

import hashlib
import json
from dataclasses import replace

import hydra_python as hydra
import numpy as np
from hydra_python.datasets.models import ImageEncoder, YoloePredictor
from hydra_python.datasets.readers import open_scene
from hydra_python.datasets.readers.scannet import ScanNetReader
from hydra_python.datasets.readers.three_rscan import ThreeRScanReader
from hydra_python.datasets.types import Frame
from references import ROOT, three_rscan_mesh
from scipy.spatial import cKDTree


def _key(config, data):
    digest = hashlib.sha256(json.dumps(config, sort_keys=True).encode())
    digest.update(data)
    return digest.hexdigest()


class CachedPredictor:
    def __init__(self, config):
        self.config = config
        self.model = None

    def predict(self, rgb):
        path = ROOT / "cache" / (_key(self.config, rgb.tobytes()) + ".instances.npz")
        if path.exists():
            with np.load(path) as data:
                return data["labels"], data["instances"]

        if self.model is None:
            self.model = YoloePredictor(self.config)

        labels, instances = self.model.predict(rgb)
        np.savez_compressed(path, labels=labels, instances=instances)
        return labels, instances


class CachedEncoder:
    def __init__(self, config):
        self.config = config
        self.model = None
        self.frames = 0

    def _model(self):
        if self.model is None:
            self.model = ImageEncoder(self.config)

        return self.model

    def __call__(self, rgb):
        self.frames += 1
        if self.frames % 200 == 0:
            print("FRAMES", self.frames, flush=True)

        path = ROOT / "cache" / (_key(self.config, rgb.tobytes()) + ".feature.npy")
        if path.exists():
            return np.load(path)

        value = self._model()(rgb)
        np.save(path, value)
        return value

    def queries(self, prompts):
        path = (
            ROOT
            / "cache"
            / (_key(self.config, json.dumps(prompts).encode()) + ".queries.json")
        )
        if path.exists():
            return json.loads(path.read_text())

        queries = self._model().queries(prompts)
        path.write_text(json.dumps(queries))
        return queries


class AnnotatedThreeRScan(ThreeRScanReader):
    def __init__(self, scene):
        super().__init__(scene)
        mesh, self.labels, self.instances, _ = three_rscan_mesh(
            scene.root, scene.options["category_mapping"]
        )
        self.tree = cKDTree(mesh.vertices)
        self.original_camera = self.camera
        config = self.camera.config
        self.camera = hydra.make_camera(
            width=(config.width + 1) // 2,
            height=(config.height + 1) // 2,
            fx=config.fx / 2,
            fy=config.fy / 2,
            cx=config.cx / 2,
            cy=config.cy / 2,
        )
        config = self.camera.config
        rows, cols = np.indices((config.height, config.width))
        self.rays = np.stack(
            (
                (cols - config.cx) / config.fx,
                (rows - config.cy) / config.fy,
                np.ones_like(rows),
            ),
            axis=-1,
        )
        self.transferred = []

    def __iter__(self):
        # The native reader registers to the original color calibration.
        small_camera = self.camera
        self.camera = self.original_camera
        native = super().__iter__()
        for frame in native:
            self.camera = small_camera
            frame.rgb = frame.rgb[::2, ::2].copy()
            frame.depth = frame.depth[::2, ::2].copy()
            points = self.rays * frame.depth[..., None]
            points = (
                points.reshape(-1, 3) @ frame.world_T_body[:3, :3].T
                + frame.world_T_body[:3, 3]
            )
            valid = np.isfinite(points).all(axis=1) & (frame.depth.ravel() > 0)
            distances = np.full(len(points), np.inf)
            indices = np.zeros(len(points), dtype=int)
            distances[valid], indices[valid] = self.tree.query(points[valid], workers=2)
            matched = distances <= 0.075
            frame.labels = np.where(matched, self.labels[indices], 0).reshape(
                frame.depth.shape
            )
            frame.instances = np.where(matched, self.instances[indices], 0).reshape(
                frame.depth.shape
            )
            self.transferred.append(
                float(matched[valid].mean()) if valid.any() else 0.0
            )
            yield frame
            self.camera = self.original_camera

        self.camera = small_camera


class CachedScanNet:
    def __init__(self, scene):
        self.native = ScanNetReader(scene)
        self.camera = self.native.camera
        self.stride = int(scene.options.get("stride", 1))
        self.scene = replace(scene, options={**scene.options, "stride": 1})
        source = next(scene.root.glob("*.sens"))
        identity = {
            "path": str(source),
            "size": source.stat().st_size,
            "mtime_ns": source.stat().st_mtime_ns,
            "options": scene.options,
        }
        self.root = ROOT / "cache" / "frames" / _key(identity, b"")
        self.root.mkdir(parents=True, exist_ok=True)
        self.index = self.root / "frames.json"

    def close(self):
        self.native.close()

    def __iter__(self):
        if self.index.exists():
            for row in json.loads(self.index.read_text()):
                with np.load(self.root / row["file"]) as data:
                    yield Frame(
                        row["source_id"],
                        row["timestamp_ns"],
                        np.asarray(row["world_T_body"]),
                        data["rgb"],
                        data["depth"],
                        data["labels"],
                        data["instances"],
                    )

            return

        rows = []
        for index, frame in enumerate(self.native):
            if index % self.stride:
                continue

            filename = frame.source_id + ".npz"
            np.savez_compressed(
                self.root / filename,
                rgb=frame.rgb,
                depth=frame.depth,
                labels=frame.labels,
                instances=frame.instances,
            )
            rows.append(
                {
                    "source_id": frame.source_id,
                    "timestamp_ns": frame.timestamp_ns,
                    "world_T_body": frame.world_T_body.tolist(),
                    "file": filename,
                }
            )
            yield frame

        self.index.write_text(json.dumps(rows))


def study_reader(scene):
    """Load cached navigation data and explicitly transferred 3RScan annotations."""
    if scene.dataset == "3rscan":
        return AnnotatedThreeRScan(scene)

    if scene.dataset == "scannet":
        return CachedScanNet(scene)

    reader = open_scene(scene)
    if scene.dataset in ("mp3d", "hm3d"):
        path = ROOT / (scene.scene_id + ".navmesh")
        if not reader.interface.sim.pathfinder.load_nav_mesh(str(path)):
            raise ValueError(f"Could not load frozen navigation data: {path}")

    return reader
