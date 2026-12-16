"""Check RGB-D compatibility for an HM3D scene without GT annotations."""

import json

import habitat_sim
import numpy as np
import yaml
from corpus import ROOT, atomic_json
from hydra_python.datasets.readers.habitat import HabitatReader
from hydra_python.datasets.types import SceneSpec
from scipy.spatial.transform import Rotation


def main():
    """Render one annotation-free RGB-D frame without learned inference."""
    inventory = json.loads((ROOT / "inventory.json").read_text())["scenes"]
    scene = next(
        row
        for row in inventory
        if row["dataset"] == "hm3d" and row["rgbd_ready"] and not row["gt_ready"]
    )
    options = yaml.safe_load((ROOT / "profiles/hm3d-learned.yaml").read_text())[
        "datasets"
    ][0]["options"]
    options.update(
        annotation_depth_tolerance_m=0.0, category_mapping={}, mesh=scene["mesh"]
    )
    reader = HabitatReader(SceneSpec("hm3d", scene["path"], scene["scene_id"], options))
    try:
        nav = reader.interface.sim.pathfinder
        if not nav.is_loaded:
            settings = habitat_sim.NavMeshSettings()
            settings.set_defaults()
            settings.agent_radius = 0.1
            settings.agent_height = 1.2
            assert reader.interface.sim.recompute_navmesh(nav, settings)

        nav.seed(42)
        island = max(range(nav.num_islands), key=nav.island_area)
        position = nav.get_random_navigable_point(island_index=island)
        pose = np.eye(4)
        pose[:3, :3] = Rotation.from_euler("x", -60, degrees=True).as_matrix()
        pose[:3, 3] = np.asarray(position) + [0, 1.5, 0]
        reader.scene.options["resolved_trajectory"] = [pose.tolist()]
        frame = next(iter(reader))
        assert frame.rgb.shape == (*frame.depth.shape, 3)
        assert (np.isfinite(frame.depth) & (frame.depth > 0.1)).any()
        atomic_json(
            ROOT / "unannotated-hm3d-probe.json",
            {
                "scene": scene["scene_id"],
                "rgb_shape": list(frame.rgb.shape),
                "valid_depth_fraction": float(
                    np.mean(np.isfinite(frame.depth) & (frame.depth > 0.1))
                ),
                "annotations_required": False,
                "learned_inference_run": False,
            },
        )
        print("PASS", scene["scene_id"], flush=True)
    finally:
        reader.close()


if __name__ == "__main__":
    main()
