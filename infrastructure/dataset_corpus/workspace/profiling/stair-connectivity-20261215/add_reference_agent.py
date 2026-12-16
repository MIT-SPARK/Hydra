"""Align the traversability model with the recorded navigation-agent settings."""

import copy
import json
from pathlib import Path

import habitat_sim
from hydra_python.datasets.tasks import task_id

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"


def main():
    """Test the stored agent and its vertical rasterization margin."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    original = next(
        task
        for task in tasks
        if task["provenance"]["variant"] == "physical-clearance-025"
    )
    agents = {}
    for scene in (
        "1LXtFkjw3qL",
        "00843-DYehNKdT76V",
        "00862-LT9Jq6dN3Ea",
        "VzqfbhrpDEA",
        "S9hNv5qa7GM",
    ):
        nav = habitat_sim.PathFinder()
        assert nav.load_nav_mesh(str(PILOT / (scene + ".navmesh")))
        settings = nav.nav_mesh_settings
        agents[scene] = {
            name: getattr(settings, name)
            for name in (
                "agent_height",
                "agent_radius",
                "agent_max_climb",
                "agent_max_slope",
                "cell_height",
                "cell_size",
            )
        }

    (ROOT / "navigation_agents.json").write_text(json.dumps(agents, indent=2) + "\n")
    agent = agents[original["scene"]["scene_id"]]
    for variant, height, climb in (
        ("reference-agent", agent["agent_height"], agent["agent_max_climb"]),
        (
            "reference-agent-margin",
            agent["agent_height"] + agent["cell_height"],
            agent["agent_max_climb"],
        ),
        ("reference-agent-steps", agent["agent_height"] + agent["cell_height"], 0.25),
    ):
        task = copy.deepcopy(original)
        places = task["hydra"]["frontend"]["traversability_places"]
        places["estimator"].update(
            clearance_m=height,
            clearance_radius_m=agent["agent_radius"],
            clearance_start_m=climb,
        )
        places["clustering"]["max_step_m"] = climb
        places["sinks"][0]["path"] = str(
            ROOT / "surfaces" / (task["scene"]["scene_id"] + "-" + variant + ".csv")
        )
        task["provenance"].update(
            variant=variant,
            phase="reference-agent",
            parent_task_id=original["task_id"],
            navigation_agent=agent,
            diagnosis="Use stored navigation agent instead of the pilot's nominal 1.2 m headroom",
        )
        task["task_id"] = task_id(task)
        if not any(previous["task_id"] == task["task_id"] for previous in tasks):
            tasks.append(task)

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL", len(tasks), "AGENTS", agents)


if __name__ == "__main__":
    main()
