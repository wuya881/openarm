"""Generate an offline candidate for the measured OpenArm 1.0 left gripper."""

import argparse
import ast
import math
from pathlib import Path


class LeftCandidate:
    # Measured ROS openings converted with the existing v1 driver equation.
    low = -1.0355153734645608
    high = -0.019645990691996573

    def target(self, trigger):
        if not math.isfinite(trigger):
            raise ValueError("Trigger must be finite")
        trigger = min(1.0, max(0.0, trigger))
        return self.low + trigger * (self.high - self.low)

    def align(self, angle):
        return math.isfinite(angle) and angle >= self.target(0.9)


def create_candidate():
    return LeftCandidate()


def replace_once(source, old, new, name):
    if source.count(old) != 1:
        raise ValueError("Unexpected {} source. No candidate generated.".format(name))
    return source.replace(old, new, 1)


def generate(repo, config_file, output):
    import yaml

    mapper_path = repo / "nodes/dora-openarm-webxr/src/dora_openarm_webxr/main.py"
    driver_path = repo / "nodes/dora-openarm/src/dora_openarm/main.py"
    module_path = repo / "modules/robot-pedestal.yaml"
    mapper = mapper_path.read_text(encoding="utf-8")
    driver = driver_path.read_text(encoding="utf-8")
    module = yaml.safe_load(module_path.read_text(encoding="utf-8"))
    config = yaml.safe_load(config_file.read_text(encoding="utf-8"))
    candidate = create_candidate()

    mapper = replace_once(
        mapper,
        'open_deg, closed_deg = 45.0, -10.0',
        'open_deg, closed_deg = np.rad2deg({}), np.rad2deg({})'.format(
            candidate.low, candidate.high),
        "left gripper mapping",
    )
    driver = replace_once(
        driver,
        'is_gripping = gripper_position < np.deg2rad(5)',
        'is_gripping = gripper_position >= {}'.format(candidate.target(0.9)),
        "left alignment trigger",
    )
    nodes = [node for node in module["nodes"] if node.get("id") == "left"]
    if len(nodes) != 1 or nodes[0]["args"].count("--config openarm_pedestal") != 1:
        raise ValueError("Unexpected left node configuration")
    # The candidate path is substituted only after review before any installation.
    nodes[0]["args"] = nodes[0]["args"].replace(
        "--config openarm_pedestal", "--config OPENARM_V1_LEFT_CONFIG", 1)
    config["joint_limits"]["left_arm"][-1] = [candidate.low, candidate.high]
    config["gripper_posforce"] = False
    for stage in ("start", "stop"):
        for move in config[stage]["moves"]:
            move["position"]["left_arm"][-1] = candidate.high
    ast.parse(mapper)
    ast.parse(driver)

    output.mkdir(parents=True, exist_ok=False)
    (output / "webxr_main.py").write_text(mapper, encoding="utf-8")
    (output / "dora_main.py").write_text(driver, encoding="utf-8")
    (output / "robot-pedestal.yaml").write_text(
        yaml.safe_dump(module, sort_keys=False), encoding="utf-8")
    (output / "v1-left-config.yaml").write_text(
        yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    print("CANDIDATE_ONLY", output)
    print("No installed files changed. No CAN messages sent.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    generate(args.repo, args.config, args.output)
