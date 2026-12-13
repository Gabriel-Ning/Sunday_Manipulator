from pathlib import Path
import math
import trimesh
import numpy as np

ROOT = Path(__file__).resolve().parents[1]

def fit_rim(vertices, center, normal_axis, radius):
    """Fit the STL rim near a nominal hole center. Distances are in metres."""
    face = vertices[np.abs(vertices[:, normal_axis] - center[normal_axis]) < 0.00001]
    points = np.delete(face - center, normal_axis, axis=1)
    ring = points[np.abs(np.linalg.norm(points, axis=1) - radius) < 0.00003]
    angles = np.arctan2(ring[:, 1], ring[:, 0])
    if len(np.unique(np.floor((angles + np.pi) * 4 / np.pi))) < 6:
        raise ValueError(f"Incomplete hole rim at {center}")
    fit = np.linalg.lstsq(np.c_[2 * ring, np.ones(len(ring))],
                          np.sum(ring**2, axis=1), rcond=None)[0]
    return center + np.insert(fit[:2], normal_axis, 0)


def check_mount(robot, side, transform):
    def vertices(link):
        visual = robot.find(f"link[@name='{link}']/visual")
        return trimesh.load_mesh((ROOT / "urdf") / visual.find("geometry/mesh").get("filename")).vertices

    arm, body = vertices(side + "_baselink"), vertices("Link3")
    errors = []
    for angle in [30, 90, 150, 210, 270, 330, 60]:
        radians = math.radians(angle)
        center = 0.046 * np.array([math.cos(radians), math.sin(radians), 0])
        pin = angle == 60
        arm_center = fit_rim(arm, center, 2, 0.0025 if pin else 0.00225)
        target = transform[:3, :3] @ center + transform[:3, 3]
        body_center = fit_rim(body, target, 0, 0.0025 if pin else 0.00165)
        errors.append(np.linalg.norm(transform[:3, :3] @ arm_center + transform[:3, 3] - body_center))
    if max(errors) > 0.00003:
        raise ValueError(f"{side} shoulder hole mismatch")
    print(f"{side}: 6 bolt holes + locating hole, max offset {max(errors)*1000:.5f} mm")
