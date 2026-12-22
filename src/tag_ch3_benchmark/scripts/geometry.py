"""Standalone geometry and map readers extracted from the sources in docs/sources.json."""
from __future__ import annotations
from pathlib import Path
from typing import Any
from array import array
import math, json, gzip, hashlib
import xml.etree.ElementTree as ET
import numpy as np

WORLD_ROOT = Path.home()/'autonomous-exploration-demo-benchmark/simulation/worlds'
NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
ROBOT_Z_BAND = (.08,.55)

FROZEN = {'bookstore': {'world': 'ff40af6491f64be438fbf6d40298d981ef7a5f5ffb7f4489aeee00d885121498'}, 'corridor': {'world': '2b52a0ad88202c2f2b72f39a9101340ae9b9443c4245356c7a2c6ea11a5c07de'}}


def _parse_pose(node: ET.Element | None) -> tuple[float, float, float, float, float, float]:
    if node is None:
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    if node.attrib.get("relative_to") or node.attrib.get("rotation_format"):
        raise ValueError("CORRIDOR_RELATIVE_OR_NON_EULER_POSE_UNSUPPORTED")
    values = tuple(float(value) for value in (node.text or "").split())
    if len(values) != 6 or not all(math.isfinite(value) for value in values):
        raise ValueError("CORRIDOR_POSE_INVALID")
    if abs(values[3]) > 1e-8 or abs(values[4]) > 1e-8:
        raise ValueError("CORRIDOR_ROLL_PITCH_UNSUPPORTED")
    return values


def _compose_pose(parent: tuple[float, ...], child: tuple[float, ...]) -> tuple[float, ...]:
    px, py, pz, _, _, pyaw = parent
    cx, cy, cz, _, _, cyaw = child
    cosine, sine = math.cos(pyaw), math.sin(pyaw)
    return (px + cosine * cx - sine * cy, py + sine * cx + cosine * cy,
            pz + cz, 0.0, 0.0, pyaw + cyaw)


def _world_boxes(world_path: Path) -> tuple[tuple[float, float, float, float], list[dict[str, Any]], dict[str, Any]]:
    root = ET.parse(world_path).getroot().find("world")
    if root is None or root.get("name") != "corridor":
        raise ValueError("CORRIDOR_WORLD_NAME_INVALID")
    floor_bounds = None
    obstacles: list[dict[str, Any]] = []
    model_names = []
    collision_count = 0
    selected_count = 0
    for model in root.findall("model"):
        name = model.get("name", "")
        model_names.append(name)
        if model.findtext("static") != "true":
            raise ValueError("CORRIDOR_NONSTATIC_MODEL_UNSUPPORTED:" + name)
        model_pose = _parse_pose(model.find("pose"))
        for link in model.findall("link"):
            link_pose = _compose_pose(model_pose, _parse_pose(link.find("pose")))
            collisions = link.findall("collision")
            for collision in collisions:
                collision_count += 1
                collision_pose = _compose_pose(link_pose, _parse_pose(collision.find("pose")))
                geometry = collision.find("geometry")
                box = geometry.find("box") if geometry is not None else None
                if box is None or geometry is None or len(list(geometry)) != 1:
                    raise ValueError("CORRIDOR_UNSUPPORTED_COLLISION_GEOMETRY:" + name)
                size = tuple(float(value) for value in (box.findtext("size") or "").split())
                if len(size) != 3 or any(not math.isfinite(value) or value <= 0 for value in size):
                    raise ValueError("CORRIDOR_BOX_SIZE_INVALID:" + name)
                if name == "floor":
                    if floor_bounds is not None:
                        raise ValueError("CORRIDOR_FLOOR_MODEL_DUPLICATE")
                    if abs(collision_pose[5]) > 1e-8:
                        raise ValueError("CORRIDOR_ROTATED_FLOOR_UNSUPPORTED")
                    floor_bounds = (collision_pose[0] - size[0] / 2,
                                    collision_pose[0] + size[0] / 2,
                                    collision_pose[1] - size[1] / 2,
                                    collision_pose[1] + size[1] / 2)
                    continue
                z_min, z_max = collision_pose[2] - size[2] / 2, collision_pose[2] + size[2] / 2
                if z_max < ROBOT_Z_BAND[0] or z_min > ROBOT_Z_BAND[1]:
                    continue
                half_x, half_y = size[0] / 2, size[1] / 2
                cosine, sine = math.cos(collision_pose[5]), math.sin(collision_pose[5])
                corners = []
                for x, y in ((-half_x, -half_y), (half_x, -half_y),
                             (half_x, half_y), (-half_x, half_y)):
                    corners.append((collision_pose[0] + cosine * x - sine * y,
                                    collision_pose[1] + sine * x + cosine * y))
                obstacles.append({"model": name, "link": link.get("name", ""),
                                  "collision": collision.get("name", ""),
                                  "world_pose": collision_pose, "size_m": size,
                                  "z_range_m": [z_min, z_max], "corners_world_xy": corners})
                selected_count += 1
    if floor_bounds is None or not obstacles:
        raise ValueError("CORRIDOR_GEOMETRY_INCOMPLETE")
    if set(model_names) != {"floor", "wall_layout"}:
        raise ValueError("CORRIDOR_MODEL_SET_UNEXPECTED")
    return floor_bounds, obstacles, {
        "model_names": model_names,
        "collision_count": collision_count,
        "obstacles_intersecting_robot_height": selected_count,
        "robot_height_band_m": list(ROBOT_Z_BAND),
        "geometry_parser": "SDF direct static model/link collision boxes; yaw-only transforms",
        "unsupported_geometry_policy": "reject",
    }


def pose(text):
    values = [float(x) for x in (text or "0 0 0 0 0 0").split()]
    if len(values) != 6:
        raise ValueError("invalid SDF pose")
    return values


def mesh_box(mesh_file, scale):
    root = ET.parse(mesh_file).getroot()
    unit = root.find(".//c:unit", NS)
    factor = float(unit.attrib.get("meter", "1")) if unit is not None else 1.0
    positions = []
    for arr in root.findall(".//c:library_geometries//c:float_array", NS):
        if "POSITION" in arr.attrib.get("id", ""):
            numbers = [float(x) for x in (arr.text or "").split()]
            if len(numbers) % 3:
                raise ValueError("bad Collada positions")
            positions += [numbers[i:i + 3] for i in range(0, len(numbers), 3)]
    if not positions:
        raise ValueError("missing collision vertices: " + str(mesh_file))
    matrices = []
    for mat in root.findall(".//c:library_visual_scenes//c:matrix", NS):
        matrix = [float(x) for x in (mat.text or "").split()]
        if len(matrix) != 16:
            raise ValueError("invalid Collada matrix")
        matrices.append(matrix)
    if not matrices:
        matrices = [[1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]]
    points = []
    # Taking the union of every scene matrix is conservative if one mesh has
    # several instances; a larger box can only reject additional spawns.
    for m in matrices:
        for v in positions:
            points.append(tuple((sum(m[4 * axis + col] * v[col] for col in range(3)) +
                                 m[4 * axis + 3]) * factor * scale[axis]
                                for axis in range(3)))
    return tuple((min(p[axis] for p in points), max(p[axis] for p in points))
                 for axis in range(3))


def wall_triangles(mesh_file, origin, scale):
    root = ET.parse(mesh_file).getroot()
    unit = root.find(".//c:unit", NS)
    factor = float(unit.attrib.get("meter", "1")) if unit is not None else 1.0
    arr = next((a for a in root.findall(".//c:library_geometries//c:float_array", NS)
                if "POSITION" in a.attrib.get("id", "")), None)
    if arr is None:
        raise ValueError("wall mesh positions unavailable")
    numbers = [float(x) for x in (arr.text or "").split()]
    positions = [numbers[i:i + 3] for i in range(0, len(numbers), 3)]
    matrices = []
    for mat in root.findall(".//c:library_visual_scenes//c:matrix", NS):
        matrices.append([float(x) for x in (mat.text or "").split()])
    if not matrices:
        raise ValueError("wall scene transform unavailable")
    triangles = []
    c, s = math.cos(origin[5]), math.sin(origin[5])
    for mesh in root.findall(".//c:library_geometries//c:mesh", NS):
        for tri in mesh.findall("c:triangles", NS):
            inputs = tri.findall("c:input", NS)
            stride = max(int(x.attrib["offset"]) for x in inputs) + 1
            vertex_offset = next(int(x.attrib["offset"]) for x in inputs
                                 if x.attrib["semantic"] == "VERTEX")
            indices = [int(x) for x in (tri.findtext("c:p", default="", namespaces=NS)).split()]
            vertex_ids = [indices[i + vertex_offset] for i in range(0, len(indices), stride)]
            if len(vertex_ids) != int(tri.attrib["count"]) * 3:
                raise ValueError("wall triangle index count mismatch")
            for mat in matrices:
                def transform(v):
                    xyz = [(sum(mat[4 * axis + j] * v[j] for j in range(3)) +
                            mat[4 * axis + 3]) * factor * scale[axis]
                           for axis in range(3)]
                    return (origin[0] + c * xyz[0] - s * xyz[1],
                            origin[1] + s * xyz[0] + c * xyz[1], origin[2] + xyz[2])
                vertices = [transform(v) for v in positions]
                triangles += [[vertices[k] for k in vertex_ids[i:i + 3]]
                              for i in range(0, len(vertex_ids), 3)]
    if not triangles:
        raise ValueError("wall collision triangles unavailable")
    return triangles


def collision_boxes(world_file):
    world_dir = world_file.parent
    world = ET.parse(world_file).getroot().find("world")
    if world is None:
        raise ValueError("missing world")
    boxes = []
    for model in world.findall("model"):
        inc = model.find("include")
        if inc is None:
            raise ValueError("direct model needs separate validation")
        uri = inc.findtext("uri", "")
        if not uri.startswith("model://"):
            raise ValueError("unknown model URI: " + uri)
        name = model.get("name") or uri[8:]
        model_dir = world_dir / "models" / uri[8:]
        sdf = ET.parse(model_dir / "model.sdf").getroot().find("model")
        if sdf is None:
            raise ValueError("missing model SDF")
        origin = pose(model.findtext("pose") or inc.findtext("pose"))
        for link in sdf.findall("link"):
            if link.find("pose") is not None:
                raise ValueError("link pose needs separate validation: " + name)
            for collision in link.findall("collision"):
                if collision.find("pose") is not None:
                    raise ValueError("collision pose needs separate validation: " + name)
                geometry = collision.find("geometry")
                if geometry is None or geometry.find("mesh") is None:
                    raise ValueError("non-mesh collision needs separate validation: " + name)
                mesh = geometry.find("mesh")
                mesh_uri = mesh.findtext("uri", "")
                if not mesh_uri.startswith("model://"):
                    raise ValueError("unknown mesh URI: " + mesh_uri)
                scale = [float(x) for x in (mesh.findtext("scale") or "1 1 1").split()]
                if len(scale) != 3 or any(x <= 0 for x in scale):
                    raise ValueError("invalid mesh scale")
                mesh_file = world_dir / "models" / mesh_uri[8:]
                bounds = mesh_box(mesh_file, scale)
                if name.startswith("RetailShopWall"):
                    if abs(origin[3]) > 1e-4 or abs(origin[4]) > 1e-4:
                        raise ValueError("tilted wall needs separate validation")
                    boxes.append((name, origin, None, wall_triangles(mesh_file, origin, scale)))
                    continue
                box_origin = origin
                if abs(origin[3]) > 1e-4 or abs(origin[4]) > 1e-4:
                    roll, pitch, yaw = origin[3:]
                    cr, sr = math.cos(roll), math.sin(roll)
                    cp, sp = math.cos(pitch), math.sin(pitch)
                    cy, sy = math.cos(yaw), math.sin(yaw)
                    points = []
                    for xx in bounds[0]:
                        for yy in bounds[1]:
                            for zz in bounds[2]:
                                ry, rz = cr * yy - sr * zz, sr * yy + cr * zz
                                rx, rz = cp * xx + sp * rz, -sp * xx + cp * rz
                                points.append((origin[0] + cy * rx - sy * ry,
                                               origin[1] + sy * rx + cy * ry,
                                               origin[2] + rz))
                    bounds = tuple((min(p[i] for p in points), max(p[i] for p in points))
                                   for i in range(3))
                    box_origin = [0, 0, 0, 0, 0, 0]
                boxes.append((name, box_origin, bounds, None))
    return boxes


def rotate(vertices, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.asarray(vertices) @ np.array([[c, s], [-s, c]]) + [x, y]


def obstacles(scene, world):
    if scene == "corridor":
        for b in _world_boxes(world)[1]:
            yield b["link"] + "/" + b["collision"], np.array(b["corners_world_xy"])
        return
    for name, origin, bounds, triangles in collision_boxes(world):
        if triangles is not None:
            for tri in triangles:
                if min(p[2] for p in tri) <= .55 and max(p[2] for p in tri) >= .08:
                    yield name, np.array(tri)[:, :2]
        elif origin[2]+bounds[2][0] <= .55 and origin[2]+bounds[2][1] >= .08:
            yield name, rotate([(x,y) for x in bounds[0] for y in bounds[1]],
                               origin[0], origin[1], origin[5])


def restore_map(metadata, raw):
    if (metadata.get('schema')!='tag_ch2_full_occupancy_grid_v1' or
        metadata.get('frame_id','').lstrip('/')!='map' or
        len(raw)!=metadata.get('data_length') or
        len(raw)!=metadata.get('width',0)*metadata.get('height',0) or
        hashlib.sha256(raw).hexdigest()!=metadata.get('data_sha256')):
        raise ValueError('MAP_ARTIFACT_INVALID')
    values=array('b');values.frombytes(raw)
    return values


def map_origin(meta):
    q = np.asarray(meta['origin_orientation_xyzw'], dtype=float)
    norm = float(np.linalg.norm(q))
    if not np.isfinite(norm) or abs(norm - 1.0) > 1e-6 or abs(q[0]) > 1e-6 or abs(q[1]) > 1e-6:
        raise ValueError('MAP_ORIGIN_QUATERNION_INVALID_OR_NONPLANAR')
    angle = math.atan2(2 * q[3] * q[2], 1 - 2 * q[2] * q[2])
    return angle, np.asarray(meta['origin_position_xyz'][:2], dtype=float)


def load_snapshot(root, entry):
    meta = json.loads((root / entry['metadata']).read_text())
    compressed = (root / entry['data']).read_bytes()
    raw = gzip.decompress(compressed)
    grid = np.asarray(restore_map(meta, raw), dtype=np.int8).reshape(meta['height'], meta['width'])
    return meta, grid, hashlib.sha256(raw).hexdigest(), hashlib.sha256(compressed).hexdigest()


def yaw(q):
    x,y,z,w=map(float,q)
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))


def rot(angle):
    c,s=math.cos(angle),math.sin(angle)
    return np.array([[c,-s],[s,c]])


def start_transform(gazebo, tf_samples):
    sample=tf_samples['samples'].get('exploration_start')
    if gazebo.get('status')!='PASS' or not sample or sample.get('status')!='PASS':
        raise ValueError('START_POSE_OR_TF_NOT_VERIFIED')
    a,b=sample['map_to_odom'],sample['odom_to_base']
    if not a or not b or a['child']!='odom' or b['parent']!='odom':
        raise ValueError('START_TF_CHAIN_INVALID')
    if abs(a['stamp_ns']-b['stamp_ns'])>2_000_000_000:
        raise ValueError('START_TF_TIME_MISMATCH')
    gaz_stamp=gazebo['gazebo_stamp']
    gaz_ns=int(gaz_stamp.get('sec',0))*1_000_000_000+int(gaz_stamp.get('nsec',0))
    if abs(gaz_ns-sample['event_stamp_ns'])>30_000_000_000:
        raise ValueError('GAZEBO_START_TF_TIME_MISMATCH')
    map_yaw=yaw(a['rotation_xyzw'])+yaw(b['rotation_xyzw'])
    map_xy=np.asarray(a['translation_xyz'][:2])+rot(yaw(a['rotation_xyzw']))@np.asarray(b['translation_xyz'][:2])
    world_yaw=float(gazebo['yaw_rad']);world_xy=np.asarray(gazebo['position_xyz'][:2])
    r=rot(map_yaw-world_yaw);t=map_xy-r@world_xy
    return r,t,{'world_start_xy':world_xy.tolist(),'map_start_xy':map_xy.tolist(),
                'world_to_map_yaw_rad':map_yaw-world_yaw,'world_to_map_translation_xy_m':t.tolist(),
                'gazebo_to_exploration_start_delta_s':(sample['event_stamp_ns']-gaz_ns)/1e9,
                'map_to_odom_stamp_ns':a['stamp_ns'],'odom_to_base_stamp_ns':b['stamp_ns']}
