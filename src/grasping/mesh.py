# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Triangle mesh validation, geometry, and ray intersection."""

import json
import pathlib
import struct

import numpy as np

from src.grasping.params import MAX_TRIANGLES

_INDEX_TYPES = {5121: "<u1", 5123: "<u2", 5125: "<u4"}


def validate_mesh(vertices, triangles, max_triangles=MAX_TRIANGLES):
  """Returns the mesh as (N, 3) float and (M, 3) int arrays, or raises."""
  vertices = np.asarray(vertices, dtype=float)
  triangles = np.asarray(triangles, dtype=int)
  if vertices.ndim != 2 or vertices.shape[1] != 3:
    raise ValueError("vertices must be a list of [x, y, z] points.")
  if triangles.ndim != 2 or triangles.shape[1] != 3:
    raise ValueError("triangles must be a list of vertex index triples.")
  if not 0 < len(triangles) <= max_triangles:
    raise ValueError(f"Expected 1 to {max_triangles} triangles.")
  if triangles.min() < 0 or triangles.max() >= len(vertices):
    raise ValueError("A triangle references a missing vertex.")
  if not np.isfinite(vertices).all():
    raise ValueError("vertices must be finite.")
  corners = vertices[triangles]
  if np.any(
    np.linalg.norm(
      np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]),
      axis=1,
    )
    == 0
  ):
    raise ValueError("The mesh contains a degenerate triangle.")
  # GLB seams can store the same point with different vertex indices.
  _, welded = np.unique(vertices, axis=0, return_inverse=True)
  faces = welded[triangles]
  edges = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
  _, counts = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
  # Every edge must occur exactly twice, once in each direction.
  if np.any(counts != 2) or len(np.unique(edges, axis=0)) != len(edges):
    raise ValueError("The mesh must be closed with outward-facing triangles.")
  volume = np.einsum(
    "ij,ij->i", corners[:, 0], np.cross(corners[:, 1], corners[:, 2])
  ).sum()
  if volume <= 0:
    raise ValueError("The mesh must be closed with outward-facing triangles.")
  return vertices, triangles


def read_glb(path, max_triangles=MAX_TRIANGLES):
  """Returns (vertices, triangles) of a .glb holding one triangle mesh."""
  data = pathlib.Path(path).read_bytes()
  json_length = struct.unpack_from("<I", data, 12)[0]
  gltf = json.loads(data[20 : 20 + json_length])
  binary = data[28 + json_length :]

  def read(index, dtype, width):
    accessor = gltf["accessors"][index]
    view = gltf["bufferViews"][accessor["bufferView"]]
    item_size = np.dtype(dtype).itemsize * width
    if view.get("byteStride", item_size) != item_size:
      raise ValueError("Interleaved vertex data is not supported.")
    start = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
    values = np.frombuffer(binary, dtype, accessor["count"] * width, start)
    return values.reshape(-1, width)

  (primitive,) = gltf["meshes"][0]["primitives"]
  vertices = read(primitive["attributes"]["POSITION"], "<f4", 3)
  if "indices" not in primitive:
    return validate_mesh(
      vertices, np.arange(len(vertices)).reshape(-1, 3), max_triangles
    )
  index_type = _INDEX_TYPES[
    gltf["accessors"][primitive["indices"]]["componentType"]
  ]
  triangles = read(primitive["indices"], index_type, 1).reshape(-1, 3)
  return validate_mesh(vertices, triangles, max_triangles)


def volume_centroid(corners):
  """Returns the centroid of the solid inside a closed mesh's triangles."""
  # Sum over the tetrahedra between each triangle and a point near the part,
  # which keeps the volumes small compared with the distance to the origin.
  origin = corners[0, 0]
  a, b, c = np.moveaxis(corners - origin, 1, 0)
  volumes = np.einsum("ij,ij->i", a, np.cross(b, c))
  return origin + volumes @ (a + b + c) / (4 * volumes.sum())


def ray_hits(origins, directions, corners):
  """Möller-Trumbore distances (rays x triangles); inf where there is no hit."""
  edge1 = corners[:, 1] - corners[:, 0]
  edge2 = corners[:, 2] - corners[:, 0]
  h = np.cross(directions[:, None, :], edge2[None])
  det = np.einsum("tk,rtk->rt", edge1, h)
  with np.errstate(divide="ignore", invalid="ignore"):
    inv = 1.0 / det
    s = origins[:, None, :] - corners[None, :, 0]
    u = np.einsum("rtk,rtk->rt", s, h) * inv
    q = np.cross(s, edge1[None])
    v = np.einsum("rk,rtk->rt", directions, q) * inv
    t = np.einsum("tk,rtk->rt", edge2, q) * inv
    hit = (
      (np.abs(det) > 1e-12) & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-6)
    )
  return np.where(hit, t, np.inf)


def world_triangles(vertices, triangles, world_t_object):
  """Returns world corners, unit normals, and twice each triangle's area."""
  rotation, translation = world_t_object[:3, :3], world_t_object[:3, 3]
  corners = vertices[triangles] @ rotation.T + translation
  normals = np.cross(
    corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]
  )
  areas = np.linalg.norm(normals, axis=1)
  normals /= np.where(areas > 0, areas, 1.0)[:, None]
  return corners, normals, areas
