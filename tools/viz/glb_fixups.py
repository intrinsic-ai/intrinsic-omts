# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Makes the workcell GLB meshes renderable by RViz on ROS 2 Jazzy.

Two things that RViz release does not handle:
  * textures embedded in the GLB (rendered almost black): replaced by their
    average colour;
  * meshes that rely on being drawn two-sided, or whose triangles are wound
    the other way (rendered as hollow shells because front faces are culled):
    every triangle is added a second time with reversed winding.
"""
import io
import json
import struct

import numpy as np

_INDEX_DTYPES = {5121: np.uint8, 5123: np.uint16, 5125: np.uint32}


def _average_colour(doc, bin_chunk, texture_index):
  try:
    from PIL import Image  # pylint: disable=g-import-not-at-top

    image = doc["images"][doc["textures"][texture_index]["source"]]
    view = doc["bufferViews"][image["bufferView"]]
    start = view.get("byteOffset", 0)
    img = Image.open(io.BytesIO(bytes(bin_chunk[start:start + view["byteLength"]])))
    pixels = list(img.convert("RGB").resize((16, 16)).getdata())
    # glTF base colours are linear; image values are sRGB.
    return [round((sum(p[c] for p in pixels) / len(pixels) / 255.0) ** 2.2, 4) for c in range(3)] + [1.0]
  except Exception:  # pylint: disable=broad-except
    return [0.6, 0.6, 0.6, 1.0]


def _flatten_textures(doc, bin_chunk):
  for material in doc.get("materials", []):
    pbr = material.setdefault("pbrMetallicRoughness", {})
    texture = pbr.pop("baseColorTexture", None)
    if texture is not None:
      colour = _average_colour(doc, bin_chunk, texture["index"])
      factor = pbr.get("baseColorFactor", [1.0, 1.0, 1.0, 1.0])
      pbr["baseColorFactor"] = [round(a * b, 4) for a, b in zip(colour, factor)]
    pbr.pop("metallicRoughnessTexture", None)
    for key in ("normalTexture", "occlusionTexture", "emissiveTexture"):
      material.pop(key, None)
  for key in ("textures", "images", "samplers"):
    doc.pop(key, None)
  for mesh in doc.get("meshes", []):
    for primitive in mesh["primitives"]:
      for attribute in [a for a in primitive["attributes"] if a.startswith("TEXCOORD")]:
        del primitive["attributes"][attribute]


def _negated_normals(doc, bin_chunk, accessor_index):
  """Appends a negated copy of a float VEC3 normal accessor, returns its index."""
  if accessor_index is None:
    return None
  accessor = doc["accessors"][accessor_index]
  if accessor["componentType"] != 5126 or accessor["type"] != "VEC3" or "bufferView" not in accessor:
    return None
  view = doc["bufferViews"][accessor["bufferView"]]
  start = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
  stride = view.get("byteStride", 12)
  raw = np.frombuffer(bytes(bin_chunk[start:start + (accessor["count"] - 1) * stride + 12]), dtype=np.uint8)
  rows = np.lib.stride_tricks.as_strided(raw, shape=(accessor["count"], 12), strides=(stride, 1))
  negated = (-np.ascontiguousarray(rows).view(np.float32)).tobytes()
  bin_chunk.extend(b"\x00" * (-len(bin_chunk) % 4))
  doc["bufferViews"].append({"buffer": 0, "byteOffset": len(bin_chunk), "byteLength": len(negated), "target": 34962})
  bin_chunk.extend(negated)
  new_accessor = dict(accessor, bufferView=len(doc["bufferViews"]) - 1)
  new_accessor.pop("byteOffset", None)
  doc["accessors"].append(new_accessor)
  return len(doc["accessors"]) - 1


def _add_reversed_triangles(doc, bin_chunk):
  for mesh in doc.get("meshes", []):
    for primitive in list(mesh["primitives"]):
      if primitive.get("mode", 4) != 4 or "indices" not in primitive:
        continue
      accessor = doc["accessors"][primitive["indices"]]
      dtype = _INDEX_DTYPES.get(accessor["componentType"])
      if dtype is None or "bufferView" not in accessor or accessor["count"] % 3:
        continue
      view = doc["bufferViews"][accessor["bufferView"]]
      start = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
      indices = np.frombuffer(bytes(bin_chunk[start:start + accessor["count"] * np.dtype(dtype).itemsize]), dtype=dtype)
      reversed_bytes = np.ascontiguousarray(indices.reshape(-1, 3)[:, ::-1]).tobytes()
      bin_chunk.extend(b"\x00" * (-len(bin_chunk) % 4))
      doc["bufferViews"].append({"buffer": 0, "byteOffset": len(bin_chunk), "byteLength": len(reversed_bytes), "target": 34963})
      bin_chunk.extend(reversed_bytes)
      new_accessor = dict(accessor, bufferView=len(doc["bufferViews"]) - 1)
      new_accessor.pop("byteOffset", None)
      doc["accessors"].append(new_accessor)
      reversed_primitive = dict(primitive, indices=len(doc["accessors"]) - 1)
      normal = _negated_normals(doc, bin_chunk, primitive["attributes"].get("NORMAL"))
      if normal is not None:
        reversed_primitive["attributes"] = dict(primitive["attributes"], NORMAL=normal)
      mesh["primitives"].append(reversed_primitive)


def fix_glb(data: bytes) -> bytes:
  """Returns the GLB with flat colours and two-sided triangles."""
  if data[:4] != b"glTF":
    return data
  json_len = struct.unpack("<I", data[12:16])[0]
  doc = json.loads(data[20:20 + json_len])
  rest = data[20 + json_len:]
  if rest[4:8] != b"BIN\x00":
    return data
  bin_chunk = bytearray(rest[8:8 + struct.unpack("<I", rest[:4])[0]])
  _flatten_textures(doc, bin_chunk)
  _add_reversed_triangles(doc, bin_chunk)
  bin_chunk.extend(b"\x00" * (-len(bin_chunk) % 4))
  doc["buffers"][0]["byteLength"] = len(bin_chunk)
  new_json = json.dumps(doc, separators=(",", ":")).encode()
  new_json += b" " * (-len(new_json) % 4)
  body = (struct.pack("<I4s", len(new_json), b"JSON") + new_json + struct.pack("<I4s", len(bin_chunk), b"BIN\x00") + bytes(bin_chunk))
  return b"glTF" + struct.pack("<II", 2, 12 + len(body)) + body
