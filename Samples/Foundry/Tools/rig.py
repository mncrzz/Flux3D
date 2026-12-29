"""Edit a view model as an OBJ while preserving its skinning and material indices."""
import argparse
from math import isfinite
from pathlib import Path
import struct

ASSETS = Path(__file__).resolve().parents[1] / "Assets/Foundry"
MODELS = {"g17": ("Range", 0), "k24": ("Armory", 0), "r30": ("Armory", 1), "p6": ("Armory", 2)}
VERTEX = struct.Struct("<12f")


def read_model(model):
    name, part = MODELS[model]
    data = bytearray((ASSETS / (name + ".frig")).read_bytes())
    magic, version, vertices, indices, parts = struct.unpack_from("<4s4I", data)
    base = 20 + parts * 8
    triangles = base + vertices * VERTEX.size
    if magic != b"FRIG" or version != 1 or parts <= part or triangles + indices * 4 != len(data):
        raise ValueError("Invalid FRIG mesh directory")
    first, count = struct.unpack_from("<2I", data, 20 + 8 * part)
    if not count or count % 3 or first + count > indices:
        raise ValueError("Invalid triangle range")
    index = struct.unpack_from(f"<{count}I", data, triangles + 4 * first)
    keys = sorted(set(index))
    if keys[-1] >= vertices:
        raise ValueError("Invalid vertex index")
    offsets = [base + VERTEX.size * key for key in keys]
    local = {key: i for i, key in enumerate(keys, 1)}
    return data, offsets, [local[i] for i in index]


def export_obj(model, path):
    data, offsets, index = read_model(model)
    with path.open("x", encoding="ascii", newline="\n") as out:
        out.write(f"o {model}\n")
        for label, start, size in (("v", 0, 3), ("vt", 6, 2), ("vn", 3, 3)):
            for offset in offsets:
                values = VERTEX.unpack_from(data, offset)[start:start + size]
                out.write(label + " " + " ".join(f"{n:.9g}" for n in values) + "\n")
        for i in range(0, len(index), 3):
            out.write("f " + " ".join(f"{j}/{j}/{j}" for j in index[i:i + 3]) + "\n")


def apply_obj(model, path, output):
    data, offsets, index = read_model(model)
    arrays = {"v": [], "vt": [], "vn": []}
    corners = {}
    cursor = 0
    with path.open(encoding="utf-8-sig") as src:
        for line in src:
            fields = line.partition("#")[0].split()
            if not fields:
                continue
            tag = fields[0]
            if tag in arrays:
                size = 2 if tag == "vt" else 3
                values = tuple(map(float, fields[1:size + 1]))
                if len(values) != size or not all(isfinite(x) for x in values):
                    raise ValueError(f"Bad {tag} in OBJ")
                arrays[tag].append(values)
            elif tag == "f":
                if len(fields) != 4:
                    raise ValueError("Preserve the original triangles")
                for corner in fields[1:]:
                    v, uv, n = map(int, corner.split("/"))
                    if cursor >= len(index) or v != index[cursor]:
                        raise ValueError("Keep the original vertex and triangle order")
                    if min(v, uv, n) <= 0 or corners.setdefault(v, (uv, n)) != (uv, n):
                        raise ValueError("Use positive indices and a single UV and normal per vertex")
                    cursor += 1
    if cursor != len(index) or len(arrays["v"]) != len(offsets):
        raise ValueError("The edited mesh has a different topology")
    for v, offset in enumerate(offsets, 1):
        uv, n = corners[v]
        # The last four floats hold surface, joint, blend weight and occlusion.
        struct.pack_into("<8f", data, offset, *arrays["v"][v - 1], *arrays["vn"][n - 1], *arrays["vt"][uv - 1])
    with output.open("xb") as file:
        file.write(data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", choices=MODELS)
    parser.add_argument("obj", type=Path)
    parser.add_argument("--apply", metavar="NEW.frig", type=Path, help="write the edited OBJ to a new rig file")
    args = parser.parse_args()
    try:
        if args.apply:
            apply_obj(args.model, args.obj, args.apply)
        else:
            export_obj(args.model, args.obj)
    except (OSError, ValueError, IndexError, OverflowError, struct.error) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
