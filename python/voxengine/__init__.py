"""Dense and sparse 3D fields. Level sets are negative inside."""

from array import array
from pathlib import Path
import struct
import sys
import zlib

from ._native import (Field, IndexedField, NarrowBand, SparseField, TriangleMesh, Volume, VolumeBuilder,
                      d3d11_device, distance_transform)

__all__ = ["Field", "SparseField", "TriangleMesh", "IndexedField", "NarrowBand", "Volume", "VolumeBuilder",
           "d3d11_device", "distance_transform", "write_vtk", "write_slice_png"]


def write_vtk(field: Field, path: str | Path) -> None:
    """Write phi as binary legacy VTK point data."""
    nx, ny, nz = field.shape
    h = field.spacing
    data = memoryview(field)
    header = (
        "# vtk DataFile Version 3.0\nVoxEngine scalar field\nBINARY\n"
        f"DATASET STRUCTURED_POINTS\nDIMENSIONS {nx} {ny} {nz}\n"
        f"ORIGIN 0 0 0\nSPACING {h} {h} {h}\nPOINT_DATA {nx * ny * nz}\n"
        "SCALARS phi double 1\nLOOKUP_TABLE default\n"
    )
    with Path(path).open("wb") as stream:
        stream.write(header.encode("ascii"))
        # VTK uses big-endian values with x fastest.
        for z in range(nz):
            plane = array("d", (data[x, y, z] for y in range(ny) for x in range(nx)))
            if sys.byteorder == "little":
                plane.byteswap()
            plane.tofile(stream)


def _chunk(kind: bytes, data: bytes) -> bytes:
    return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))


def write_slice_png(field: Field, path: str | Path, *, z: int | None = None, scale: int = 1) -> None:
    """Plot XY with +y up, teal inside, blue outside and white near zero."""
    nx, ny, nz = field.shape
    if z is None:
        z = nz // 2
    if not isinstance(z, int) or not 0 <= z < nz:
        raise IndexError("z outside field")
    if not isinstance(scale, int) or scale < 1:
        raise ValueError("scale must be a positive integer")
    width, height = (nx - 1) * scale + 1, (ny - 1) * scale + 1
    view = memoryview(field)
    rows = bytearray()
    for j in reversed(range(height)):
        y, dy = divmod(j, scale)
        t = dy / scale
        row = [(1 - t) * view[x, y, z] + t * view[x, min(y + 1, ny - 1), z]
               for x in range(nx)]
        rows.append(0)  # PNG filter type None
        for i in range(width):
            x, dx = divmod(i, scale)
            t = dx / scale
            phi = (1 - t) * row[x] + t * row[min(x + 1, nx - 1)]
            distance = abs(phi) / field.spacing
            base = (18, 119, 118) if phi < 0 else (14, 27, 49)
            edge = (78, 226, 186) if phi < 0 else (52, 112, 172)
            shade = 1 / (1 + distance / 4)
            line = max(0, 1 - distance * scale / 1.6)
            for low, high in zip(base, edge):
                rows.append(round((low + (high - low) * shade) * (1 - line) + 255 * line))
    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    Path(path).write_bytes(b"\x89PNG\r\n\x1a\n" + _chunk(b"IHDR", header)
                           + _chunk(b"IDAT", zlib.compress(rows)) + _chunk(b"IEND", b""))
