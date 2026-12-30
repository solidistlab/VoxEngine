"""Test the built package using the standard library."""

import math
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
import unittest
import zlib

from voxengine import Field, write_slice_png, write_vtk


class FieldTests(unittest.TestCase):
    def test_buffer_owns_field_and_preserves_xyz(self):
        field = Field.from_values((2, 3, 4), range(24), spacing=0.25)
        self.assertEqual(field[1, 0, 2], 14)
        view = memoryview(field)
        del field
        self.assertEqual(view.shape, (2, 3, 4))
        self.assertEqual(view.strides, (96, 32, 8))
        self.assertEqual(view[1, 2, 3], 23)
        self.assertTrue(view.readonly)
        with self.assertRaises(TypeError):
            view[0, 0, 0] = 12.0

    def test_shape_operations(self):
        a = Field.sphere((9, 3, 3), (1, 0.5, 0.5), 1.5, spacing=0.5)
        b = Field.sphere(a.shape, (3, 0.5, 0.5), 1.5, spacing=0.5)
        self.assertEqual(a[2, 1, 1], -1.5)
        self.assertEqual(a[5, 1, 1], 0)
        self.assertEqual(a.union(b)[6, 1, 1], -1.5)
        self.assertEqual(a.intersection(b)[4, 1, 1], -0.5)
        diff = a.difference(b)
        self.assertEqual(diff[4, 1, 1], 0.5)
        self.assertEqual(diff[2, 1, 1], -0.5)
        self.assertEqual(a[4, 1, 1], -0.5)
        self.assertEqual(diff.spacing, a.spacing)

    def test_plane_translation_in_physical_units(self):
        for axis in range(3):
            shape = [1, 1, 1]
            shape[axis] = 65
            plane = Field.from_values(shape, ((i - 32) * 0.25 for i in range(65)), 0.25)
            center = [0, 0, 0]
            center[axis] = 32
            for speed in (-0.25, 0.25):
                moved = plane.evolve(speed=speed, duration=2)
                self.assertAlmostEqual(moved[center], -2 * speed, places=12)
                self.assertEqual(plane[center], 0)

    def test_sphere_surface(self):
        sphere = Field.sphere((41, 41, 41), (5, 5, 5), 2, 0.25)
        for speed in (-1, 1):
            moved = sphere.evolve(speed, 0.5)
            surface = 20 + 8 + speed * 2
            # Allow 0.05 cells of axial error.
            self.assertAlmostEqual(moved[surface, 20, 20], 0, delta=0.05 * sphere.spacing)
            self.assertLess(moved[surface - 1, 20, 20], 0)
            self.assertGreater(moved[surface + 1, 20, 20], 0)

    def test_stationary_and_clamped_boundary(self):
        f = Field((4, 3, 2), -1.5)
        self.assertEqual(bytes(f.evolve(1, 1)), bytes(f))
        varying = Field.from_values(f.shape, range(24))
        self.assertEqual(bytes(varying.evolve(0, 1)), bytes(varying))
        self.assertEqual(bytes(varying.evolve(-1, 0)), bytes(varying))

    def test_reject_invalid_inputs(self):
        f = Field((2, 3, 4))
        for op in (
            lambda: Field((2, 0, 4)), lambda: Field((-1, 3, 4)),
            lambda: Field(f.shape, spacing=0), lambda: Field(f.shape, math.inf),
            lambda: Field.sphere(f.shape, (0, 0, 0), -1),
            lambda: Field.from_values(f.shape, [math.nan] * 24),
            lambda: Field.from_values(f.shape, range(25)),
            lambda: Field.from_values(f.shape, range(23)),
            lambda: f.union(Field((4, 3, 2))), lambda: f.difference(Field(f.shape, spacing=2)),
            lambda: f.evolve(1, -1), lambda: f.evolve(math.nan, 1),
            lambda: f.evolve(1, math.inf),
        ):
            with self.subTest(op=op), self.assertRaises(ValueError):
                op()
        with self.assertRaises(OverflowError):
            Field((2**30, 2**30, 32))
        for index in ((-1, 0, 0), (0, 3, 0), (0, 0, 4)):
            with self.assertRaises(IndexError):
                f[index]

    def test_vtk_order_and_spacing(self):
        f = Field.from_values((2, 3, 2), range(12), 0.25)
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "field.vtk"
            write_vtk(f, path)
            header, data = path.read_bytes().split(b"LOOKUP_TABLE default\n")
        self.assertIn(b"DIMENSIONS 2 3 2\n", header)
        self.assertIn(b"SPACING 0.25 0.25 0.25\n", header)
        self.assertEqual(struct.unpack(">12d", data), (0, 6, 2, 8, 4, 10, 1, 7, 3, 9, 5, 11))

    def test_slice_orientation(self):
        f = Field.from_values((2, 3, 2), [0 if i == 5 else -4 for i in range(12)])
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "slice.png"
            with self.assertRaises(IndexError):
                write_slice_png(f, path, z=2)
            with self.assertRaises(ValueError):
                write_slice_png(f, path, scale=0)
            write_slice_png(f, path, z=1, scale=2)
            png = path.read_bytes()
        self.assertTrue(png.startswith(b"\x89PNG\r\n\x1a\n"))
        self.assertEqual(struct.unpack_from(">II", png, 16), (3, 5))
        start = png.index(b"IDAT") + 4
        pixels = zlib.decompress(png[start:])
        self.assertEqual(len(pixels), 5 * (1 + 3 * 3))
        # Upper left is (0, 2, 1).
        self.assertEqual(pixels[1:4], b"\xff\xff\xff")
        self.assertNotEqual(pixels[-3:], pixels[1:4])


if __name__ == "__main__":
    unittest.main()
