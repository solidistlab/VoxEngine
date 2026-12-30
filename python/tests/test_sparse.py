import tempfile
import unittest
from pathlib import Path

from voxengine import SparseField, TriangleMesh, Volume, d3d11_device


class SparseTests(unittest.TestCase):
    def test_blocks(self):
        f = SparseField(2, 0.25)
        f.update([((-9, 0, 0), 1), ((1000000000, 0, 0), 4)])
        self.assertEqual((f.active_count, f.block_count), (2, 2))
        g = f.copy()
        g[-9, 0, 0] = 2
        self.assertEqual((f[-9, 0, 0], g.block_count), (1, 1))
        with self.assertRaises(ValueError):
            f.update([((0, 0, 0), 6), ((1, 2, 3), float("nan"))])
        self.assertEqual(f[0, 0, 0], 2)
        self.assertEqual(f.sample((-2.125, 0, 0)), 1.5)
        self.assertEqual(f.resample(0.125)[-17, 0, 0], 1.5)
        with self.assertRaises(ValueError):
            f.sample((0, 0, 0), "cubic")
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "grid.vsg"
            f.save(path)
            self.assertEqual(path.read_bytes()[:4], b"VSG1")
            self.assertEqual(Volume.open(path).load_field("field")[-9, 0, 0], 1)
            self.assertEqual(SparseField.load(path)[-9, 0, 0], 1)
            region = SparseField.load_region(path, (-10, 0, 0), (-9, 1, 1))
            self.assertEqual((region.block_count, region[-9, 0, 0]), (1, 1))
            with self.assertRaises(ValueError):
                SparseField.load_region(path, (1, 0, 0), (0, 0, 0))
            blocks = {}
            meta = SparseField.scan(path, lambda p, values: blocks.update({tuple(p): values}))
            self.assertEqual((meta.background, meta.spacing, meta.block_count), (2, 0.25, 0))
            self.assertEqual(blocks[-16, 0, 0][7 * 64], 1)
            self.assertEqual(len(blocks), 2)
            path.write_bytes(path.read_bytes()[:-1])
            with self.assertRaises(RuntimeError):
                SparseField.load(path)

    def test_surface(self):
        a = SparseField.sphere((0, 0, 0), 4.25, band=2)
        b = SparseField.sphere((3, 0, 0), 3, band=2)
        self.assertLess(a.intersection(b)[2, 0, 0], 0)
        self.assertGreater(a.difference(b)[2, 0, 0], 0)
        self.assertLess(a.union(b)[5, 0, 0], 0)
        mesh = a.to_mesh()
        mesh.check_closed()
        self.assertLess(SparseField.from_mesh(mesh, band=1.5)[0, 0, 0], 0)
        with self.assertRaises(ValueError):
            TriangleMesh(mesh.vertices, mesh.faces[:-1])
        self.assertLess(a.reinitialize(2).evolve(1, 1)[5, 0, 0], 0)
        if d3d11_device() is None:
            with self.assertRaises(ValueError):
                a.evolve(1, 0.5, "d3d11")
        else:
            self.assertAlmostEqual(a.evolve(1, 0.5, "d3d11")[3, 2, 1],
                                   a.evolve(1, 0.5)[3, 2, 1], places=5)


if __name__ == "__main__":
    unittest.main()
