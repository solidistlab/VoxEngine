import math
import tempfile
import unittest
from pathlib import Path

from voxengine import IndexedField, SparseField, d3d11_device, distance_transform


class Operations(unittest.TestCase):
    def test_analysis(self):
        f = SparseField(spacing=2)
        f[7, 1, 0] = 1
        self.assertEqual(f.measure()["volume"], 8)
        self.assertEqual(f.measure()["area"], 24)
        levels = f.pyramid(2)
        self.assertEqual(levels[1][3, 0, 0], 0.125)
        self.assertEqual(levels[1].spacing, 4)
        dilated = f.morphology("dilate")
        self.assertEqual(dilated.active_count, 7)
        self.assertEqual(dilated.morphology("erode").active_count, 1)
        dilated[7, 1, 0] = 0
        self.assertEqual(dilated.fill_holes((4, -2, -3), (10, 4, 3)).active_count, 7)
        self.assertEqual(distance_transform([1, 0, 0, 0], (2, 2), (3, 4))[-1], 5)
        self.assertEqual(distance_transform([1] + [0] * 7, (2, 2, 2))[-1], math.sqrt(3))

    def test_edit(self):
        f = SparseField()
        f[7, 0, 1] = 1
        f[-90, 0, 0] = 1
        original = f.copy()
        f[8, 0, 1] = 1
        for mode in ("gaussian", "median", "bilateral"):
            full = f.filter(mode)
            updated, count = f.update_filter(original, original.filter(mode), mode)
            self.assertEqual(count, 27)
            self.assertEqual(updated.active_count, full.active_count)
            self.assertEqual(updated[7, 0, 1], full[7, 0, 1])
            self.assertEqual(updated[-90, 0, 0], full[-90, 0, 0])

    def test_storage(self):
        f = SparseField.sphere((0, 0, 0), 6.25, band=3)
        band = f.narrow_band(1.5)
        self.assertLess(band.band_samples, f.active_count)
        self.assertEqual(band.expand()[0, 0, 0], -1.5)
        self.assertGreater(f.measure(iso=0)["cells"], 0)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "index.vsg"
            f.save(path)
            with IndexedField(path, cache_blocks=1) as reader:
                self.assertEqual(reader.reads, 0)
                self.assertEqual(reader[0, 0, 0], -3)
                self.assertEqual(reader[-1, 0, 0], -3)
                self.assertEqual((reader.reads, reader.cached_blocks), (2, 1))
            with self.assertRaises(RuntimeError):
                reader[0, 0, 0]
        if d3d11_device() is not None:
            moved = f.evolve(0.75, 1.25, "d3d11_resident")
            self.assertAlmostEqual(moved[7, 0, 0], f.evolve(0.75, 1.25)[7, 0, 0], places=5)


if __name__ == "__main__":
    unittest.main()
