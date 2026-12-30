import tempfile
import unittest
from pathlib import Path

from voxengine import SparseField, Volume, VolumeBuilder


class VolumeTests(unittest.TestCase):
    def test_mixed_sides(self):
        field = SparseField(1, 0.5)
        field[-5, 0, 0] = field[16, 1, 2] = -1
        builder = VolumeBuilder()
        builder.add_grid("a", "small", field, block_side=4)
        builder.add_grid("b", "large", field, block_side=16)
        builder.add_values("a", "labels", "u8", 0, [((-5, 0, 0), 9)], 0.5, block_side=4)
        with self.assertRaises(ValueError):
            builder.add_grid("a", "mismatch", field, block_side=16)
        with self.assertRaises(ValueError):
            builder.add_grid("bad", "invalid", field, block_side=6)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "mixed.vsg"
            builder.build().save(path)
            v = Volume.open(path)
            self.assertEqual(v.topology_info("a")["block_side"], 4)
            self.assertEqual(v.topology_info("b")["block_side"], 16)
            self.assertEqual(v.sample("labels", (-5, 0, 0)), 9)
            for name in ["small", "large"]:
                self.assertEqual(v.sample(name, (-5, 0, 0)), -1)
                loaded = v.load_field(name)
                self.assertEqual(loaded.block_side, 8)
                self.assertEqual(loaded[16, 1, 2], -1)
                self.assertEqual(loaded.active_count, 2)
            del v

    def test_shared_and_independent(self):
        grid = SparseField(2, 0.25)
        grid[-8, 0, 0] = grid[0, 0, 0] = -1
        builder = VolumeBuilder()
        builder.metadata = {"title": "demo"}
        builder.set_transform("main", [1, 0, 0, 4, 0, 1, 0, 1, 0, 0, 2, 0])
        builder.add_grid("main", "surface", grid, {"role": "levelset"})
        builder.add_values("main", "label", "u8", 0, [((-8, 0, 0), 1), ((0, 0, 0), 2)], 0.25)
        builder.add_grid("other", "independent", grid)
        builder.add_values("separate", "v", "array[3]<f32>", (0, 0, 0), [((1, 2, 3), (2, 4, 6))])
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "fields.vsg"
            builder.build().save(path)
            self.assertEqual(path.read_bytes()[:4], b"VSG1")
            vol = Volume.open(path)
            self.assertEqual(vol.metadata, {"title": "demo"})
            self.assertEqual(vol.field_info("surface")["blocks"], 1)
            self.assertEqual(vol.field_info("surface")["metadata"], {"role": "levelset"})
            self.assertEqual(vol.topology_info("main")["leaves"], 2)
            self.assertEqual(vol.topology_info("other")["leaves"], 1)
            self.assertEqual(vol.index_to_world("main", (4, 4, 4)), [5, 2, 2])
            self.assertEqual(vol.world_to_index("main", (5, 2, 2)), [4, 4, 4])
            self.assertEqual(vol.sample("v", (1, 2, 3)), [2, 4, 6])
            self.assertEqual(vol.sample("label", (-8, 0, 0)), 1)
            self.assertEqual(vol.sample("label", (0, 0, 0)), 2)
            self.assertEqual(vol.load_field("surface").active_count, 2)
            with self.assertRaises(ValueError):
                vol.save(path)
            with self.assertRaises(ValueError):
                vol.load_field("label")
            other = path.with_name("copy.vsg")
            vol.save(other)
            self.assertEqual(other.read_bytes(), path.read_bytes())
            del vol
            self.assertEqual(Volume.load(other).load_field("surface")[-8, 0, 0], -1)


if __name__ == "__main__":
    unittest.main()
