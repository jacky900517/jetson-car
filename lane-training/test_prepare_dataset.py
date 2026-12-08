import json
from pathlib import Path
import tempfile
import unittest

from PIL import Image

from prepare_dataset import polygon_row, prepare


class DatasetTests(unittest.TestCase):
    def shape(self, points):
        return dict(label="lane", shape_type="polygon", group_id=None, points=points)

    def fixture(self, root, video, color, shapes):
        folder = root / video
        folder.mkdir(parents=True)
        Image.new("RGB", (100, 50), color).save(folder / "frame.png")
        (folder / "frame.json").write_text(json.dumps(dict(
            imagePath="frame.png", imageWidth=100, imageHeight=50, shapes=shapes)))

    def test_normalization_preserves_boundary_and_removes_duplicate_closure(self):
        row = polygon_row(self.shape([[0, 0], [100, 0], [100, 50], [0, 0]]), 100, 50)
        self.assertEqual(row, "0 0.00000000 0.00000000 1.00000000 0.00000000 1.00000000 1.00000000")

    def test_invalid_polygons_fail(self):
        for points in ([[0, 0], [101, 0], [10, 20]], [[0, 0], [1, 1], [2, 2]],
                       [[0, 0], [float("nan"), 0], [10, 20]],
                       [[0, 0], [100, 40], [0, 30], [80, 0]]):
            with self.subTest(points=points), self.assertRaises(ValueError):
                polygon_row(self.shape(points), 100, 50)

    def test_separate_instances_empty_labels_and_originals_preserved(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            shapes = [self.shape([[0, 0], [10, 0], [10, 20]]), self.shape([[80, 0], [90, 0], [90, 20]])]
            self.fixture(root / "source", "a", "red", shapes)
            self.fixture(root / "source", "b", "blue", [])
            before = (root / "source/a/frame.json").read_bytes()
            manifest = prepare(root / "source", root / "out", ["a"], ["b"])
            self.assertEqual(len((root / "out/labels/train/a/frame.txt").read_text().splitlines()), 2)
            self.assertEqual((root / "out/labels/val/b/frame.txt").read_text(), "")
            self.assertEqual((root / "source/a/frame.json").read_bytes(), before)
            self.assertEqual(len(manifest["records"]), 2)
            with self.assertRaises(ValueError):
                prepare(root / "source", root / "out", ["a"], ["b"])

    def test_leakage_and_unreviewed_images_rejected(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            self.fixture(root / "source", "a", "red", [])
            self.fixture(root / "source", "b", "red", [])
            with self.assertRaisesRegex(ValueError, "Duplicate image"):
                prepare(root / "source", root / "out", ["a"], ["b"])
            self.assertFalse((root / "out").exists())
            (root / "source/b/frame.json").unlink()
            with self.assertRaisesRegex(ValueError, "matching JSON"):
                prepare(root / "source", root / "out", ["a"], ["b"])
            with self.assertRaisesRegex(ValueError, "different"):
                prepare(root / "source", root / "out", ["a"], ["a"])


if __name__ == "__main__":
    unittest.main()
