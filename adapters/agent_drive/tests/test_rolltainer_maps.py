"""Check the paired static room and the individual contacts on its moving rack."""
import hashlib
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from export_rolltainer_maps import WORLD, export
from generate_world_map import generate_map_pcd_from_world
from rolltainer_world_gen import render_rolltainer_pose_world_sdf
from stage_rolltainer_map import stage


class RoomTest(unittest.TestCase):
    def test_stationary_map_and_room_frame(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "room"
            export(WORLD, folder)
            original = Path(tmp) / "slice.pcd"
            generate_map_pcd_from_world(str(WORLD), str(original))
            lines = original.read_text().split("DATA ascii\n")[1].splitlines()
            reference = {struct.pack("<fff", *map(float, line.split())) for line in lines}
            planar = (folder / "room_2d.pcd").read_bytes().split(b"DATA binary\n")[1]
            self.assertEqual(reference, {planar[i:i+12] for i in range(0, len(planar), 12)})
            scene = (folder / "room.pcd").read_bytes().split(b"DATA binary\n")[1]
            floor = False
            for x, y, z in struct.iter_unpack("<fff", scene):
                if abs(x-1.5) < 0.5 and abs(y) < 1:
                    self.assertEqual(z, 0)
                    floor = True
            self.assertTrue(floor)
            with self.assertRaises(FileExistsError):
                export(WORLD, folder)

    def test_dynamic_rack(self):
        self.assertEqual(WORLD.read_text(), render_rolltainer_pose_world_sdf("rack_long_entry_start"))
        rack = ET.parse(WORLD).find(".//model[@name='rolltainer_0']")
        self.assertEqual(rack.findtext("static"), "false")
        self.assertEqual(len(rack.findall("joint")), 8)
        shapes = {e.get("name"): e for e in rack.iter("collision")}
        self.assertNotIn("frame_base_col", shapes)
        self.assertNotIn("upper_rack_col", shapes)
        self.assertEqual(sum(k.startswith("long_rail_") for k in shapes), 2)
        dividers = [shapes[f"divider_{i}_col"] for i in range(13)]
        for a, b in zip(dividers, dividers[1:]):
            x = float(a.findtext("pose").split()[0])
            pitch = float(b.findtext("pose").split()[0]) - x
            thickness = float(a.findtext("geometry/box/size").split()[0])
            self.assertAlmostEqual(pitch - thickness, 0.101)

    def test_stage_refuses_unrelated_world_and_stale_tiles(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "room"
            files = ["room.pcd", "room_2d.pcd", "map.yaml", "tiles/tiles.yaml",
                     "tiles/t_0_0.bin", "topology/topo_map.yaml", "world.sha256"]
            manifest = []
            for name in files:
                path = src / name
                path.parent.mkdir(exist_ok=True, parents=True)
                path.write_text(hashlib.sha256(WORLD.read_bytes()).hexdigest() if name == "world.sha256" else name)
                manifest.append(f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {name}\n")
            (src / "inputs.sha256").write_text("".join(manifest))
            with self.assertRaisesRegex(ValueError, "different world"):
                stage(src, src / "map.yaml", Path(tmp) / "wrong")
            result = stage(src, WORLD, Path(tmp) / "maps")
            self.assertEqual(result.relative_to(tmp).as_posix(), "maps/room/room_2d.pcd")
            (src / "tiles/t_0_0.bin").write_text("stale")
            with self.assertRaisesRegex(ValueError, "content changed"):
                stage(src, WORLD, Path(tmp) / "bad")
            (src / "unrelated.txt").write_text("unexpected")
            with self.assertRaisesRegex(ValueError, "Unexpected file"):
                stage(src, WORLD, Path(tmp) / "extra")


if __name__ == "__main__":
    unittest.main()
