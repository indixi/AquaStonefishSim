import unittest, tempfile, pathlib, xml.etree.ElementTree as ET
from multi_cooperate.scene.stonefish_scene import build_preview

ROOT = pathlib.Path(__file__).resolve().parents[3]
class SceneTest(unittest.TestCase):
    def test_preserves_environment_and_isolates_three_robots(self):
        scene = {"robots": [{"name": n, "pose": [i,0,3.3,0]} for i,n in enumerate(["leader","follower_1","follower_2"])]}
        with tempfile.TemporaryDirectory() as d:
            p = build_preview(scene, ROOT / "aquaflow_stonefish", pathlib.Path(d)/"preview.scn")
            root=ET.parse(p).getroot()
            self.assertEqual(len(root.findall("robot")),3)
            self.assertEqual(len(root.findall("include")),0)
            self.assertIsNotNone(root.find("environment"))
            materials={x.get("name") for x in root.findall("materials/material")}
            self.assertTrue(all(x.get("name") in materials for x in root.findall(".//robot//material")))
            self.assertEqual([r.get("name") for r in root.findall("robot")],["leader","follower_1","follower_2"])
            self.assertTrue(all(r.get("fixed")=="true" for r in root.findall("robot")))
            self.assertNotIn("$(arg",ET.tostring(root,encoding="unicode"))
            names=[x.get("name") for x in root.findall("looks/look")]
            self.assertEqual(len(names),len(set(names)))
if __name__ == "__main__": unittest.main()

