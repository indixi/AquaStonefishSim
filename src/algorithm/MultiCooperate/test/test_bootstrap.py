import json
from pathlib import Path
import tempfile
import unittest
from multi_cooperate.scene.bootstrap import prepare_preview

PACKAGE=Path(__file__).resolve().parents[1]
AQUAFLOW=PACKAGE.parents[1]/"aquaflow_stonefish"

class BootstrapTests(unittest.TestCase):
    def prepare(self,d):
        return prepare_preview(PACKAGE/"config",AQUAFLOW,d/"shared_scene.json",d/"preview.scn",d/"trial.json",100,"1")

    def test_first_run_and_reuse(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp); sid=self.prepare(d)
            self.assertEqual(json.loads((d/"shared_scene.json").read_text())["scene_id"],sid)
            self.assertEqual(json.loads((d/"trial.json").read_text())["scene_id"],sid)
            self.assertTrue((d/"preview.scn").is_file())
            before=[(d/n).read_bytes() for n in ("shared_scene.json","trial.json")]
            self.assertEqual(self.prepare(d),sid)
            self.assertEqual(before,[(d/n).read_bytes() for n in ("shared_scene.json","trial.json")])

    def test_missing_derived_files_recovered(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);sid=self.prepare(d)
            (d/"preview.scn").unlink();(d/"trial.json").unlink()
            self.assertEqual(self.prepare(d),sid)
            self.assertTrue((d/"preview.scn").exists());self.assertTrue((d/"trial.json").exists())

    def test_invalid_existing_scene_not_overwritten(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);(d/"shared_scene.json").write_text("broken")
            with self.assertRaises(ValueError):self.prepare(d)
            self.assertEqual((d/"shared_scene.json").read_text(),"broken")

    def test_existing_mismatched_trial_not_overwritten(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);self.prepare(d)
            p=d/"trial.json";trial=json.loads(p.read_text());trial["scene_id"]="another";p.write_text(json.dumps(trial));before=p.read_bytes()
            with self.assertRaisesRegex(ValueError,"trial"):self.prepare(d)
            self.assertEqual(p.read_bytes(),before)

if __name__=="__main__":unittest.main()
