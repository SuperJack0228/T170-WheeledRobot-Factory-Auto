"""Extend an old robot profile using its own effective pose; no robot IO."""
from pathlib import Path
import importlib.util
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch
import yaml

ROOT=Path(__file__).resolve().parents[1]
CHECKER=Path(sys.argv.pop(1)).resolve()
sys.path[:0]=[str(ROOT/'python'),str(ROOT)]
from t170_common.config_workspace import ConfigWorkspace
from t170_common.config_upgrade import fill_missing_quick_fields
from t170_common.deployment import resolve
spec=importlib.util.spec_from_file_location('apply_place_update',ROOT/'tools/apply_place_update.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)

class PlaceParameterUpdateTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)/'robot';shutil.copytree(ROOT/'config',self.root/'config')
        self.ws=ConfigWorkspace(self.root,str(CHECKER))
        self.manifest,self.doc=self.ws.manifest();self.quick=self.ws.source_file('motion')
        data=yaml.safe_load(self.quick.read_text())
        data['tray2_place'].pop('near_rpy_deg',None)
        for belt in ('conveyor','conveyor2'):data[belt].pop('place_release_close_ratio',None)
        self.quick.write_text(yaml.safe_dump(data,sort_keys=False))
        site=self.root/'config/sites/current_factory/tray_and_navigation.yaml'
        shared=yaml.safe_load(site.read_text())
        self.pose={'left':[1,53,-37],'right':[-2,54,38]}
        shared['tray2_place']['rpy_deg']=self.pose
        site.write_text(yaml.safe_dump(shared,sort_keys=False))

    def test_old_profile_remains_valid_and_update_preserves_local_values(self):
        before=yaml.safe_load(self.quick.read_text())
        result=module.update(self.root,checker=str(CHECKER))
        self.assertTrue(result['changed']);self.assertTrue(Path(result['backup']).is_file())
        expected=yaml.safe_load(self.quick.read_text())
        self.assertEqual(expected['tray2_place'].pop('near_rpy_deg'),self.pose)
        for belt in ('conveyor','conveyor2'):
            self.assertEqual(expected[belt].pop('place_release_close_ratio'),.35)
        self.assertEqual(expected,before)
        self.assertEqual(module.update(self.root,checker=str(CHECKER))['changed'],False)

    def test_existing_near_pose_is_not_reset(self):
        data=yaml.safe_load(self.quick.read_text());custom={'left':[2,46,-29],'right':[0,48,31]}
        data['tray2_place']['near_rpy_deg']=custom;self.quick.write_text(yaml.safe_dump(data))
        module.update(self.root,checker=str(CHECKER))
        self.assertEqual(yaml.safe_load(self.quick.read_text())['tray2_place']['near_rpy_deg'],custom)

    def test_old_checker_is_rejected_before_persistent_writes(self):
        before=self.quick.read_bytes();fake=self.root/'old_dump'
        fake.write_text('#!'+sys.executable+'\nimport sys\nfrom pathlib import Path\nPath(sys.argv[2]).write_text("conveyor: {}\\n")\n')
        fake.chmod(0o755)
        with self.assertRaisesRegex(ValueError,'旧版本'):module.update(self.root,checker=str(fake))
        self.assertEqual(self.quick.read_bytes(),before)
        self.assertFalse(list(self.quick.parent.glob('quick_params_before_place_*')))

    def test_failed_validation_rolls_back(self):
        before=self.quick.read_bytes()
        with patch.object(ConfigWorkspace,'_apply',side_effect=ValueError('rejected')):
            with self.assertRaisesRegex(ValueError,'rejected'):module.update(self.root,checker=str(CHECKER))
        self.assertEqual(self.quick.read_bytes(),before)

    def test_package_upgrade_also_inherits_this_robots_pose(self):
        self.assertTrue(fill_missing_quick_fields(self.root,ROOT/'config',self.doc['robot_id']))
        saved=yaml.safe_load(self.quick.read_text())
        self.assertEqual(saved['tray2_place']['near_rpy_deg'],self.pose)
        self.assertEqual(saved['conveyor2']['place_release_close_ratio'],.35)

    def test_package_upgrade_fills_missing_windows_and_preserves_local_tuning(self):
        data=yaml.safe_load(self.quick.read_text())
        data['conveyor']['grasp_window']['x_m']=[-.07,.13]
        data['conveyor'].pop('place_check_window')
        data['conveyor2'].pop('grasp_window')
        data['conveyor2'].pop('place_check_window')
        self.quick.write_text(yaml.safe_dump(data,sort_keys=False))
        self.assertTrue(fill_missing_quick_fields(self.root,ROOT/'config',self.doc['robot_id']))
        saved=yaml.safe_load(self.quick.read_text())
        self.assertEqual(saved['conveyor']['grasp_window']['x_m'],[-.07,.13])
        self.assertEqual(saved['conveyor']['place_check_window'],dict(x_m=[-.12,0],y_m=[-.03,.03]))
        self.assertEqual(saved['conveyor2']['grasp_window'],dict(x_m=[-.08,.10],y_m=[.09,.14]))
        resolve(self.root,self.manifest,self.root/'verified-runtime')

if __name__=='__main__':unittest.main()
