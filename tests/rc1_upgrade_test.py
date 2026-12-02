"""Actual first-release defaults/profile -> current code, no robot IO."""
import importlib.util
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
import platform
import subprocess
import os
import yaml

ROOT=Path(__file__).resolve().parents[1]
CHECKER=Path(sys.argv.pop(1)).resolve()
sys.path[:0]=[str(ROOT/'python'),str(ROOT)]
from t170_common.deployment import resolve
from t170_common.runtime_package import create, verify
spec=importlib.util.spec_from_file_location('upgrade_robot',ROOT/'tools/upgrade_robot.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


class Rc1UpgradeTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.base=Path(self.temp.name);self.source=self.base/'old-rc1';self.package=self.base/'new'
        shared=json.loads((ROOT/'python/t170_common/upgrade_baselines/1.0.0-rc.1.json').read_text())['files']
        robot=json.loads((ROOT/'tests/fixtures/rc1_no124.json').read_text())['files']
        for name,content in {**{'config/'+k:v for k,v in shared.items()},**robot}.items():
            path=self.source/name;path.parent.mkdir(parents=True,exist_ok=True);path.write_text(content)
        (self.source/'release.json').write_text(json.dumps({'version':'1.0.0-rc.1'}))
        shutil.copytree(ROOT/'config',self.package/'config')
        shutil.copytree(ROOT/'config',self.package/'share/config-template')
        (self.package/'config/deployment.yaml').write_text('manifest: null\n')
        (self.package/'release.json').write_text(json.dumps({'version':'1.1.1'}))
        (self.package/'bin').mkdir();(self.package/'bin/t170_config_dump').symlink_to(CHECKER)
        (self.source/'config/.web-token').write_text('rc1-local-secret\n')

    def upgrade(self):
        return module.upgrade(self.package,self.package,self.base/'backups',self.source,
                              expected_robot='TH-T170C-0124')

    def test_real_rc1_keeps_local_settings_and_only_this_robot(self):
        quick=self.source/'config/robots/TH-T170C-0124/quick_params.yaml'
        old=yaml.safe_load(quick.read_text());old['head_grasp']['goal_x_offset']=.0173
        old['head_grasp']['right_grasp_z_offset_m']=-.0123
        quick.write_text(yaml.safe_dump(old));before=quick.read_bytes()
        task=self.source/'config/calibration/TH-T170C-0124/tasks'
        refs={str(p.relative_to(task)):p.read_bytes() for p in task.glob('*/*.yaml')}
        result=self.upgrade()
        current=yaml.safe_load((self.package/quick.relative_to(self.source)).read_text())
        def compare(a,b,prefix=''):
            for key,value in a.items():
                if prefix=='chassis' and key in ('tray_station','belt_station','out_station','tray2_station'):continue
                if isinstance(value,dict):compare(value,b[key],key if not prefix else prefix+'.'+key)
                else:self.assertEqual(value,b[key],prefix+'.'+key)
        compare(old,current)
        self.assertEqual(quick.read_bytes(),before)
        self.assertFalse(result['task_offsets_migrated'])
        self.assertFalse(result['pending_model_calibrations'])
        self.assertEqual(current['tray']['z_ref_m'],-.618)
        for name,data in refs.items():self.assertEqual((self.package/'config/calibration/TH-T170C-0124/tasks'/name).read_bytes(),data)
        self.assertFalse((self.package/'config/robots/TH-T170C-0120').exists())
        self.assertFalse((self.package/'config/deployments/TH-T170C-0120.yaml').exists())
        camera=yaml.safe_load((self.package/'config/robots/TH-T170C-0124/cameras/realsense_cameras.yaml').read_text())['realsense']
        self.assertEqual(camera['left_hand']['image_rotation_deg'],180)
        self.assertEqual(camera['right_hand']['image_rotation_deg'],0)
        self.assertEqual((self.package/'config/.web-token').read_text(),'rc1-local-secret\n')
        record=resolve(self.package,self.package/'config/deployments/TH-T170C-0124.yaml',self.base/'runtime')
        pose=yaml.safe_load((self.base/'runtime/config/vision/pose_params.yaml').read_text())
        self.assertEqual(pose['segmentation']['hand_model'],'assets/models/best1130.pt')
        self.assertEqual(record['robot_id'],'TH-T170C-0124')
        subprocess.run([str(CHECKER),str(self.base/'runtime/config/effective_params.yaml'),str(self.base/'snapshot.yaml')],
                       check=True,capture_output=True,env=dict(os.environ,T170_ROOT=str(self.base/'runtime'),
                       T170_CONFIG_DIR=str(self.base/'runtime/config')))
        loaded=yaml.safe_load((self.base/'snapshot.yaml').read_text())
        self.assertFalse(loaded['pending_model_calibrations'])
        for family in ('calibrated_placement','calibrated_tray_grasp'):
            self.assertEqual([len(group) for group in loaded['visual_servo'][family]],[1,1])
        catalog=yaml.safe_load((self.package/'config/sites/current_factory/maintenance_workcells.yaml').read_text())
        self.assertEqual(catalog['selected_group'],1)
        self.assertEqual((Path(result['backup'])/'config/robots/TH-T170C-0124/quick_params.yaml').read_bytes(),before)

    def test_wrong_robot_or_foreign_reference_rejected_before_import(self):
        manifest=self.source/'config/deployments/TH-T170C-0124.yaml'
        with self.assertRaisesRegex(ValueError,'机器人编号不匹配'):
            module.upgrade(self.package,self.package,self.base/'backups',self.source,expected_robot='TH-T170C-0120')
        doc=yaml.safe_load(manifest.read_text())
        doc['files']['config/left_hand_to_base_result.yaml']='config/calibration/TH-T170C-0120/hand_eye/left.yaml'
        manifest.write_text(yaml.safe_dump(doc))
        with self.assertRaisesRegex(ValueError,'其他机器人'):self.upgrade()
        self.assertIsNone(yaml.safe_load((self.package/'config/deployment.yaml').read_text())['manifest'])

    def test_incompatible_reference_does_not_silently_disable_servo(self):
        path=self.source/'config/calibration/TH-T170C-0124/tasks/grasp/left.yaml'
        data=json.loads(path.read_text());data['model_fingerprint']='unmatched-historical-model'
        path.write_text(yaml.safe_dump(data));before=path.read_bytes()
        with self.assertRaisesRegex(ValueError,'不能静默忽略'):self.upgrade()
        self.assertEqual(path.read_bytes(),before)
        self.assertIsNone(yaml.safe_load((self.package/'config/deployment.yaml').read_text())['manifest'])

    def test_custom_shared_parameter_and_old_group_are_preserved(self):
        pose=self.source/'config/sites/current_factory/vision/pose_params.yaml'
        data=yaml.safe_load(pose.read_text());data['segmentation']['conf']=.37
        pose.write_text(yaml.safe_dump(data))
        quick=self.source/'config/robots/TH-T170C-0124/quick_params.yaml'
        data=yaml.safe_load(quick.read_text());data['chassis'].update(tray_station='AP6',belt_station='AP9',out_station='AP8',tray2_station='AP10')
        quick.write_text(yaml.safe_dump(data))
        self.upgrade()
        data=yaml.safe_load((self.package/pose.relative_to(self.source)).read_text())
        self.assertEqual(data['segmentation']['conf'],.37)
        self.assertEqual(data['segmentation']['hand_model'],'assets/models/best1130.pt')
        catalog=yaml.safe_load((self.package/'config/sites/current_factory/maintenance_workcells.yaml').read_text())
        self.assertEqual(catalog['selected_group'],2)

    @unittest.skipUnless(shutil.which('rsync'),'rsync not installed')
    def test_real_rsync_pristine_runtime_then_rc1_import(self):
        source=self.base/'distributable';source.mkdir()
        subprocess.run([sys.executable,str(ROOT/'packaging/prepare_config.py'),str(ROOT/'config'),str(source/'config')],check=True)
        shutil.copytree(source/'config',source/'share/config-template')
        (source/'bin').mkdir();shutil.copy2(CHECKER,source/'bin/t170_config_dump')
        (source/'bin/t170_factory').write_text('#!/bin/sh\nexit 0\n');(source/'bin/t170_factory').chmod(0o755)
        (source/'release.json').write_text(json.dumps(dict(version='1.1.1',git_commit='fixture',
            system=platform.system(),architecture=platform.machine())))
        create(source)
        received=self.base/'received'
        subprocess.run(['rsync','-a','--partial',str(source)+'/',str(received)+'/'],check=True,capture_output=True)
        self.assertEqual(verify(received)['version'],'1.1.1')
        refs=self.source/'config/calibration/TH-T170C-0124/tasks'
        before={str(p.relative_to(self.source)):p.read_bytes() for p in (self.source/'config').rglob('*') if p.is_file()}
        result=module.upgrade(received,received,self.base/'backups',self.source,expected_robot='TH-T170C-0124')
        self.assertEqual(result['robot_id'],'TH-T170C-0124')
        self.assertFalse((received/'config/robots/TH-T170C-0120').exists())
        self.assertEqual(set(p.name for p in (received/'config/deployments').glob('*.yaml')),{'TH-T170C-0124.yaml'})
        for path in refs.glob('*/*.yaml'):
            relative=path.relative_to(self.source)
            self.assertEqual((received/relative).read_bytes(),before[str(relative)])
        self.assertEqual(before,{str(p.relative_to(self.source)):p.read_bytes() for p in (self.source/'config').rglob('*') if p.is_file()})


if __name__=='__main__':unittest.main()
