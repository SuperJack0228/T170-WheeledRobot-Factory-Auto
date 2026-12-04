"""New robot bootstrap; system installs and RealSense enumeration are inert ports."""
from contextlib import redirect_stdout
import importlib.util
import io
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import yaml

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('bootstrap_robot', ROOT/'tools/bootstrap_robot.py')
bootstrap=importlib.util.module_from_spec(spec);spec.loader.exec_module(bootstrap)
CAMERAS=[dict(serial='head-1',name='Intel RealSense D435I',usb='3.2',port='head'),
         dict(serial='hand-a',name='Intel RealSense D405',usb='3.2',port='port-a'),
         dict(serial='hand-b',name='Intel RealSense D405',usb='3.2',port='port-b')]

class BootstrapRobotTest(unittest.TestCase):
    def test_left_right_are_explicit_and_cannot_duplicate(self):
        with redirect_stdout(io.StringIO()):
            chosen=bootstrap.select_cameras(CAMERAS,prompt=lambda _: '3')
        self.assertEqual(chosen,dict(head='head-1',left='hand-b',right='hand-a'))
        with self.assertRaisesRegex(ValueError,'重复'):
            bootstrap.select_cameras(CAMERAS,dict(head='head-1',left='hand-a',right='hand-a'))
        with self.assertRaisesRegex(ValueError,'三台'):bootstrap.select_cameras(CAMERAS[:2])

    def test_source_key_and_explicit_sdk_install_no_hardware(self):
        with patch.object(bootstrap.platform,'system',return_value='Linux'),patch.object(
                bootstrap.platform,'machine',return_value='aarch64'),patch.object(bootstrap.os,'geteuid',return_value=1000),patch.object(
                bootstrap.subprocess,'run',return_value=SimpleNamespace(returncode=0,
                    stdout='ti5-jindi-faactory-robot-client | 1.13.0~jammy1 | company\n')) as calls:
            bootstrap.install_sdks()
        commands=[call.args[0] for call in calls.call_args_list]
        self.assertTrue(any(c[1:3]==['apt-get','update'] for c in commands))
        install=next(c for c in commands if c[1:3]==['apt-get','install'])
        self.assertIn('ti5-device-sdk',install);self.assertIn('ti5-jindi-faactory-robot-client=1.13.0~jammy1',install)
        self.assertTrue(any('/usr/share/keyrings/linux-apt-repo.gpg' in c for c in commands))
        self.assertFalse(any('first_waist' in ' '.join(c) or 't170_factory' in c for c in commands))

    def test_camera_scan_only_queries_info_no_stream(self):
        fields=SimpleNamespace(serial_number='serial',name='name',usb_type_descriptor='usb',physical_port='port')
        class Device:
            def supports(self,key):return True
            def get_info(self,key):return dict(serial='abc',name='D405',usb='3.2',port='usb-port')[key]
        rs=SimpleNamespace(camera_info=fields,context=lambda:SimpleNamespace(query_devices=lambda:[Device()]))
        with patch.object(bootstrap.importlib,'import_module',return_value=rs):
            self.assertEqual(bootstrap.scan_cameras()[0]['serial'],'abc')

    def test_unmatched_dispatch_sdk_is_not_installed(self):
        with patch.object(bootstrap.platform,'system',return_value='Linux'),patch.object(
                bootstrap.platform,'machine',return_value='aarch64'),patch.object(bootstrap.os,'geteuid',return_value=1000),patch.object(
                bootstrap.subprocess,'run',return_value=SimpleNamespace(returncode=0,
                    stdout='ti5-jindi-faactory-robot-client | 1.14.0~jammy1 | company\n')) as calls:
            with self.assertRaisesRegex(ValueError,'没有.*对应版本'):bootstrap.install_sdks()
        self.assertFalse(any('install' in c.args[0] and 'apt-get' in c.args[0] for c in calls.call_args_list))

    def test_terminal_creates_profile_with_new_offsets_and_keeps_existing(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);shutil.copytree(ROOT/'config',root/'config')
            old=root/'config/robots/TH-T170C-0120/quick_params.yaml';before=old.read_bytes()
            args=['--skip-sdk','--workspace',str(root),'--robot-id','125','--model','3',
                  '--head-serial','head-1','--left-serial','hand-a','--right-serial','hand-b']
            with patch.object(bootstrap,'scan_cameras',return_value=CAMERAS),redirect_stdout(io.StringIO()):
                self.assertEqual(bootstrap.main(args),0)
            folder=root/'config/robots/TH-T170C-0125'
            quick=yaml.safe_load((folder/'quick_params.yaml').read_text())
            reference=yaml.safe_load(old.read_text())
            for belt in ('conveyor','conveyor2'):
                for operation in ('grasp_offset','offset'):
                    for hand in ('left','right'):
                        for axis in ('x','y'):
                            self.assertEqual(quick[belt][operation][hand][axis],reference[belt][operation][hand][axis])
                        self.assertEqual(quick[belt][operation][hand]['z'],0)
            camera=yaml.safe_load((folder/'cameras/realsense_cameras.yaml').read_text())['realsense']
            self.assertEqual(camera['left_hand']['serial'],'hand-a')
            self.assertEqual(camera['right_hand']['image_rotation_deg'],180)
            self.assertEqual(old.read_bytes(),before)
            quick_path=folder/'quick_params.yaml'
            with quick_path.open('a') as stream:stream.write('# local adjustment preserved\n')
            saved=quick_path.read_bytes()
            with patch.object(bootstrap,'scan_cameras',return_value=CAMERAS),redirect_stdout(io.StringIO()):
                self.assertEqual(bootstrap.main(args),0)
            self.assertEqual(quick_path.read_bytes(),saved)

if __name__=='__main__':unittest.main()
