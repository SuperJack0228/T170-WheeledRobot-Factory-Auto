"""Pristine runtime transfer integrity; never contacts a robot."""
import importlib.util
import json
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'python'))
from t170_common.runtime_package import create,verify,native_dependencies,validate_sdk_requirements


class RuntimePackageTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)
        for folder in ('robots','deployments','calibration'):(self.root/'config'/folder).mkdir(parents=True)
        (self.root/'config/deployment.yaml').write_text('manifest: null\n')
        (self.root/'release.json').write_text(json.dumps(dict(version='1.1.1',git_commit='test',
            system=platform.system(),architecture=platform.machine())))
        (self.root/'bin').mkdir();(self.root/'bin/t170_factory').write_bytes(b'test executable')
        (self.root/'bin/t170_factory').chmod(0o755)

    def test_exact_transfer_and_changed_or_missing_files(self):
        create(self.root);self.assertEqual(verify(self.root)['version'],'1.1.1')
        program=self.root/'bin/t170_factory';old=program.read_bytes();program.write_bytes(b'corrupted')
        with self.assertRaisesRegex(ValueError,'校验失败'):verify(self.root)
        program.write_bytes(old);(self.root/'unexpected').touch()
        with self.assertRaisesRegex(ValueError,'额外文件'):verify(self.root)

    def test_configured_source_or_other_robot_is_not_distributable(self):
        (self.root/'config/deployment.yaml').write_text('manifest: deployments/TH-T170C-0120.yaml\n')
        with self.assertRaisesRegex(ValueError,'未建档'):create(self.root)
        (self.root/'config/deployment.yaml').write_text('manifest: null\n')
        (self.root/'config/robots/TH-T170C-0120').mkdir()
        with self.assertRaisesRegex(ValueError,'构建机器人'):create(self.root)

    def test_secrets_architecture_and_native_missing_symbols(self):
        secret=self.root/'config/.web-token';secret.write_text('local-only')
        with self.assertRaisesRegex(ValueError,'令牌'):create(self.root)
        secret.unlink();create(self.root)
        with patch('t170_common.runtime_package.platform.machine',return_value='unsupported'):
            with self.assertRaisesRegex(ValueError,'架构'):verify(self.root)
        with patch('t170_common.runtime_package.platform.system',return_value='Linux'),patch(
                't170_common.runtime_package.subprocess.run',return_value=subprocess.CompletedProcess(
                    [],0,stdout='undefined symbol: report_exception\n',stderr='')):
            with self.assertRaisesRegex(ValueError,'undefined symbol'):native_dependencies(self.root)

    def test_new_sdk_version_is_required_before_native_install_checks(self):
        shutil.copyfile(ROOT/'packaging/runtime_requirements.json',self.root/'runtime_requirements.json')
        package='ti5-jindi-faactory-robot-client'
        def run(command, **kwargs):
            if command[0]=='dpkg-query':
                return subprocess.CompletedProcess(command,0,stdout='install ok installed\t1.12.0',stderr='')
            return subprocess.CompletedProcess(command,1,stdout='',stderr='')
        with patch('t170_common.runtime_package.platform.system',return_value='Linux'),patch(
                't170_common.runtime_package.subprocess.run',side_effect=run) as calls:
            with self.assertRaisesRegex(ValueError,'1.13.0'):native_dependencies(self.root)
            self.assertEqual(calls.call_count,1)
        for version in ('1.13.0','1.13.0-1','1.13.0+20261204','1.13.0~20261204',
                        '1.13.0.20261204','2:1.13.0-ubuntu1'):
            with self.subTest(version=version), patch('t170_common.runtime_package.subprocess.run',
                    return_value=subprocess.CompletedProcess([],0,stdout='install ok installed\t'+version,stderr='')) as calls:
                self.assertEqual(validate_sdk_requirements(self.root),{package:version})
                self.assertEqual(calls.call_count,1)
        for version in ('1.12.0','1.13.1','1.14.0','11.13.0','1.13.00broken','unknown'):
            with self.subTest(version=version), patch('t170_common.runtime_package.subprocess.run',
                    return_value=subprocess.CompletedProcess([],0,stdout='install ok installed\t'+version,stderr='')):
                with self.assertRaisesRegex(ValueError,'版本不兼容'):validate_sdk_requirements(self.root)
        with patch('t170_common.runtime_package.subprocess.run',return_value=
                subprocess.CompletedProcess([],1,stdout='',stderr='')):
            with self.assertRaisesRegex(ValueError,'未确认完整安装'):validate_sdk_requirements(self.root)

    def test_legacy_minimum_policy_and_missing_sdk_tool(self):
        (self.root/'runtime_requirements.json').write_text(json.dumps(
            dict(schema_version=1,deb_packages={'legacy-sdk':'1.12.0'})))
        with patch('t170_common.runtime_package.subprocess.run',side_effect=[
                subprocess.CompletedProcess([],0,stdout='install ok installed\t1.13.0-1',stderr=''),
                subprocess.CompletedProcess([],0,stdout='',stderr='')]) as calls:
            self.assertEqual(validate_sdk_requirements(self.root),{'legacy-sdk':'1.13.0-1'})
            self.assertEqual(calls.call_args.args[0],['dpkg','--compare-versions','1.13.0-1','ge','1.12.0'])
        with patch('t170_common.runtime_package.subprocess.run',side_effect=FileNotFoundError('dpkg-query')):
            with self.assertRaisesRegex(ValueError,'无法检查'):validate_sdk_requirements(self.root)

    def test_matching_sdk_suffix_does_not_bypass_native_symbols(self):
        shutil.copyfile(ROOT/'packaging/runtime_requirements.json',self.root/'runtime_requirements.json')
        with patch('t170_common.runtime_package.platform.system',return_value='Linux'), patch(
                't170_common.runtime_package.subprocess.run',side_effect=[
                    subprocess.CompletedProcess([],0,stdout='install ok installed\t1.13.0~20261204',stderr=''),
                    subprocess.CompletedProcess([],0,stdout='undefined symbol: report_exception',stderr='')]) as calls:
            with self.assertRaisesRegex(ValueError,'undefined symbol'):native_dependencies(self.root)
            self.assertEqual(calls.call_args.args[0][0:2],['ldd','-r'])

    def test_release_templates_do_not_contain_no120_or_task_references(self):
        output=self.root/'pristine'
        subprocess.run([sys.executable,str(ROOT/'packaging/prepare_config.py'),str(ROOT/'config'),str(output)],check=True)
        self.assertFalse((output/'robots/TH-T170C-0120').exists())
        self.assertTrue((output/'robots/TH-T170C-0124').is_dir())
        self.assertFalse(list((output/'calibration').glob('*/tasks')))
        self.assertEqual((output/'deployment.yaml').read_text(),'manifest: null\n')
        self.assertIn('selected_group: 1',(output/'sites/current_factory/maintenance_workcells.yaml').read_text())

    @unittest.skipUnless(shutil.which('rsync'),'rsync not installed')
    def test_copy_dest_uses_previous_files_without_linking_mutable_config(self):
        create(self.root)
        received=self.root.parent/(self.root.name+'-received')
        self.addCleanup(shutil.rmtree,received,True)
        subprocess.run(['rsync','-a','--copy-dest='+str(self.root),str(self.root)+'/',str(received)+'/'],
                       check=True,capture_output=True)
        self.assertEqual(verify(received)['version'],'1.1.1')
        selector=self.root/'config/deployment.yaml'
        (received/'config/deployment.yaml').write_text('manifest: deployments/TH-T170C-0124.yaml\n')
        self.assertEqual(selector.read_text(),'manifest: null\n')


if __name__=='__main__':unittest.main()
