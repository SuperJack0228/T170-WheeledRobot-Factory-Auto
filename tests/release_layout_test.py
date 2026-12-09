"""Install shared CMake resources, relocate them and boot a fake application."""
from pathlib import Path
import json
import os
import shutil
import subprocess
import socket
import sys
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import importlib.util
import yaml
import platform
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'python'))
from t170_common.runtime_package import create as create_runtime_manifest, verify as verify_runtime

ROOT = Path(__file__).resolve().parents[1]
CHECKER = Path(sys.argv.pop(1)).resolve()
spec = importlib.util.spec_from_file_location('release_dependency_check', ROOT / 'packaging/check_runtime.py')
dependency_check = importlib.util.module_from_spec(spec); spec.loader.exec_module(dependency_check)


class NativeDependencyPolicyTest(unittest.TestCase):
    def test_build_stage_rejects_old_dispatch_serializer_before_ldd(self):
        with tempfile.TemporaryDirectory() as temporary:
            stage=Path(temporary)/'stage';stage.mkdir()
            shutil.copyfile(ROOT/'packaging/runtime_requirements.json',stage/'runtime_requirements.json')
            results=[SimpleNamespace(returncode=0,stdout='install ok installed\t1.12.0',stderr=''),
                     SimpleNamespace(returncode=1,stdout='',stderr='')]
            with patch.object(dependency_check.subprocess,'run',side_effect=results) as calls:
                with self.assertRaisesRegex(ValueError,'1.13.0'):dependency_check.check(stage,Path(temporary)/'source')
                self.assertEqual(calls.call_count,1)

    def test_installed_dependency_policy(self):
        stage = Path('/tmp/installed package'); source = Path('/tmp/source')
        for output, accepted in [
            ('libarm.so => /tmp/installed package/lib/libarm.so (0x1000)\n', True),
            ('libarm.so => /tmp/source/dependencies/libarm.so (0x1000)\n', False),
            ('libarm.so => not found\n', False),
        ]:
            with self.subTest(output=output), patch.object(dependency_check.subprocess, 'run',
                    return_value=SimpleNamespace(returncode=0, stdout=output, stderr='')):
                if accepted: self.assertTrue(dependency_check.check(stage, source))
                else:
                    with self.assertRaises(ValueError): dependency_check.check(stage, source)


class InstalledLayoutTest(unittest.TestCase):
    def test_relocated_package_has_persistent_robot_configuration(self):
        self.check_relocated_package(external=False)

    def test_explicit_external_workspace_remains_supported(self):
        self.check_relocated_package(external=True)

    def check_relocated_package(self, external):
        with tempfile.TemporaryDirectory(prefix='t170-installed-') as temporary:
            base = Path(temporary); fixture = base / 'fixture'; fixture.mkdir()
            resources=base/'resources';resources.mkdir()
            for name in ('python','web_debug','assets','deploy','tools','docs','packaging'):
                shutil.copytree(ROOT/name,resources/name,
                    ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
            shutil.copytree(ROOT/'config',resources/'config')
            (resources/'config/.web-token').write_text('test-local-secret\n')
            (resources/'config/.fleet-tokens.yaml').write_text('tokens: {TH-T170C-0120: test-peer-secret}\n')
            fake = fixture / 't170_factory'
            fake.write_text('#!' + sys.executable + '\nimport os,json\nfrom pathlib import Path\np=Path(os.environ["T170_ROOT"]);(p/"launch_record.json").write_text(json.dumps(dict(os.environ)))\n')
            fake.chmod(0o755)
            (fixture / 'release.json').write_text(json.dumps(dict(version='layout-test',test_fixture=True,
                system=platform.system(),architecture=platform.machine()))+'\n')
            cmake = f'''cmake_minimum_required(VERSION 3.16)
project(layout_test NONE)
set(T170_PACKAGING_RESOURCES_ONLY ON)
include("{ROOT}/cmake/T170Packaging.cmake")
t170_install_resources("{resources}")
install(PROGRAMS "{fake}" "{CHECKER}" DESTINATION bin)
install(FILES "{fixture}/release.json" DESTINATION .)
install(FILES "{base / 'build'}/runtime_files.json" DESTINATION . OPTIONAL)
file(STRINGS "{resources}/packaging/VERSION" release_version LIMIT_COUNT 1)
t170_configure_archive("${{release_version}}")
'''
            (fixture / 'CMakeLists.txt').write_text(cmake)
            build = base / 'build'; install = base / 'install'
            subprocess.run(['cmake','-S',str(fixture),'-B',str(build)],check=True,capture_output=True)
            subprocess.run(['cmake','--install',str(build),'--prefix',str(install)],check=True,capture_output=True)
            create_runtime_manifest(install)
            shutil.copyfile(install/'runtime_files.json',build/'runtime_files.json')
            subprocess.run(['cpack','--config',str(build/'CPackConfig.cmake'),'-B',str(base/'archive')],check=True,capture_output=True)
            archives=list((base/'archive').glob('*.tar.gz'))
            self.assertEqual(len(archives),1)
            version=(ROOT/'packaging/VERSION').read_text().strip()
            package_name='t170-factory-'+version
            self.assertEqual(archives[0].name,package_name+'.tar.gz')
            checksum=Path(str(archives[0])+'.sha256')
            self.assertTrue(checksum.is_file())
            import hashlib
            self.assertEqual(checksum.read_text().split()[0],hashlib.sha256(archives[0].read_bytes()).hexdigest())
            extracted=base/'extracted';extracted.mkdir()
            subprocess.run(['tar','-xzf',str(archives[0]),'-C',str(extracted)],check=True,capture_output=True)
            contents=list(extracted.iterdir());self.assertEqual(len(contents),1)
            self.assertEqual(contents[0].name,package_name)
            package=base/'relocated package';contents[0].rename(package)
            shutil.rmtree(install);shutil.rmtree(fixture);shutil.rmtree(build);shutil.rmtree(resources)
            self.assertEqual(verify_runtime(package)['version'],'layout-test')
            self.assertFalse((package / 'src').exists())
            self.assertFalse((package / 'assets/models/archive').exists())
            self.assertTrue((package / 'assets/models/best1130.pt').is_file())
            self.assertTrue((package / 'tools/upgrade_robot.py').is_file())
            self.assertTrue((package / 'tools/bootstrap_robot.py').is_file())
            self.assertTrue((package / 'tools/apply_place_update.py').is_file())
            self.assertTrue(os.access(package / 'deploy/build_update.sh', os.X_OK))
            self.assertTrue(os.access(package / 'deploy/bootstrap_robot.sh', os.X_OK))
            self.assertTrue(os.access(package / 'deploy/first_waist.sh', os.X_OK))
            self.assertTrue((package / 'deploy/apt/linux-apt-repo.gpg').is_file())
            self.assertTrue((package / 'deploy/apt/sdk_packages.txt').is_file())
            self.assertTrue((package / 'docs/FIRST_ROBOT_SETUP.md').is_file())
            subprocess.run([sys.executable,str(package/'tools/bootstrap_robot.py'),'--help'],check=True,capture_output=True)
            self.assertTrue((package / 'deploy/upgrade_robot.sh').is_file())
            self.assertTrue((package / 'docs/V1_RELEASE_AND_FIRST_DEPLOYMENT.md').is_file())
            version=(ROOT/'packaging/VERSION').read_text().strip()
            self.assertTrue((package / ('docs/RELEASE_NOTES_'+version+'.md')).is_file())
            self.assertTrue((package / 'docs/WEB_CONVEYOR_UPDATE_20261208.md').is_file())
            self.assertTrue((package / 'docs/V1_1_3_RELEASE.md').is_file())
            self.assertTrue((package / 'docs/V1_2_0_RELEASE.md').is_file())
            self.assertTrue((package / 'docs/V1_2_1_RELEASE.md').is_file())
            self.assertTrue((package / 'docs/DISPATCH_DIGITAL_TWIN_20261203.md').is_file())
            self.assertEqual(json.loads((package/'runtime_requirements.json').read_text())['deb_packages'],
                {'ti5-jindi-faactory-robot-client':'1.13.0'})
            self.assertEqual(json.loads((package/'runtime_requirements.json').read_text())['deb_version_match'],'release')
            self.assertTrue((package / 'docs/V1_1_RELEASE.md').is_file())
            self.assertFalse((package / 'config/.web-token').exists())
            self.assertFalse((package / 'config/.fleet-tokens.yaml').exists())
            self.assertFalse((package / 'config/robots/TH-T170C-0120').exists())
            self.assertTrue((package / 'share/config-template/deployment.yaml').is_file())
            self.assertTrue((package / 'config').is_dir())
            self.assertFalse((package / 'config').is_symlink())
            self.assertFalse((package / 'share/config').exists())
            self.assertIsNone(yaml.safe_load((package / 'config/deployment.yaml').read_text())['manifest'])
            self.assertFalse(list((package / 'config/calibration').glob('*/tasks')))
            workspace = base / 'persistent workspace' if external else package
            env = dict(os.environ, T170_PYTHON=sys.executable,
                       T170_STATE_DIR=str(base/'state'), T170_LOG_DIR=str(base/'logs'))
            env.pop('T170_WORKSPACE',None)
            if external: env['T170_WORKSPACE']=str(workspace)
            for key in ('T170_ROOT','T170_RUNTIME_DIR','T170_CONFIG_DIR','T170_DEPLOYMENT','T170_BINARY_ROOT'):
                env.pop(key,None)
            subprocess.run([sys.executable,str(package/'tools/setup_robot.py'),'TH-T170C-0125','--model','3',
                            '--head-serial','test-head','--left-serial','test-left','--right-serial','test-right'],env=env,check=True,capture_output=True)
            self.assertEqual((workspace/'runtime_requirements.json').resolve(),(package/'runtime_requirements.json').resolve())
            defaults=yaml.safe_load((workspace/'config/defaults/new_robot_quick_params.yaml').read_text())
            initial=yaml.safe_load((workspace/'config/robots/TH-T170C-0125/quick_params.yaml').read_text())
            for belt,settings in defaults.items():
                for field,value in settings.items():self.assertEqual(initial[belt][field],value)
            camera=yaml.safe_load((workspace/'config/robots/TH-T170C-0125/cameras/realsense_cameras.yaml').read_text())['realsense']
            self.assertEqual(camera['left_hand']['image_rotation_deg'],0)
            self.assertEqual(camera['right_hand']['image_rotation_deg'],180)
            launch = ['bash',str(package/'deploy/run_maintenance.sh')]
            launched=subprocess.run(launch,env=env,capture_output=True,text=True)
            self.assertEqual(launched.returncode,0,launched.stderr+launched.stdout)
            run = next((base/'state').glob('session.*/runtime'))
            self.assertEqual(json.loads((run/'deployment_resolved.json').read_text())['robot_id'],'TH-T170C-0125')
            self.assertEqual(json.loads((run/'deployment_resolved.json').read_text())['resource_root'],str(workspace.resolve()))
            quick = workspace/'config/robots/TH-T170C-0125/quick_params.yaml'
            data = yaml.safe_load(quick.read_text());data['head_grasp']['grasp_z_offset_m']=-.017;quick.write_text(yaml.safe_dump(data))
            subprocess.run([sys.executable,str(package/'tools/apply_config.py'),'--validate-only'],env=env,check=True,capture_output=True)
            subprocess.run(launch,env=env,check=True,capture_output=True)
            runs = list((base/'state').glob('session.*/runtime'))
            self.assertEqual(len(runs),2)
            self.assertIn(-.017,[yaml.safe_load((p/'config/effective_params.yaml').read_text())['head_grasp']['grasp_z_offset_m'] for p in runs])
            self.assertEqual(yaml.safe_load(quick.read_text())['head_grasp']['grasp_z_offset_m'],-.017)
            with socket.socket() as sock:
                sock.bind(('127.0.0.1',0));port=str(sock.getsockname()[1])
            result=subprocess.run([sys.executable,str(package/'tools/upgrade_robot.py'),
                '--robot-port',port,'--web-port',port],env=env,check=True,capture_output=True,text=True)
            self.assertEqual(json.loads(result.stdout)['version'],'layout-test')
            self.assertEqual(yaml.safe_load(quick.read_text())['head_grasp']['grasp_z_offset_m'],-.017)


if __name__ == '__main__': unittest.main()
