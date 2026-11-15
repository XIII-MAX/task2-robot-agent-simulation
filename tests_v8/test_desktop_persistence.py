"""Desktop entry recovery must not depend on the ephemeral desktop directory."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


@unittest.skipUnless(sys.platform=='linux','desktop installer runs on the Ubuntu developer machine')
class TestDesktopPersistence(unittest.TestCase):
    def test_reinstall_recovers_desktop_from_persistent_project_without_starting_services(self):
        source=Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);project=root/'persistent-project';tools=project/'tools_v8';tools.mkdir(parents=True)
            for name in ('install_console_desktop.sh','start_console.sh','stop_console.sh'):
                shutil.copyfile(source/'tools_v8'/name,tools/name)
            desktop=root/'ephemeral-desktop';commands=root/'bin';commands.mkdir()
            xdg=commands/'xdg-user-dir';xdg.write_text('#!/bin/sh\nprintf "%s\\n" "$TASK2_TEST_DESKTOP"\n');xdg.chmod(0o700)
            env=dict(os.environ,PATH=str(commands)+os.pathsep+os.environ['PATH'],TASK2_TEST_DESKTOP=str(desktop))
            run=lambda:subprocess.run(['bash',str(tools/'install_console_desktop.sh')],env=env,capture_output=True,text=True,check=True)
            run();names=('Robot-Agent-Console.desktop','Stop-Robot-Agent-Console.desktop')
            saved={}
            for name in names:
                master=project/'deployment/desktop'/name
                self.assertTrue(master.is_file(),'desktop launcher master must live in persistent project storage')
                saved[name]=master.read_bytes();self.assertEqual(saved[name],(desktop/name).read_bytes())
                self.assertIn(str(project/'tools_v8').encode(),saved[name])
            shutil.rmtree(desktop);run()
            for name in names:self.assertEqual((desktop/name).read_bytes(),saved[name])
            self.assertFalse((project/'runs').exists(),'installing desktop launchers must not launch the platform or Agent')
