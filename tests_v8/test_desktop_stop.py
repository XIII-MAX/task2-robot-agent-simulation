from pathlib import Path
import tempfile
import unittest
from tools_v8.stop_console import process_kind


class TestDesktopStop(unittest.TestCase):
    def test_only_exact_project_worker_is_selected(self):
        with tempfile.TemporaryDirectory() as root:
            args=['python','-u','-m','closed_loop_v8.run_demo','--mode','live']
            self.assertEqual(process_kind(root,root,args),'agent')
            self.assertIsNone(process_kind(root,Path(root)/'other',args))
            self.assertIsNone(process_kind(root,root,['python','other.py','closed_loop_v8.run_demo']))
            self.assertIsNone(process_kind(root,root,['python','-m','tools_v8.full_fleet_smoke']))
            self.assertIsNone(process_kind(root,root,['isaacsim','--version']))

    def test_personal_browser_is_not_selected(self):
        with tempfile.TemporaryDirectory() as root:
            profile='--user-data-dir='+str(Path(root).resolve()/'runs/console-browser-profile')
            self.assertEqual(process_kind(root,root,['/opt/google/chrome/chrome',profile]),'browser')
            self.assertIsNone(process_kind(root,root,['/opt/google/chrome/chrome']))
            self.assertIsNone(process_kind(root,root,['/opt/google/chrome/chrome',profile+'-personal']))

    def test_host_specific_console_profile_survives_machine_migration(self):
        import socket
        with tempfile.TemporaryDirectory() as root:
            base=Path(root).resolve()/'runs/console-browser-profile'
            owned='--user-data-dir='+str(base/socket.gethostname())
            self.assertEqual(process_kind(root,root,['/opt/google/chrome/chrome',owned]),'browser')
            other='--user-data-dir='+str(base/'a-different-host')
            self.assertIsNone(process_kind(root,root,['/opt/google/chrome/chrome',other]))
