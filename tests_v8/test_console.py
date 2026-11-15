import json
from pathlib import Path
import tempfile
import unittest


class TestConsole(unittest.TestCase):
    def test_two_sensor_clients_wait_for_shared_camera_instead_of_failing_busy(self):
        import threading,io
        from concurrent.futures import ThreadPoolExecutor,TimeoutError
        from unittest.mock import patch
        from closed_loop_v8.console import RunController
        class Process:
            def poll(self):return None
        first_entered=threading.Event();release=threading.Event();calls=[]
        def camera(request,timeout):
            actor=json.loads(request.data)['actor'];calls.append(actor)
            if actor=='U1':first_entered.set();release.wait(2)
            return io.BytesIO(json.dumps({'actor':actor}).encode())
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);cfg=root/'scene.json';cfg.write_text('{}');index=root/'index.json';index.write_text(json.dumps({'scene_config':str(cfg)}))
            controller=RunController(root,index,root/'private.json');controller.process=Process();controller.current=root/'run'
            with patch('closed_loop_v8.console.urlopen',side_effect=camera),ThreadPoolExecutor(max_workers=2) as pool:
                first=pool.submit(controller.sensor,{'actor':'U1'});self.assertTrue(first_entered.wait(1))
                second=pool.submit(controller.sensor,{'actor':'U2'})
                try:
                    with self.assertRaises(TimeoutError):second.result(timeout=.05)
                finally:release.set()
                self.assertEqual(first.result(timeout=1)['actor'],'U1');self.assertEqual(second.result(timeout=1)['actor'],'U2')
            self.assertEqual(calls,['U1','U2'])

    def test_cannot_launch_without_task_or_run_two_simulators(self):
        from closed_loop_v8.console import RunController
        class Process:
            def poll(self):return None
        calls=[]
        def spawn(command,**kwargs):calls.append(command);return Process()
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);cfg=root/'scene.json';cfg.write_text('{}');index=root/'index.json';index.write_text(json.dumps({'scene_config':str(cfg)}))
            c=RunController(root,index,root/'private.json',process_factory=spawn)
            with self.assertRaises(ValueError):c.start('  ')
            c.start('巡检道路；共享发现')
            with self.assertRaises(RuntimeError):c.start('再次巡检')
            self.assertEqual(len(calls),1);self.assertIn('--focus-activity',calls[0]);self.assertNotIn('巡检道路；共享发现',calls[0])
            mission=json.loads((c.current/'mission.json').read_text(encoding='utf-8'));self.assertEqual(mission['mission'],'巡检道路；共享发现')
            c.log_handle.close()

    def test_image_route_cannot_read_private_config_or_another_directory(self):
        from closed_loop_v8.console import image_path
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);run=root/'runs'/'platform_001';(run/'frames').mkdir(parents=True);p=run/'frames/000000.jpg';p.write_bytes(b'fixture')
            self.assertEqual(image_path(root,'platform_001','frames/000000.jpg'),p)
            for run_id,name in [('../config','private.json'),('platform_001','../../config/llm.local.json'),('platform_001','manifest.json')]:
                with self.assertRaises(ValueError):image_path(root,run_id,name)


if __name__=='__main__':unittest.main()
