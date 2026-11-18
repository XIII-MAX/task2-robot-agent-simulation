import json,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np

class TestGroundDriveAudit(unittest.TestCase):
 def test_acceptance_rejects_missing_or_unbounded_native_drive_limits(self):
  from tools_v8.verify_cooperation_run import verify_ground_actuators
  manifest={'scene':{'long_road_navigation':True,'ground_motor_torque_limit_nm':40.,'starts':{'G1':[0,0,0],'U1':[0,0,20]}}}
  for audit in [{},{'ground_drive_limits':{'G1':{'runtime_maximum_efforts_nm':[float('inf'),40.]}}},{'ground_drive_limits':{'G1':{'runtime_maximum_efforts_nm':[400.,400.]}}}]:
   with self.assertRaises(ValueError):verify_ground_actuators(audit,manifest)
  verify_ground_actuators({'ground_drive_limits':{'G1':{'runtime_maximum_efforts_nm':[40.,40.]}}},manifest)
 def test_runtime_physics_must_enforce_the_declared_finite_motor_limit(self):
  from closed_loop_v8.isaac_adapter import IsaacAdapter
  class View:
   efforts=np.array([[40.,40.]])
   def get_max_efforts(self,**kwargs):return self.efforts
  view=View();adapter=IsaacAdapter.__new__(IsaacAdapter);adapter.scenario={'long_road_navigation':True,'ground_motor_torque_limit_nm':40.}
  adapter.robots={'G1':SimpleNamespace(_articulation_view=view)};adapter.kinds={'G1':'ground'};adapter.wheels={'G1':[0,1]};adapter.import_audit={}
  with tempfile.TemporaryDirectory() as folder:
   adapter.output_dir=Path(folder);adapter._audit_ground_actuators()
   report=json.loads((Path(folder)/'import_audit.json').read_text());self.assertEqual(report['ground_drive_limits']['G1']['runtime_maximum_efforts_nm'],[40.,40.])
   for values in [[[float('inf'),40.]],[[400.,400.]]]:
    view.efforts=np.array(values)
    with self.assertRaises(RuntimeError):adapter._audit_ground_actuators()
