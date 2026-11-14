import json
import unittest
import numpy as np
from closed_loop_v8.geometry import camera_quaternion,quaternion_matrix


class TestPresentation(unittest.TestCase):
    def test_oblique_activity_camera_fits_real_entities_in_perspective(self):
        from closed_loop_v8.presentation import activity_camera
        cfg={'starts':{'G1':[-8,2,.3],'G2':[7,9,.2],'U1':[1,4,3.5]},
             'sectors':{'G1':[-5,7],'G2':[5,13],'U1':[2,10,3.5]},
             'activity_camera_direction':[0,.8,.6]}
        eye,target=activity_camera(cfg,padding=2)
        r=quaternion_matrix(camera_quaternion(eye,target))
        for p in list(cfg['starts'].values())+list(cfg['sectors'].values()):
            q=r.T@(np.array(p if len(p)==3 else p+[.3])-eye)
            self.assertLess(q[2],0)
            self.assertLess(abs(q[0]/q[2]),20.955/36)
            self.assertLess(abs(q[1]/q[2]),20.955/36/(16/9))
        self.assertGreater(eye[1],target[1]);self.assertGreater(eye[2],target[2])

    def test_activity_camera_covers_robots_and_waypoints(self):
        from closed_loop_v8.presentation import activity_camera
        cfg={'starts':{'G1':[180,-90,-1],'G2':[230,-70,0],'U1':[180,-90,3]},
             'sectors':{'G1':[186,-88],'G2':[236,-76],'U1':[186,-88,4]},'object_position':[186,-88,-1]}
        eye,target=activity_camera(cfg);r=quaternion_matrix(camera_quaternion(eye,target));f=18/20.955
        points=list(cfg['starts'].values())+[p if len(p)==3 else p+[0] for p in cfg['sectors'].values()]
        for p in points:
            q=r.T@(np.array(p)-eye);u=.5+q[0]/-q[2]*f;v=.5-q[1]/-q[2]*f*16/9
            self.assertTrue(.03<u<.97);self.assertTrue(.03<v<.97)
        self.assertLess(eye[2]-target[2],120)

    def test_tasks_include_original_mission_and_agent_own_waypoint(self):
        from closed_loop_v8.presentation import build_tasks
        cfg={'starts':{'G1':[0,0,0],'U1':[0,0,3]},'sectors':{'G1':[2,0],'U1':[2,0,3]}}
        tasks=build_tasks(cfg,'优先巡查并共享待复核目标')
        self.assertEqual(tasks['G1']['mission'],'优先巡查并共享待复核目标')
        self.assertEqual(tasks['U1']['waypoint'],[2,0,3]);self.assertNotEqual(tasks['G1']['instruction'],tasks['U1']['instruction'])

    def test_timeline_never_shows_future_decision_and_communication_does_not_finish_motion(self):
        from closed_loop_v8.presentation import ControlTimeline
        events=[{'event':'task_received','agent_id':'G1','sim_time':0,'task':{'instruction':'巡查'}},
                {'event':'agent_decision_received','agent_id':'G1','sim_time':3,'explanation':'前往巡检点','model_receipt':{'response_id':'r'}},
                {'event':'skill_requested','agent_id':'G1','sim_time':3,'skill':'navigate','args':{'target':[2,0]},'result':{'action_id':'a','status':'running'}},
                {'event':'skill_requested','agent_id':'G1','sim_time':3,'skill':'communicate','args':{'message':'开始巡查'},'result':{'status':'succeeded'}},
                {'event':'action_result','agent_id':'G1','sim_time':8,'action_id':'a','skill':'navigate','status':'succeeded'}]
        timeline=ControlTimeline(['G1'],events)
        self.assertFalse(timeline.at(2)['G1'].get('decision'))
        state=timeline.at(4)['G1'];self.assertEqual(state['action']['status'],'running');self.assertEqual(state['decision']['explanation'],'前往巡检点')
        self.assertEqual(timeline.at(9)['G1']['action']['status'],'succeeded')
        self.assertFalse(timeline.at(1)['G1'].get('decision'))

    def test_actual_task_is_sent_to_model(self):
        from closed_loop_v8.agent import RobotAgent
        class Model:
            last_receipt={'response_id':'fixture'}
            def turn(self,messages,tools,tick=None):
                self.messages=messages;return {'role':'assistant','content':'开始巡查','tool_calls':[]}
        m=Model();agent=RobotAgent('G1',m,'live');task={'instruction':'检查北侧道路'}
        agent.decide({'self':{'id':'G1','kind':'ground','position':[0,0,0]},'task':task})
        self.assertEqual(json.loads(m.messages[-2]['content'])['task'],task)


if __name__=='__main__':unittest.main()
