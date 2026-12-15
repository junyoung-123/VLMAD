import unittest,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'nano_app'))
from local_vlm_planner import intent_to_steps
from command_pipeline import semantic_guard
class ProtocolTests(unittest.TestCase):
 def test_only_closed_motion_output(self):
  self.assertEqual(intent_to_steps({'action':'back','duration_s':.5}),[{'action':'back','duration':.5,'speed':'slow'}])
  self.assertEqual(intent_to_steps({'action':'turn','direction':'right','angle_deg':45})[0]['angle_deg'],45)
 def test_bad_model_output_never_becomes_motion(self):
  for x in [{'action':'cmd_vel','linear':1},{'action':'navigate','target':'chair'},{'action':'forward','duration_s':True},{'action':'forward','duration_s':20},{'action':'turn','direction':'left','angle_deg':float('nan')}]:
   with self.assertRaises(ValueError):intent_to_steps(x)
 @unittest.skip('2026-11-10 차단 해제로 사양 변경: 부정문은 정지, 조건문·시간이 다른 복합 명령은 실행한다. 현행 사양은 tools/eval/chat_task_suite.py에서 검증')
 def test_visual_condition_is_not_lost(self):
  self.assertIsNotNone(semantic_guard('박스 피해 앞으로 1초 가'))
if __name__=='__main__':unittest.main()
