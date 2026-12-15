import sys,unittest,math
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'nano_app'))
from command_pipeline import Pipeline,semantic_guard,_validate,fallback_plan
class SafetyTests(unittest.TestCase):
 @unittest.skip('2026-11-10 차단 해제로 사양 변경: 부정문은 정지, 조건문·시간이 다른 복합 명령은 실행한다. 현행 사양은 tools/eval/chat_task_suite.py에서 검증')
 def test_negation_and_conditions_do_not_move(self):
  for text in ['앞으로 가지 마','뒤로 가지말고 멈춰','사람이 없으면 앞으로 가','do not move forward']:
   p=Pipeline()
   with patch.object(p,'_request') as request:
    result=p.handle(text)
   self.assertFalse(result['executed']);request.assert_not_called()
 @unittest.skip('2026-11-10 차단 해제로 사양 변경: 부정문은 정지, 조건문·시간이 다른 복합 명령은 실행한다. 현행 사양은 tools/eval/chat_task_suite.py에서 검증')
 def test_different_durations_are_not_flattened(self):
  self.assertIsNotNone(semantic_guard('앞으로 1초 그리고 뒤로 2초'))
 def test_unknown_step_cannot_be_silently_dropped(self):
  with self.assertRaises(ValueError):_validate({'steps':[{'action':'unknown'},{'action':'forward'}]})
 def test_nonfinite_and_boolean_numbers_rejected(self):
  for value in [float('nan'),float('inf'),True,-1]:
   with self.assertRaises(ValueError):_validate({'steps':[{'action':'forward','duration':value}]})
 def test_stop_during_model_inference_cancels_waiting_command(self):
  p=Pipeline()
  def plan(text):
   p.cancel_generation=1
   return [{'action':'back','duration':.5,'speed':'slow'}],'test'
  with patch.object(p,'plan',side_effect=plan),patch.object(p,'_request',return_value={'ok':True}) as request:
   result=p.handle('뒤로 0.5초')
  self.assertFalse(result['executed'])
  request.assert_called_once_with({'action':'status'},False)
 def test_stop_synonyms_bypass_model(self):
  for word in ['그만','취소','멈춰주세요','비상 정지','cancel']:
   p=Pipeline()
   with patch.object(p,'plan') as plan,patch.object(p,'_request',return_value={'ok':True,'status':'done'}) as request:
    result=p.handle(word)
   self.assertTrue(result['executed']);plan.assert_not_called();request.assert_called_once_with({'action':'stop'},False)
 def test_explicit_direction_stays_correct(self):
  self.assertEqual(fallback_plan('뒤로 0.5초 천천히 가'),[{'action':'back','duration':.5,'speed':'slow'}])
if __name__=='__main__':unittest.main()
