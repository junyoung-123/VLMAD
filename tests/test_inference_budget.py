import unittest,tempfile,json,os,time,sys
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'nano_app'))
from inference_budget import lease_active
from vision_qa import question_prompt
class BudgetTests(unittest.TestCase):
 def test_only_live_bounded_lease_suppresses_worker_recovery(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/'lease.json';now=time.time()
   p.write_text(json.dumps({'pid':os.getpid(),'expires_at':now+60}));self.assertTrue(lease_active(p,now))
   for pid,expiry in [(os.getpid(),now-1),(os.getpid(),now+10000),(-1,now+60),(99999999,now+60)]:
    p.write_text(json.dumps({'pid':pid,'expires_at':expiry}));self.assertFalse(lease_active(p,now))
 def test_qwen_preserves_original_korean_question(self):
  with patch.dict(os.environ,{'NANO_VLM_MODEL_NAME':'Qwen3-VL-2B'}):
   self.assertIn('의자 오른쪽에는 뭐가 있어?',question_prompt('의자 오른쪽에는 뭐가 있어?'))
if __name__=='__main__':unittest.main()
