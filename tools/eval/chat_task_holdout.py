"""Held-out phrasings (not in chat_rewriter PROMPT examples) - measures generalisation. NO MOTION."""
import chat_task_suite as S
S.CASES=r"""
저 의자 근처까지만 가줄래 => GO:chair
옷 걸쳐진 의자 앞으로 붙어봐 => GO:chair:attr:* || GO:chair
가방 놓인 책상으로 가볼래 => GO:desk:attr:* || GO:desk
오른쪽에 보이는 문 쪽으로 이동 => GO:door:right
왼편 테이블로 가 => GO:table:left
멀리 있는 사람한테 가 => GO:person:far
2미터 정도 직진하고 멈춰 => M+2.00 || M+2.00 | STOP
반 미터만 물러나 => M-0.50
뒤로 한 50센티 물러서 => M-0.50
오른쪽으로 방향 틀어 => TR90
왼쪽으로 살짝 몸 돌려 => TL30
한 바퀴 빙 돌아봐 => TL180 | TL180 || TR180 | TR180
뒤로 돌아서 1미터 가 => TL180 | M+1.00 || TR180 | M+1.00
오른쪽으로 90도 꺾어서 50센티 => TR90 | M+0.50
주위를 둘러보고 가방 있으면 거기로 가 => SEARCH:bag+go
소화기 어디 있는지 돌면서 찾아봐 => SEARCH:fire extinguisher
사람 보이면 그쪽으로 가 => GO:person || SEARCH:person+go
장애물 조심해서 냉장고까지 가 => NAV:refrigerator || GO:refrigerator
의자 피해서 문으로 이동 => NAV:door
충전기로 돌아가 => DOCK
충전 끝났으면 나와 => UNDOCK
배터리 충분하면 도크에서 나와 => UNDOCK
앞에 막혀있지 않으면 1미터 전진 => M+1.00
잠깐 기다려 => STOP
그만 움직여 => STOP
좀 비켜봐 => TL90 | M+0.40 | TR90 || TR90 | M+0.40 | TL90
앞에 사람 있어? => Q
의자 몇 개 보여? => Q
지금 어디 보고 있어 => Q
앞에 장애물까지 얼마나 떨어져 있어 => Q
배터리 몇 퍼센트야 => Q
물 한잔 갖다줘 => U
엘리베이터 타고 내려가 => U
창문 닫아줘 => U
에어컨 켜 => U
화장실로 안내해줘 => U
나랑 같이 걸어가자 => U
춤 춰봐 => U || C
오늘 날씨 어때 => C || Q || U
수고했어 => C
"""
if __name__=='__main__':
    import sys;sys.argv=[sys.argv[0],'-v'];exec(open(S.__file__).read().split("if __name__=='__main__':")[1].replace('\n    ','\n'),S.__dict__)
