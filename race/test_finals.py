import contextlib
import csv
import io
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from finals import analyze, approach_windows


class FinalsTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.src = Path(tmp.name)
        self.out = self.src/'result'

    def run_report(self):
        with contextlib.redirect_stdout(io.StringIO()):
            analyze(self.src,self.out)
        return (self.out/'report.md').read_text()

    def test_interrupted(self):
        (self.src/'round.bin').write_bytes(
            b'AKA10v1,2\n20,1,start,chase,0,0,0,0,,0.00000,0\n'
            b'300,2,confirm,turn,0,0,0,0,-2,0.31200,28800\npartial')
        (self.src/'round.prev.bin').write_bytes(b'AKA10v1,1\n1,1,start,chase,0,0,0,0,,0.00000,0\n')
        (self.src/'race.log').write_text('[journal] id=1\n[race] exit=0')
        report = self.run_report()
        self.assertIn('末张缩略图不完整',report)
        self.assertFalse((self.out/'current/race.log').exists())
        self.assertTrue((self.out/'previous/race.log').exists())
        self.assertIn('unknown',report)

    def test_legacy(self):
        (self.src/'control.csv').write_text(
            'elapsed_us,field_action\n100,confirm\n120,held\n140,held\n')
        self.assertIn('验抓通过 未知',self.run_report())

    def test_braking_windows_include_cancel(self):
        actions = 'drive brake brake drive brake retreat stage cancel brake align stage confirm'
        rows = [dict(field_action=a,elapsed_us=str(i*100000),sequence=i)
                for i,a in enumerate(actions.split())]
        self.assertEqual(list(approach_windows(rows)),[(11,1.0,0.7)])

    def test_single_interrupted_without_exit(self):
        (self.src/'race.json').write_text('{"mode":"performance-1ball","stop_after_deposits":1}')
        (self.src/'round.bin').write_bytes(b'AKA10v1,3\n1,1,start,chase,0,0,0,0,,0.00000,0\n')
        report = self.run_report()
        self.assertIn('程序完成投放 0 / 1，',report)
        self.assertIn('未确认单球正常收尾',report)

    def test_single_timeout(self):
        (self.src/'race.log').write_text('[race] 1  start_uptime=0.8\n[race] exit=124')
        report = self.run_report()
        self.assertIn('触发整轮超时',report)
        self.assertNotIn('正常退出',report)

    def test_finals(self):
        (self.src/'race.log').write_text('[race] 10 start_uptime=0.8\n[hunt-summary] deposits=1\n[race] exit=0')
        report = self.run_report()
        self.assertIn('程序完成投放 1 / 10',report)
        self.assertNotIn('单球',report)

    def test_odd_field_keeps_later_events(self):
        rows = [('start', '0.00000'), ('confirm', 'NaN'), ('held', '0.31000'),
                ('deposit', '1.0')]
        with (self.src/'round.bin').open('wb') as f:
            f.write(b'AKA10v1,4\n')
            for i, (kind, area) in enumerate(rows):
                f.write(f'{100*i},{i},{kind},test,0,0,0,0,,{area},0\n'.encode())
        self.run_report()
        with (self.out/'current/events.csv').open(encoding='utf-8-sig') as f:
            events = list(csv.DictReader(f))
        self.assertEqual([e['event'] for e in events], [kind for kind, _ in rows])

    def test_retry(self):
        events = 'start align stage confirm miss confirm held drop creep confirm held after deposit'.split()
        with (self.src/'round.bin').open('wb') as f:
            f.write(b'AKA10v1,3\n')
            for i,k in enumerate(events):
                photo = bytes([128])*28800 if k == 'after' else b''
                f.write(f'{100*i},{i},{k},test,{int(i==12)},{int(i>=4)},{int(i>=7)},0,-2,0.31000,{len(photo)}\n'.encode())
                f.write(photo)
        (self.src/'race.log').write_text('[race] 1  start_uptime=0.8\n[journal] id=3\n'
                                          '[hunt-summary] reason=deposit_limit deposits=1\n[race] exit=0')
        report = self.run_report()
        self.assertIn('首次抓取验抓未通过，后续重试 2 次',report)
        self.assertIn('按投放上限正常退出',report)
        self.assertIn('程序完成投放 1 / 1，',report)
        with (self.out/'current/attempts.csv').open(encoding='utf-8-sig') as f:
            rows = list(csv.DictReader(f))
        self.assertEqual([r['result'] for r in rows],['miss','drop','deposit'])
        self.assertEqual(rows[0]['trim_ms'],'200')
        self.assertEqual(rows[2]['cycle_ms'],'1200')
        self.assertEqual(rows[2]['transport_ms'],'200')
        self.assertTrue(next((self.out/'current').glob('*.png')).read_bytes().startswith(b'\x89PNG'))


if __name__ == '__main__':
    unittest.main()
