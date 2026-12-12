"""Full-GC policy: always on in both VIO entry points (safety owner, 2026-11-25)."""
from pathlib import Path
import ast
import gc
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import runtime_gc

INTEGRATION = Path(__file__).resolve().parents[1]


class RuntimeGcTests(unittest.TestCase):
    def test_defer_full_gc_keeps_young_generations(self):
        before = gc.get_threshold()
        try:
            runtime_gc.defer_full_gc()
            if sys.version_info >= (3, 14):
                # CPython 3.14 incremental GC: two generations, the third threshold is ignored
                # (reads 0) and the old generation is scanned in increments, never in one full pass.
                # freeze() below is what still keeps startup objects out of every collection.
                self.assertEqual(gc.get_threshold()[:2], before[:2])
            else:
                self.assertEqual(gc.get_threshold(), (*before[:2], runtime_gc.FULL_GC_THRESHOLD))
            self.assertTrue(gc.isenabled())
            self.assertGreater(gc.get_freeze_count(), 0)
        finally:
            gc.unfreeze()
            gc.set_threshold(*before)

    def test_gc_pauses_are_marked(self):
        marks = []
        callback = runtime_gc.watch_gc_pauses(lambda name, **kw: marks.append((name, kw)), minimum_s=0.)
        try:
            gc.collect()
        finally:
            gc.callbacks.remove(callback)
        self.assertEqual(marks[-1][0], 'gc_pause')
        self.assertEqual(marks[-1][1]['generation'], 2)

    def test_both_entry_points_always_defer(self):
        for name in ('run_vio_stream.py', 'run_pi5_vio.py'):
            source = (INTEGRATION/name).read_text()
            main = next(n for n in ast.walk(ast.parse(source)) if isinstance(n, ast.FunctionDef) and n.name == 'main')
            calls = [n for n in ast.walk(main) if isinstance(n, ast.Call)
                     and getattr(n.func, 'id', None) == 'defer_full_gc']
            self.assertEqual(len(calls), 1, name)
            self.assertNotIn('defer-full-gc', source, name)   # not an opt-in flag


if __name__ == '__main__':
    unittest.main()
