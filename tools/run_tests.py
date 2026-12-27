#!/usr/bin/env python3
"""Runs the tests side by side on all cores. A test that takes longer than 30 s fails.

    python3 tools/run_tests.py                  # all, with ROS sourced
    python3 tools/run_tests.py mapping locate   # only test_mapping.py and test_locate.py

The worker processes load ROS and OpenCV once and are given the tests in small groups, the longest first (the times of
the run before are in tests/.times.json). Tests of a class in ALONE measure times: they run at the end, one by one.
"""
import ast
import io
import json
import multiprocessing
import os
import signal
import sys
import time
import unittest
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TESTS = ROOT / 'tests'
PYTHON = ROOT / '.venv/bin/python'
TIMES = TESTS / '.times.json'
LIMIT = 30                 # s for one test
TOGETHER = 4               # tests of a class in one group
ALONE = ('Speed',)
MARK = 'JETAUTO_TEST_RUN'


def groups_of(path):
    """Lists of test names (file.Class.test), TOGETHER at most, inherited tests included."""
    found, groups = {}, []
    for node in ast.parse(path.read_text()).body:
        if isinstance(node, ast.ClassDef):
            tests = [n.name for n in node.body if isinstance(n, ast.FunctionDef) and n.name.startswith('test')]
            for base in node.bases:
                tests += [t for t in found.get(getattr(base, 'id', None), []) if t not in tests]
            found[node.name] = tests
            names = [f'{path.stem}.{node.name}.{t}' for t in tests]
            groups += [names[i:i + TOGETHER] for i in range(0, len(names), TOGETHER)]
    return groups


class TooLong(BaseException):
    """Not an Exception: the code under test must not catch it."""


def too_long(*args):
    raise TooLong(f'a test took longer than {LIMIT} s')


class Timed(unittest.TextTestResult):
    def startTest(self, test):
        signal.alarm(LIMIT)
        self.begun = time.perf_counter()
        super().startTest(test)

    def stopTest(self, test):
        signal.alarm(0)
        self.times[test.id()] = time.perf_counter() - self.begun
        super().stopTest(test)


def worker_start():
    sys.path.insert(0, str(TESTS))
    os.chdir(TESTS)
    signal.signal(signal.SIGALRM, too_long)


def run(names):
    """(times, number of tests, report of what failed or '')"""
    stream, times = io.StringIO(), {}

    def result(*args):
        r = Timed(*args)
        r.times = times
        return r
    try:
        done = unittest.TextTestRunner(stream=stream, resultclass=result, warnings='ignore').run(
            unittest.defaultTestLoader.loadTestsFromNames(names))
    except BaseException as e:
        signal.alarm(0)
        return times, len(times), f'{names[len(times) - 1] if times else names[0]}: {e!r}\n'
    return times, done.testsRun, '' if done.wasSuccessful() else stream.getvalue()[-2000:]


def left_over():
    """Process ids of all that this run has started and that still runs, also if its starter has ended."""
    mark = f'\0{MARK}={os.getpid()}\0'.encode()
    found = []
    for path in Path('/proc').glob('[0-9]*/environ'):
        try:
            if mark in b'\0' + path.read_bytes() and int(path.parent.name) != os.getpid():
                found.append(int(path.parent.name))
        except OSError:
            pass                        # it has ended, or it is another user's
    return found


def in_workers(groups, number):
    if not groups:
        return []
    pool = ProcessPoolExecutor(number, mp_context=multiprocessing.get_context('spawn'), initializer=worker_start)
    results = list(pool.map(run, groups))
    # a thread that a test has left would keep a worker alive, a program it has left would keep the output open
    for pid in left_over():
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    pool.shutdown()
    return results


def main():
    if PYTHON.exists() and Path(sys.prefix) != ROOT / '.venv':
        os.execv(PYTHON, [str(PYTHON), __file__, *sys.argv[1:]])
    os.environ.update(PYTHONDONTWRITEBYTECODE='1', ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='77',   # never the robot's
                      OMP_NUM_THREADS='2', OPENBLAS_NUM_THREADS='2',                             # the cores are shared
                      **{MARK: str(os.getpid())})
    sys.dont_write_bytecode = True
    files = [TESTS / f'test_{n}.py' for n in sys.argv[1:]] or sorted(TESTS.glob('test_*.py'))
    groups = [g for path in files for g in groups_of(path)]
    before = json.loads(TIMES.read_text()) if TIMES.exists() else {}
    groups.sort(key=lambda g: -sum(before.get(name, 1.0) for name in g))
    alone = [g for g in groups if g[0].split('.')[1] in ALONE]

    start = time.monotonic()
    results = in_workers([g for g in groups if g not in alone], os.cpu_count() or 4)
    results += in_workers(alone, 1)                     # a fresh one, nothing else runs beside it

    times = {name: round(t, 1) for r in results for name, t in r[0].items()}
    TIMES.write_text(json.dumps({**before, **times}, indent=0, sort_keys=True))
    failed = [r[2] for r in results if r[2]]
    print(''.join(f'---\n{report}' for report in failed), end='')
    print('slowest: ' + ', '.join(f'{n} {t:.0f} s' for n, t in sorted(times.items(), key=lambda x: -x[1])[:4]))
    print(f'{sum(r[1] for r in results)} tests, {len(failed)} groups failed, {time.monotonic() - start:.0f} s')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
