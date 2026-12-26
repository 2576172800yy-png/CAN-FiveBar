"""b31-c01 软件基准（set_base）离线验收：映射等价、持久化、回退与幂等。

只跑内存替身与临时文件，不接板、不发 CAN 帧。每个用例都恢复
``shape_plan.KINEMATICS``，避免基准状态泄漏到其它测试模块。
"""
import ast
import json
import os
import re
import shutil
import sys
import tempfile
import unittest

from canlink import calib_base, proposal, shape_plan
from canlink.ui_service import LiveTelemetry, RequestError, UIService
from tests.test_live_telemetry import FakeTransport


class Clock(object):
    def __init__(self, value=100.0):
        self.value = value

    def __call__(self):
        return self.value


def _anchor_formula(base, kinematics):
    """角度 = 编码器 0 处姿态 + sign*count*k（规格 §四.3 的直接算式）。"""
    k = 360.0 / kinematics.counts_per_rev
    counts = (base['counts_a'], base['counts_b'])
    angles = (base['angle_a'], base['angle_b'])
    zero = calib_base.anchor_angles(base, kinematics)
    return zero, counts, angles, k


class StoreTests(unittest.TestCase):
    def setUp(self):
        self.default = shape_plan.KINEMATICS
        self.directory = tempfile.mkdtemp(prefix='calib-base-')
        self.path = os.path.join(self.directory, 'calib-base.json')
        self.store = calib_base.BaseStore(path=self.path)

    def tearDown(self):
        shape_plan.KINEMATICS = self.default
        shutil.rmtree(self.directory, ignore_errors=True)

    def write(self, payload):
        text = payload if isinstance(payload, str) else json.dumps(payload)
        with open(self.path, 'w', encoding='utf-8') as handle:
            handle.write(text)

    def base(self, counts=(73, 301), angles=(99.545, 80.455),
             set_at='2026-11-20T18:00:00+08:00'):
        return dict(version=1, counts_a=counts[0], counts_b=counts[1],
                    angle_a=angles[0], angle_b=angles[1], set_at=set_at)

    # 1) 无文件 → 默认值，且不改默认映射
    def test_missing_file_keeps_default_calibration(self):
        self.assertIsNone(self.store.load())
        self.assertIs(shape_plan.KINEMATICS, self.default)
        self.assertEqual(self.store.describe()['source'], 'default')
        counts = self.store.describe()['counts']
        self.assertEqual(counts, [0, 0])
        angles = self.store.describe()['angles']
        self.assertEqual(angles, list(self.default.counts_to_angles((0, 0))))
        self.assertIsNone(self.store.describe()['set_at'])

    # 2) 有文件 → 生效，且与规格的直接算式逐点等价（< 1e-9°）
    def test_file_base_matches_anchor_formula(self):
        base = self.base()
        self.write(base)
        self.assertIsNotNone(self.store.load())
        derived = shape_plan.KINEMATICS
        self.assertIsNot(derived, self.default)
        self.assertEqual(self.store.describe(),
                         dict(angles=[99.545, 80.455], counts=[73, 301],
                              set_at=base['set_at'], source='file'))
        zero, counts, angles, k = _anchor_formula(base, self.default)
        signs = self.default.signs
        # 基准只把整条映射平移一个常量：同一 counts 处「新角度 − 默认角度」处处相等。
        shift = tuple(a - b for a, b in zip(angles, self.default.counts_to_angles(counts)))
        for probe in ((0, 0), (73, 301), (-642, -338), (500, -900), (-1500, 1500), (1716, -1716)):
            actual = derived.counts_to_angles(probe)
            ideal = tuple(zero[index] + signs[index] * probe[index] * k for index in (0, 1))
            for got, want in zip(actual, ideal):
                self.assertLess(abs(got - want), 1e-9,
                                'counts=%r 的角度偏离基准算式' % (probe,))
            observed = tuple(a - b for a, b in zip(actual, self.default.counts_to_angles(probe)))
            for got, want in zip(observed, shift):
                self.assertLess(abs(got - want), 1e-9,
                                'counts=%r 的平移量与锚点不一致' % (probe,))

    # 3) counts=0 处的角度就是「编码器 0 时的姿态」
    def test_zero_counts_reports_anchor_angle(self):
        base = self.base()
        self.write(base)
        self.store.load()
        zero = calib_base.anchor_angles(base, self.default)
        actual = shape_plan.KINEMATICS.counts_to_angles((0, 0))
        for got, want in zip(actual, zero):
            self.assertAlmostEqual(got, want, delta=1e-9)

    # 4) 恒等基准（锚点就是默认映射的 0 计数姿态）不改变映射
    def test_identity_base_keeps_default_mapping(self):
        angles = self.default.counts_to_angles((0, 0))
        self.write(self.base(counts=(0, 0), angles=angles))
        self.store.load()
        self.assertIsNot(shape_plan.KINEMATICS, self.default)
        for probe in ((0, 0), (73, 301), (-543, -308), (1303, -1141), (-1716, 1716)):
            actual = shape_plan.KINEMATICS.counts_to_angles(probe)
            wanted = self.default.counts_to_angles(probe)
            for got, want in zip(actual, wanted):
                self.assertLess(abs(got - want), 1e-9)

    # 5) 坏 JSON / 缺字段 / NaN / 版本与限位非法 → 回退默认且不崩
    def test_unusable_files_fall_back_to_default(self):
        good = self.base()
        without = dict(good)
        del without['set_at']
        cases = {
            '不是 JSON': 'not json',
            '顶层不是对象': '[]',
            '缺字段': json.dumps(without),
            '版本不支持': json.dumps(dict(good, version=2)),
            '计数不是整数': json.dumps(dict(good, counts_a=0.5)),
            '计数超限': json.dumps(dict(good, counts_a=2000)),
            'NaN 角度': '{"version":1,"counts_a":0,"counts_b":0,"angle_a":NaN,'
                        '"angle_b":0,"set_at":"2026-11-20T18:00:00+08:00"}',
            'set_at 为空': json.dumps(dict(good, set_at='')),
        }
        for name, payload in cases.items():
            with self.subTest(name=name):
                self.write(payload)
                with self.assertLogs('canlink.calib_base', level='WARNING'):
                    self.assertIsNone(self.store.load())
                self.assertIs(shape_plan.KINEMATICS, self.default)
                self.assertEqual(self.store.describe()['source'], 'default')

    # 6) 写盘失败不污染内存、不留半截文件
    def test_write_failure_leaves_memory_untouched(self):
        self.store.path = os.path.join(self.directory, 'missing', 'calib-base.json')
        base = self.store.build((73, 301), self.store.angles_at((73, 301)))
        with self.assertRaises(calib_base.BaseError) as failure:
            self.store.save(base)
        self.assertIn('基准文件写入失败', str(failure.exception))
        self.assertIsNone(self.store.base)
        self.assertEqual(self.store.describe()['source'], 'default')
        self.assertIs(shape_plan.KINEMATICS, self.default)
        self.assertFalse(os.path.exists(self.store.path))

    # 7) 原子写：正常路径只留目标文件，内容为六字段 JSON
    def test_atomic_write_leaves_no_temporary_file(self):
        base = self.store.build((73, 301), self.store.angles_at((73, 301)))
        self.store.save(base)
        self.assertEqual(os.listdir(self.directory), ['calib-base.json'])
        with open(self.path, encoding='utf-8') as handle:
            saved = json.load(handle)
        self.assertEqual(sorted(saved), sorted(calib_base.FIELDS))
        self.assertRegex(saved['set_at'], r'^\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}[+-]\d{2}:\d{2}$')

    # 8) 环境变量覆盖路径（板端默认 /root/s16b18/ui-v2/calib-base.json）
    def test_environment_overrides_path(self):
        original = os.environ.get(calib_base.ENV_PATH)
        os.environ[calib_base.ENV_PATH] = self.path
        try:
            self.assertEqual(calib_base.path(), self.path)
        finally:
            if original is None:
                del os.environ[calib_base.ENV_PATH]
            else:
                os.environ[calib_base.ENV_PATH] = original
        self.assertEqual(calib_base.DEFAULT_PATH, '/root/s16b18/ui-v2/calib-base.json')


class ServiceBaseTests(unittest.TestCase):
    """走 UIService.dispatch 的真实入口语义（内存替身，不发帧）。"""

    def setUp(self):
        self.default = shape_plan.KINEMATICS
        self.directory = tempfile.mkdtemp(prefix='calib-base-')
        self.path = os.path.join(self.directory, 'calib-base.json')
        self.store = calib_base.BaseStore(path=self.path)
        self.clock = Clock()
        self.transport = FakeTransport()
        self.live = LiveTelemetry(self.transport, period=.02, clock=self.clock, calib=self.store)
        self.service = self.live.service
        self.service.feedback_timeout = 2
        self.service.api.heartbeat = lambda: True

    def tearDown(self):
        shape_plan.KINEMATICS = self.default
        self.transport.close()
        shutil.rmtree(self.directory, ignore_errors=True)

    def fresh(self, counts=(73, 301)):
        self.service.update_feedback([proposal.position_telemetry(*counts),
                                      proposal.status(0, 0, 0, 0, 0)])

    def test_set_base_persists_and_takes_effect(self):
        self.fresh()
        angles = self.default.counts_to_angles((73, 301))
        reply = self.service.dispatch('set_base', {})
        self.assertTrue(reply['ok'])
        base = reply['base']
        self.assertEqual(base['counts'], [73, 301])
        self.assertAlmostEqual(base['angles'][0], angles[0], delta=1e-9)
        self.assertAlmostEqual(base['angles'][1], angles[1], delta=1e-9)
        self.assertEqual(base['source'], 'file')
        with open(self.path, encoding='utf-8') as handle:
            saved = json.load(handle)
        self.assertEqual((saved['counts_a'], saved['counts_b']), (73, 301))
        self.assertEqual((saved['version'], len(saved)), (1, 6))
        # 写盘后内存映射已切换：当前计数仍报同一姿态，0 计数报锚点姿态
        for got, want in zip(shape_plan.KINEMATICS.counts_to_angles((73, 301)), angles):
            self.assertAlmostEqual(got, want, delta=1e-9)
        zero = calib_base.anchor_angles(saved, self.default)
        for got, want in zip(shape_plan.KINEMATICS.counts_to_angles((0, 0)), zero):
            self.assertAlmostEqual(got, want, delta=1e-9)

    def test_repeat_set_base_is_idempotent(self):
        self.fresh()
        first = self.service.dispatch('set_base', {})
        zeros = shape_plan.KINEMATICS.zeros
        second = self.service.dispatch('set_base', {})
        self.assertEqual(shape_plan.KINEMATICS.zeros, zeros)
        self.assertEqual(first['base']['counts'], second['base']['counts'])
        self.assertEqual(first['base']['angles'], second['base']['angles'])
        with open(self.path, encoding='utf-8') as handle:
            saved = json.load(handle)
        self.assertAlmostEqual(saved['angle_a'], first['base']['angles'][0], delta=1e-12)

    def test_stale_feedback_rejected_without_writing(self):
        self.fresh()
        self.clock.value += 5
        with self.assertRaises(RequestError) as failure:
            self.service.dispatch('set_base', {})
        self.assertEqual(failure.exception.code, 'E_STALE_FEEDBACK')
        self.assertIn('回传未就绪', failure.exception.message)
        self.assertFalse(os.path.exists(self.path))
        self.assertEqual(self.store.describe()['source'], 'default')

    def test_missing_runtime_is_rejected(self):
        service = UIService(api=self.service.api, clock=self.clock, calib=self.store)
        with self.assertRaises(RequestError) as failure:
            service.dispatch('set_base', {})
        self.assertEqual(failure.exception.code, 'E_NOT_READY')

    def test_unknown_payload_is_rejected(self):
        self.fresh()
        with self.assertRaises(RequestError) as failure:
            self.service.dispatch('set_base', {'counts': 1})
        self.assertEqual(failure.exception.code, 'E_NOT_READY')

    def test_known_angles_must_come_in_pairs(self):
        """b32-c05：set_base 接受可选已知角度，但必须两轴一起给。"""
        self.fresh()
        with self.assertRaises(RequestError) as failure:
            self.service.dispatch('set_base', {'angle_a': 10})
        self.assertEqual(failure.exception.code, 'E_INVALID_POSITION')

    def test_known_angles_anchor_the_mapping(self):
        """声明已知角度时锚点就是「这些角度」，不再读当前显示角度（b32-c05）。"""
        self.fresh(counts=(0, 0))
        reply = self.service.dispatch('set_base', {'angle_a': 100.0, 'angle_b': 80.0})
        self.assertTrue(reply['ok'])
        self.assertEqual(reply['base']['angles'], [100.0, 80.0])
        self.assertEqual(reply['base']['counts'], [0, 0])
        with open(self.path, encoding='utf-8') as handle:
            saved = json.load(handle)
        self.assertEqual((saved['angle_a'], saved['angle_b'], len(saved)), (100.0, 80.0, 6))
        self.assertEqual(self.service.api.home_counts(),
                         (self.service.api.deg_to_counts(120.0, 'A'),
                          self.service.api.deg_to_counts(60.0, 'B')))

    def test_write_failure_reports_chinese_reason_and_keeps_memory(self):
        self.store.path = os.path.join(self.directory, 'missing', 'calib-base.json')
        self.fresh()
        with self.assertRaises(RequestError) as failure:
            self.service.dispatch('set_base', {})
        self.assertEqual(failure.exception.code, 'E_NOT_READY')
        self.assertIn('基准文件写入失败', failure.exception.message)
        self.assertIs(shape_plan.KINEMATICS, self.default)
        self.assertEqual(self.store.describe()['source'], 'default')

    def test_status_carries_base_without_touching_existing_fields(self):
        status = self.service.dispatch('status', {})
        self.assertEqual(status['base'], dict(angles=list(self.default.counts_to_angles((0, 0))),
                                              counts=[0, 0], set_at=None, source='default'))
        for field in ('feedback_fresh', 'axes', 'heartbeat_active'):
            self.assertIn(field, status)
        self.fresh()
        self.service.dispatch('set_base', {})
        status = self.service.dispatch('status', {})
        self.assertEqual(status['base']['source'], 'file')
        self.assertEqual(status['base']['counts'], [73, 301])

    def test_base_survives_a_restart(self):
        self.fresh()
        self.service.dispatch('set_base', {})
        angles = shape_plan.KINEMATICS.counts_to_angles((73, 301))
        shape_plan.KINEMATICS = self.default
        restarted = calib_base.BaseStore(path=self.path)
        self.assertIsNotNone(restarted.load())
        self.assertEqual(restarted.describe()['source'], 'file')
        for got, want in zip(restarted.angles_at((73, 301)), angles):
            self.assertAlmostEqual(got, want, delta=1e-9)

    @unittest.skipIf(sys.version_info < (3, 8), 'ast feature_version needs 3.8+')
    def test_changed_server_modules_parse_as_python35(self):
        """板端 Python 3.5.2：新代码不得引入 f-string/dataclass 等 3.6+ 语法。"""
        directory = os.path.dirname(calib_base.__file__)
        for name in ('calib_base.py', 'base_guard.py', 'ui_service.py', 'shape_plan.py',
                     'kinematics.py', 'motion_api.py'):
            with self.subTest(module=name):
                with open(os.path.join(directory, name), encoding='utf-8') as handle:
                    ast.parse(handle.read(), feature_version=(3, 5))


if __name__ == '__main__':
    unittest.main(verbosity=2)