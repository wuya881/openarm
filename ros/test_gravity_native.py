"""Compile the portable native model and verify actual URDF and analytic cases."""
import json
import math
from pathlib import Path
import random
import shutil
import subprocess
import tempfile
import unittest

from gravity_model import GravityModel
from test_gravity_model import pendulum

ROOT = Path(__file__).resolve().parent


class NativeGravityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.compiler = shutil.which('g++') or ('E:/mingw64/bin/g++.exe' if Path('E:/mingw64/bin/g++.exe').exists() else None)
        if not cls.compiler:
            raise unittest.SkipTest('portable native tests require g++')
        cls.temp = tempfile.TemporaryDirectory()
        cls.exe = str(Path(cls.temp.name)/'gravity.exe')
        source = Path(cls.temp.name)/'test.cpp'
        source.write_text(r'''
#include "model.hpp"
#include <iostream>
#include <iomanip>
#include <limits>
#include <cstdlib>
#include <new>
static bool forbid_allocation = false;
void* operator new(std::size_t n) {
  if (forbid_allocation) std::abort();
  if (void* p = std::malloc(n)) return p;
  throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
int main() {
  try {
    std::size_t nb, nq, ne, samples; int constructor_mode;
    std::cin >> nb >> nq >> ne >> samples >> constructor_mode;
    std::vector<openarm_gravity::Body> bodies(nb);
    for (auto& b : bodies) {
      std::cin >> b.parent >> b.coordinate >> b.kind >> b.multiplier >> b.offset >> b.mass;
      for (auto& v : b.origin) std::cin >> v;
      for (auto& v : b.rotation) std::cin >> v;
      for (auto& v : b.axis) std::cin >> v;
      for (auto& v : b.com) std::cin >> v;
    }
    std::vector<int> indices(ne); for (auto& i : indices) std::cin >> i;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    if (constructor_mode == 1) bodies.at(0).mass = nan;
    if (constructor_mode == 2) bodies.at(0).offset = inf;
    if (constructor_mode == 3) bodies.at(0).multiplier = nan;
    if (constructor_mode == 4) bodies.at(0).origin[2] = inf;
    if (constructor_mode == 5) bodies.at(0).rotation[0] = nan;
    if (constructor_mode == 6) bodies.at(0).axis[0] = nan;
    if (constructor_mode == 7) bodies.at(0).com[0] = inf;
    openarm_gravity::Model model(bodies, nq, indices);
    std::vector<double> q(nq), output(ne);
    std::cout << std::setprecision(17);
    for (std::size_t s=0; s<samples; ++s) {
      for (auto& v : q) std::cin >> v;
      int mode; std::cin >> mode;
      if (mode == 1) q.at(0) = std::numeric_limits<double>::quiet_NaN();
      if (mode == 2) q.at(0) = std::numeric_limits<double>::infinity();
      if (mode == 3) q.push_back(0.0);
      if (mode == 4) output.clear();
      forbid_allocation = mode == 0;
      model.compute(q, output);
      forbid_allocation = false;
      for (double v : output) std::cout << v << ' ';
      std::cout << '\n';
    }
  } catch(const std::exception& e) { std::cerr << e.what(); return 2; }
}
''', encoding='utf-8')
        result = subprocess.run([cls.compiler, '-std=c++14', '-Wall', '-Wextra', '-Werror', '-O2',
                                 '-I', str(ROOT/'gravity_runtime/include'), str(source), '-o', cls.exe],
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
        if result.returncode:
            raise AssertionError(result.stderr)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def exported(self, xml, names=None):
        from gravity_export import export_model
        xml = xml.replace('<link name="base"/>', '<link name="base"><inertial><mass value="0"/></inertial></link>')
        return export_model(xml, effort_names=names)

    def run_native(self, model, samples, mode=0, reject=False, constructor_mode=0):
        fields = ['parent', 'coordinate', 'kind', 'multiplier', 'offset', 'mass', 'origin', 'rotation', 'axis', 'com']
        rows = ['%d %d %d %d %d' % (len(model['bodies']), len(model['position_names']), len(model['effort_indices']), len(samples), constructor_mode)]
        for body in model['bodies']:
            row = []
            for field in fields:
                value = body[field]
                row.extend(value if isinstance(value, list) else [value])
            rows.append(' '.join(str(v) for v in row))
        rows.append(' '.join(str(v) for v in model['effort_indices']))
        rows.extend(' '.join(str(v) for v in q)+' '+str(mode) for q in samples)
        result = subprocess.run([self.exe], input='\n'.join(rows), stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, universal_newlines=True)
        if reject:
            self.assertEqual(result.returncode, 2, result.stderr)
            return
        self.assertEqual(result.returncode, 0, result.stderr)
        return [[float(v) for v in line.split()] for line in result.stdout.splitlines()]

    def test_analytic_sign_mount_fixed_payload_and_prismatic(self):
        fixtures = [(pendulum(), -19.62), (pendulum(base_rpy=str(math.pi)+' 0 0'), 19.62),
                    (pendulum(com='0 0 0', axis='0 0 2').replace('type="revolute"', 'type="prismatic"'), 19.62)]
        tool = '<link name="tool"><inertial><mass value="3"/><origin xyz="1 0 0"/></inertial></link><joint name="tool_mount" type="fixed"><parent link="bob"/><child link="tool"/><origin xyz="1 0 0"/></joint>'
        fixtures.append((pendulum(tool), -78.48))
        for xml, expected in fixtures:
            model = self.exported(xml, ['hinge'])
            self.assertAlmostEqual(self.run_native(model, [[0.]])[0][0], expected, places=10)

    def test_mimic_chain_offsets_and_reversed_derivative(self):
        extra = '<link name="finger"><inertial><mass value="1"/><origin xyz="1 0 0"/></inertial></link><joint name="mirror" type="revolute"><parent link="bob"/><child link="finger"/><axis xyz="0 1 0"/><mimic joint="hinge" multiplier="-2" offset="0.4"/></joint>'
        model = self.exported(pendulum(extra), ['hinge'])
        for q, actual in zip([-.8, 0., .3], self.run_native(model, [[-.8], [0.], [.3]])):
            self.assertAlmostEqual(actual[0], -19.62*math.cos(q)+9.81*math.cos(.4-q), places=10)

    def test_chained_mimic_and_native_root_orientation(self):
        # A separate branch resolves mirror -> hinge and follower -> mirror.
        extra = '''<link name="finger"><inertial><mass value="1"/><origin xyz="1 0 0"/></inertial></link>
        <link name="tip"><inertial><mass value="3"/><origin xyz="2 0 0"/></inertial></link>
        <joint name="follower" type="revolute"><parent link="world"/><child link="tip"/>
        <axis xyz="0 1 0"/><mimic joint="mirror" multiplier="0.5" offset="0.1"/></joint>
        <joint name="mirror" type="revolute"><parent link="world"/><child link="finger"/>
        <axis xyz="0 1 0"/><mimic joint="hinge" multiplier="-2" offset="0.4"/></joint>'''
        model = self.exported(pendulum(extra), ['hinge'])
        samples = [[-.7], [.1], [.8]]
        expected = [-19.62*math.cos(q[0])+19.62*math.cos(.4-2*q[0])+58.86*math.cos(.3-q[0]) for q in samples]
        for value, actual in zip(expected, self.run_native(model, samples)):
            self.assertAlmostEqual(value, actual[0], places=9)
        # Root pose itself is honored even though normal URDF root is world identity.
        model['bodies'][0]['rotation'] = [1., 0., 0., 0.]
        for value, actual in zip(expected, self.run_native(model, samples)):
            self.assertAlmostEqual(-value, actual[0], places=9)

    def test_actual_full_tree_matches_python_and_finite_difference(self):
        path = ROOT.parent.parent/'_analysis/openarm-v1-live/robot_description.xml'
        if not path.exists():
            path = ROOT.parent/'docs/references/runtime-robot_state_publisher.urdf'
        xml = path.read_text(encoding='utf-8')
        native, python = self.exported(xml), GravityModel(xml)
        self.assertEqual(len(native['bodies']), len(python.links))
        self.assertEqual(len(native['position_names']), 16)
        self.assertEqual(len(native['effort_names']), 14)
        rng = random.Random(9182)
        samples = [[0.]*16]+[[rng.uniform(-1.2, 1.2) for _ in range(16)] for _ in range(80)]
        for q, result in zip(samples, self.run_native(native, samples)):
            positions = dict(zip(native['position_names'], q))
            expected = python.torques(positions)
            for name, value in zip(native['effort_names'], result):
                self.assertAlmostEqual(value, expected[name], places=9, msg=name)
        q = dict(zip(native['position_names'], samples[1]))
        for name, actual in zip(native['effort_names'], self.run_native(native, [samples[1]])[0]):
            plus, minus = dict(q), dict(q)
            plus[name] += 1e-5
            minus[name] -= 1e-5
            self.assertAlmostEqual(actual, (python.potential(plus)-python.potential(minus))/2e-5, places=6)

    def test_native_rejects_bad_sizes_nonfinite_and_invalid_topology(self):
        model = self.exported(pendulum(), ['hinge'])
        for mode in (1, 2, 3, 4):
            self.run_native(model, [[0.]], mode=mode, reject=True)
        for mode in range(1, 8):
            self.run_native(model, [[0.]], constructor_mode=mode, reject=True)
        for index, field, value in [(0,'parent',0), (1,'parent',2), (2,'coordinate',1),
                                     (2,'coordinate',-2), (2,'kind',3), (2,'mass',-1),
                                     (2,'rotation',[0.,0.,0.,0.]), (2,'axis',[0.,0.,0.])]:
            changed = json.loads(json.dumps(model))
            changed['bodies'][index][field] = value
            self.run_native(changed, [[0.]], reject=True)
        model['effort_indices'] = [1]
        self.run_native(model, [[0.]], reject=True)

    def test_arithmetic_overflow_rejected(self):
        model = self.exported(pendulum(mass='1e308'), ['hinge'])
        self.run_native(model, [[0.]], reject=True, mode=5)
        model = self.exported(pendulum(), ['hinge'])
        model['bodies'][2]['multiplier'] = 1e308
        self.run_native(model, [[2.]], reject=True, mode=5)

    def test_export_hash_schema_names_and_finite_limits(self):
        import hashlib
        xml = pendulum().replace('<link name="base"/>', '<link name="base"><inertial><mass value="0"/></inertial></link>')
        model = self.exported(xml, ['hinge'])
        self.assertEqual(model['schema'], 1)
        self.assertEqual(model['urdf_sha256'], hashlib.sha256(xml.encode('utf-8')).hexdigest())
        self.assertEqual(model['position_names'], ['hinge'])
        self.assertEqual(model['effort_indices'], [0])
        self.assertEqual(model['missing_inertial_links'], ['world'])
        xml = xml.replace('<axis xyz="0 1 0"/>', '<axis xyz="0 1 0"/><limit lower="-1" upper="2" effort="3" velocity="4"/>')
        self.assertEqual(self.exported(xml, ['hinge'])['position_limits']['hinge'],
                         dict(lower=-1., upper=2., effort=3., velocity=4.))
        for bad in (xml.replace('upper="2"', 'upper="-2"'), xml.replace('effort="3"', 'effort="nan"')):
            with self.assertRaises(ValueError):
                self.exported(bad, ['hinge'])

    def test_export_rejects_bad_and_unaccounted_models(self):
        for xml in (pendulum(mass='nan'), pendulum(mass='-1'), pendulum(axis='0 0 0'),
                    pendulum().replace('<inertial>', '<unused>').replace('</inertial>', '</unused>')):
            with self.assertRaises(ValueError):
                self.exported(xml, ['hinge'])
        with self.assertRaises(ValueError):
            self.exported(pendulum())


if __name__ == '__main__':
    unittest.main()
