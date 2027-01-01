# Tests for how the two CS1237 drivers share extras/cs1237.py: upstream's
# sensor for [load_cell] (sensor_type: cs1237) and the Anycubic driver behind
# a [cs1237] section (cs1237_ks1.py).
#
# Run from klippy/: python3 -m unittest extras.test_cs1237
import ast, pathlib, unittest
from unittest import mock

from extras import cs1237, cs1237_ks1


class CS1237SectionTest(unittest.TestCase):
    def test_cs1237_section_loads_the_anycubic_driver(self):
        config = object()
        with mock.patch.object(cs1237_ks1, 'load_config') as load_ks1:
            driver = cs1237.load_config(config)
        load_ks1.assert_called_once_with(config)
        self.assertIs(driver, load_ks1.return_value)
    def test_only_one_load_config_is_defined(self):
        # A load_config added by upstream would be silently replaced by the
        # fork's later definition, or replace it.
        tree = ast.parse(pathlib.Path(cs1237.__file__).read_text())
        names = [node.name for node in tree.body
                 if isinstance(node, ast.FunctionDef)]
        self.assertEqual(names.count('load_config'), 1)
    def test_load_cell_sensor_type_is_upstreams_driver(self):
        sensor_class = cs1237.CS1237_SENSOR_TYPE['cs1237']
        self.assertEqual(sensor_class.__module__, cs1237.__name__)


if __name__ == '__main__':
    unittest.main()
