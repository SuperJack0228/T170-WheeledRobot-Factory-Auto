"""Dispatch station attribution, independent of maintenance selection and motion."""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'python'))
from t170_common.dispatch_workcells import assigned_workcell
from t170_common.maintenance_workcells import load_catalog


class WorkcellTest(unittest.TestCase):
    def setUp(self):
        self.catalog = load_catalog(ROOT / 'config/sites/current_factory/maintenance_workcells.yaml')

    def identify(self, **points):
        return assigned_workcell(dict(active=True, assignment_points=points), self.catalog)

    def test_all_groups_ignore_maintenance_selection(self):
        for row in self.catalog['groups']:
            result = self.identify(raw_material_point=row['tray_station'],
                                   sequence_one_port_one=row['belt_station'],
                                   sequence_two_port_one=row['out_station'],
                                   well_done_point=row['tray2_station'])
            self.assertEqual(result['group'], row['group'])

    def test_partial_assignment_and_port_fallback_match_execution(self):
        self.assertEqual(self.identify(sequence_two_port_two='AP8')['group'], 2)
        self.assertEqual(self.identify(sequence_two_port_one='AP8', sequence_two_port_two='AP3')['group'], 2)

    def test_cross_group_unknown_and_standby_do_not_claim_a_group(self):
        self.assertEqual(self.identify(raw_material_point='AP6', well_done_point='AP4')['state'], 'conflict')
        self.assertEqual(self.identify(raw_material_point='AP999')['state'], 'unknown')
        # A location or standby point alone does not assign the four work stations.
        result = self.identify(standby_point='AP14')
        self.assertIsNone(result['group'])
        self.assertEqual(result['state'], 'unassigned')

    def test_exit_and_old_server_clear_group(self):
        result = assigned_workcell(dict(active=False, assignment_points=dict(raw_material_point='AP6')), self.catalog)
        self.assertIsNone(result['group'])
        self.assertEqual(assigned_workcell(dict(active=True), self.catalog)['state'], 'unassigned')


if __name__ == '__main__':
    unittest.main()
