import unittest
import math
from multi_cooperate.planning.coverage import plan_coverage
from multi_cooperate.regions.geometry import point_in_region
from test_core import PLAN, scene

class InsideCoverageTest(unittest.TestCase):
    def test_entry_goes_directly_across_first_scan_row(self):
        for mode in range(1,5):
            plan=plan_coverage([[0,0],[2,0],[2,1],[0,1]],mode,PLAN)
            entry=plan['entry']
            # First motion crosses the interior, not along the perimeter.
            self.assertAlmostEqual(plan['points'][1][1],entry[1])
            self.assertGreater(abs(plan['points'][1][0]-entry[0]),0)
            self.assertFalse(plan['boundary_pass'])

    def test_all_modes_stay_inside_slanted_and_tight_regions(self):
        for vertices in ([[0,0],[2,0],[2,1],[0,1]], [[0,0],[5,.3],[.7,2]], [[0,0],[1,0],[.3,.1]]):
            for mode in range(1,5):
                p=plan_coverage(vertices,mode,PLAN)
                self.assertTrue(all(point_in_region(q,vertices) for q in p['points']))

    def test_random_polygons_keep_full_footprint_and_consistent_time(self):
        for seed in range(5):
            for region in scene(seed=seed)['regions']:
                vertices=region['vertices']
                for mode in range(1,5):
                    plan=plan_coverage(vertices,mode,PLAN)
                    self.assertTrue(all(point_in_region(p,vertices) for p in plan['points']))
                    self.assertAlmostEqual(plan['length'],plan['straight_length']+plan['arc_length'])
                    self.assertAlmostEqual(plan['time'],plan['length']/PLAN['coverage_speed'])
                    self.assertTrue(all(0<r<=PLAN['turn_radius'] for r in plan['turn_radii']))
                    # Cover every boundary vertex and a barycentric grid in each triangle.
                    for b,c in zip(vertices[1:-1],vertices[2:]):
                        a=vertices[0]
                        for i in range(9):
                            for j in range(9-i):
                                q=[(a[k]*(8-i-j)+b[k]*i+c[k]*j)/8 for k in (0,1)]
                                self.assertLessEqual(min(math.dist(q,p) for p in plan['points']),PLAN['sw']/2+.002)
