import copy
import unittest

from multi_cooperate.task_encoding.paper import PaperCodec


def scene(region_ids=range(1, 9), dock_ids=(1, 2)):
    return {"regions": [{"id": i} for i in region_ids],
            "rendezvous": [{"id": i} for i in dock_ids]}


class PaperEncodingTest(unittest.TestCase):
    def setUp(self):
        self.codec = PaperCodec(scene(), max_results=3)
        self.visits = [dict(region_id=3, mode=1), dict(region_id=5, mode=2), dict(region_id=2, mode=1)]
        self.plan = dict(robot_id=2, target_class=1, rounds=[
            dict(rendezvous_id=2, visits=self.visits), dict(rendezvous_id=1, visits=[])])

    def test_paper_literal_visit_example_preserves_order(self):
        self.assertEqual(self.codec.encode_visits(self.visits), "010001000100100")
        self.assertEqual(self.codec.decode_visits("010001000100100", 3), self.visits)

    def test_complete_plan_header_rounds_and_empty_visit_list(self):
        # Robot 2 -> 01; K=2 -> 00010; class 1 -> 0.
        # Dock 2 -> 1; count 3 -> 0011; visits; dock 1 -> 0; count 0 -> 0000.
        literal = "01" + "00010" + "0" + "1" + "0011" + "010001000100100" + "0" + "0000"
        self.assertEqual(self.codec.encode_plan(self.plan), literal)
        self.assertEqual(self.codec.decode_plan(literal), self.plan)
        self.assertEqual(self.codec.layout["region_id"], 3)
        self.assertEqual(self.codec.layout["mode"], 2)

    def test_result_example_sort_dedup_and_zero(self):
        self.assertEqual(self.codec.encode_result([]), "0")
        self.assertEqual(self.codec.decode_result("0"), [])
        self.assertEqual(self.codec.encode_result([5, 5]), "101100")
        self.assertEqual(self.codec.decode_result("101100"), [5])
        self.assertEqual(self.codec.decode_result(self.codec.encode_result([5, 2, 5])), [2, 5])

    def test_sparse_ids_use_sorted_tables_and_singletons_have_one_bit(self):
        codec = PaperCodec(scene((20, 10, 30), (90,)))
        visits = [dict(region_id=20, mode=4)]
        self.assertEqual(codec.encode_visits(visits), "0111")
        plan = dict(robot_id=3, target_class=1, rounds=[dict(rendezvous_id=90, visits=visits)])
        self.assertEqual(codec.decode_plan(codec.encode_plan(plan)), plan)
        self.assertEqual(codec.layout["rendezvous_id"], 1)
        with self.assertRaises(ValueError):
            codec.decode_visits("1100", 1)  # Unassigned region index.

    def test_out_of_range_fields_and_lengths_are_rejected(self):
        for field, value in (("robot_id", 0), ("robot_id", 4), ("robot_id", True), ("target_class", 2)):
            bad = copy.deepcopy(self.plan); bad[field] = value
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                self.codec.encode_plan(bad)
        for rounds in ([], [dict(rendezvous_id=1, visits=[])] * 32):
            with self.assertRaises(ValueError):
                self.codec.encode_plan(dict(robot_id=2, target_class=1, rounds=rounds))
        for visit in (dict(region_id=99, mode=1), dict(region_id=1, mode=0), dict(region_id=True, mode=1)):
            with self.assertRaises(ValueError):
                self.codec.encode_visits([visit])
        for bits in ("", "2", "0", self.codec.encode_plan(self.plan)[:-1], self.codec.encode_plan(self.plan) + "0"):
            with self.subTest(bits=bits), self.assertRaises(ValueError):
                self.codec.decode_plan(bits)
        with self.assertRaises(ValueError):
            self.codec.decode_visits("0100010001001000", 3)

    def test_invalid_results_and_configurations_are_rejected(self):
        for results in ([9], [True], [1, 2, 3, 4]):
            with self.assertRaises(ValueError):
                self.codec.encode_result(results)
        for bits in ("", "00", "100", "101", "1011000", "110100100"):
            with self.subTest(bits=bits), self.assertRaises(ValueError):
                self.codec.decode_result(bits)
        for settings in (dict(max_rounds=0), dict(max_visits=0), dict(max_results=0), dict(target_classes=True)):
            with self.assertRaises(ValueError):
                PaperCodec(scene(), **settings)


if __name__ == "__main__":
    unittest.main()
