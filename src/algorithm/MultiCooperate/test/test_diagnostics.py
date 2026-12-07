import unittest
from multi_cooperate.diagnostics.timeline import rows_for_event, trace_gaps, image_name, visible_rows


class DiagnosticsTests(unittest.TestCase):
    def test_plan_and_applied_are_separate_with_original_time(self):
        rows = rows_for_event(dict(kind='tx_plan', robot='leader', stamp=100., mono=20.,
                                  symbols=['OFF','BLUE','OFF'],period=.2))
        self.assertEqual(rows[1]['row'], 'leader / planned')
        self.assertAlmostEqual(rows[1]['start'], 100.2)
        applied = rows_for_event(dict(kind='applied', robot='leader', side='left', stamp=100.3,
                                    on=True,rgb=[0,1,0],brightness=1,appearance_supported=True))
        self.assertEqual(applied[0]['row'], 'leader / applied left')
        self.assertEqual(applied[0]['value'], 'GREEN')

    def test_unknown_and_paused_are_not_hidden_as_off(self):
        event = dict(kind='camera',robot='follower_1',stamp=100.,camera_stamp=99.95,
                     gate='CLASSIFIED',raw_symbol='UNKNOWN',normalized_symbol='OFF')
        rows = rows_for_event(event)
        self.assertEqual([r['value'] for r in rows], ['UNKNOWN','OFF'])
        self.assertEqual(rows[0]['start'],99.95)
        event.update(gate='TX_PAUSED')
        self.assertEqual(rows_for_event(event)[0]['value'],'TX_PAUSED')

    def test_window_uses_decoder_monotonic_clock_mapping_not_arrival_time(self):
        rows = rows_for_event(dict(kind='rx_window',robot='leader',stamp=100.,mono=30.,
                                  start=29.80,end=29.92,picked=None))
        self.assertAlmostEqual(rows[0]['start'],99.8)
        self.assertAlmostEqual(rows[0]['end'],99.92)
        self.assertEqual(rows[0]['value'],'ERROR')

    def test_sequence_gaps_ignore_restart_and_out_of_order(self):
        last = {}
        self.assertEqual(trace_gaps(last, dict(robot='leader',boot='a',seq=1)),0)
        self.assertEqual(trace_gaps(last, dict(robot='leader',boot='a',seq=4)),2)
        self.assertEqual(trace_gaps(last, dict(robot='leader',boot='a',seq=3)),0)
        self.assertEqual(trace_gaps(last, dict(robot='leader',boot='b',seq=1)),0)

    def test_first_trace_after_connection_reports_missing_prefix(self):
        self.assertEqual(trace_gaps({},dict(robot='leader',boot='late',seq=100)),99)

    def test_applied_hue_preserves_intermediate_colors(self):
        for rgb,expected in (([0,2/3,1],'BLUE_CYAN'),([0,1,2/3],'CYAN_GREEN')):
            row=rows_for_event(dict(kind='applied',robot='leader',side='left',stamp=100.,
                                   on=True,rgb=rgb,brightness=1,appearance_supported=True))[0]
            self.assertEqual(row['value'],expected)

    def test_applied_sequences_are_per_strip_and_simulator_instance(self):
        last={}
        def event(side,seq,boot='sim1'):
            return dict(kind='applied',robot='leader',boot=boot,side=side,seq=seq)
        self.assertEqual(trace_gaps(last,event('left',1)),0)
        self.assertEqual(trace_gaps(last,event('right',1)),0)
        self.assertEqual(trace_gaps(last,event('left',4)),2)
        self.assertEqual(trace_gaps(last,event('right',2)),0)
        self.assertEqual(trace_gaps(last,event('right',4)),1)
        self.assertEqual(trace_gaps(last,event('left',1,'sim2')),0)

    def test_missing_applied_updates_do_not_imply_continuous_known_light(self):
        events=[]
        for t,gap in ((100.,0),(100.8,2)):
            e=dict(kind='applied',robot='leader',side='left',stamp=t,on=True,rgb=[0,1,0],
                   brightness=1,appearance_supported=True,trace_gap_before=gap)
            e['rows']=rows_for_event(e);events.append(e)
        rows=visible_rows(events,100.,102.)
        self.assertLess(rows[0]['end'],100.1)

    def test_image_name_safe_and_stamp_exact(self):
        self.assertEqual(image_name('leader',123,456), 'leader_123_000000456.jpg')
        with self.assertRaises(ValueError): image_name('../escape',1,2)


if __name__ == '__main__': unittest.main()
