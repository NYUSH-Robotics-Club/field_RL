"""Quality checks for the offline diagnostic. Its source findings are reported separately."""
import json
import unittest

import numpy as np

from tools.native_motion_check import CC, UPSTREAM, HOST, SOURCES, HEADERS, _oracle, run


class NativeMotionCheck(unittest.TestCase):
    def test_input_projection_and_limits(self):
        straight=_oracle((0,1.,0.,0.,1000.))
        self.assertTrue(np.all(straight>0))
        np.testing.assert_allclose(straight,straight[0])
        combined=_oracle((0,.6,.8,1.,1000.))
        limited=_oracle((0,.6,.8,1.,70.))
        np.testing.assert_allclose(limited,combined*(70./np.max(abs(combined))))
        np.testing.assert_array_equal(_oracle((0,.6,.8,1.,0.)),np.zeros(4))

    @unittest.skipUnless(CC and all((UPSTREAM/name).is_file() for name in (*SOURCES,*HEADERS,HOST)),
                         'Optional adjacent native chassis source and C compiler required')
    def test_local_strategy_probe(self):
        # The standalone command additionally runs ASan and UBSan by default.
        report=run(sanitize=False)
        json.dumps(report,allow_nan=False)
        self.assertEqual(report['build']['host_tests'],'passed')
        omni=report['omni']
        self.assertEqual(omni['valid_cases'],379)
        self.assertEqual(omni['invalid_rejected'],3)
        self.assertLessEqual(omni['max_error_rpm'],omni['tolerance_rpm'])
        self.assertTrue(omni['passed'],omni)
        findings=report['mecanum']['findings']
        self.assertEqual(report['passed'],not findings)
        # A future revision can remove these findings; preserve the test of the
        # detector against the known upstream snapshot without demanding a bug.
        if report['build']['sha256'][SOURCES[1]]=='fcaa7bb1a8e1a0a0d4b780c30b7f08bed4d9f50ee902bc215295d6c622fa5d48':
            self.assertEqual([x['id'] for x in findings],
                             ['mecanum_cap','mecanum_nonfinite','mecanum_stale_buffer'])
            self.assertAlmostEqual(findings[0]['observed'][-1],120)
            self.assertEqual(findings[1]['nonfinite_count'],4)
            self.assertEqual(findings[2]['observed'],[50]*4)
