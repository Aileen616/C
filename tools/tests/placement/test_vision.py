"""python -B tools/tests/placement/test_vision.py"""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

root = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(root / "K230"), str(root / "K230" / "yolo")]
import pick_drop_vision as vision


class FifthPickVision(unittest.TestCase):
    block = (265, 391, 85, 90)
    plate = (199, 21, 126, 133)
    centered = (277, 349, 80, 100)

    def observe(self, pairs, mode=vision.FIFTH):
        return vision.observation(([b for b, _ in pairs], [0]*len(pairs),
                                   [s for _, s in pairs]), mode, 9)

    def test_plate_and_clipped_block(self):
        for first in (False, True):
            pairs = [(self.block, .86), (self.plate, .84)]
            if first:
                pairs.reverse()
            pkt, _, msg = self.observe(pairs)
            self.assertEqual(msg, "EDGE L")
            self.assertTrue(pkt.startswith(b"O2,9,0,L*"))
            filt = vision.OcclusionFilter()
            self.assertEqual([filt.update(pkt.decode(), msg)[0] for _ in range(3)],
                             ["N\n", "N\n", pkt.decode()])

    def test_confidence_belongs_to_retained_box(self):
        for score in (.59, .60):
            pkt, _, _ = self.observe([(self.plate, .99), (self.block, score)])
            self.assertEqual(pkt.startswith(b"O2,"), score >= .60)
        pkt, _, _ = self.observe([(self.plate, .41), (self.block, .86)], vision.OFF)
        self.assertTrue(pkt.startswith(b"O2,"))

    def test_size_limits_and_real_multiple(self):
        for w, h in [(23, 90), (85, 23), (116, 90), (85, 141)]:
            self.assertEqual(self.observe([((265, 390, w, h), .90)])[0], b"N\n")
        for w, h in [(24, 24), (115, 140)]:
            self.assertTrue(self.observe([((265, 480-h, w, h), .90)])[0].startswith(b"O2,"))
        for pairs in ([], [(self.plate, .95)], [((250, 310, 35, 40), .90)]):
            self.assertEqual(self.observe(pairs)[0], b"N\n")
        pkt, _, msg = self.observe([(self.block, .91), ((160, 156, 85, 97), .78)])
        self.assertEqual((pkt, msg), (b"N\n", "MULTIPLE TARGETS"))

    def test_full_block_and_other_modes(self):
        pkt, _, _ = self.observe([(self.plate, .93), (self.centered, .85)])
        self.assertTrue(pkt.startswith(b"P1,9,0,0,0,1*"))
        self.assertTrue(self.observe([(self.centered, .85)], vision.PICK)[0].startswith(b"P1,"))
        self.assertTrue(self.observe([((140, 52, 282, 339), .98)], vision.DROP)[0].startswith(b"D1,"))


class PlacementVision(unittest.TestCase):
    def test_alignment_lines(self):
        overlay = Mock()
        vision.show(overlay, True, None, "CHECK FRAME", aligning=True)
        self.assertEqual([(line.args[0], line.args[2]) for line in overlay.draw_line.call_args_list],
                         [(310, 310), (330, 330)])

    def test_stop_timeout_and_next_pick(self):
        req = vision.VisionRequest()
        with patch.object(vision.time, "ticks_diff", lambda a, b: a - b, create=True):
            req.read(b"V5\n", 1)
            self.assertEqual(req.model_mode(False), vision.PICK)
            req.read(b"V6\nT12345678\n", 50)
            self.assertEqual(req.tag, b"T12345678")
            req.read(b"V0\nSFRAME TI", 100)
            req.read(b"MEOUT\n", 101)
            self.assertEqual((req.mode, req.tag, req.status), (vision.OFF, b"", "FRAME TIMEOUT"))
            self.assertEqual(req.model_mode(False), vision.FINAL_DROP)
            req.read(b"V6\nT00000001\n", 200)
            req.read(b"", 200 + vision.VISION_LEASE_MS)
            self.assertEqual((req.mode, req.tag, req.status), (vision.OFF, b"", "LINK TIMEOUT"))
            self.assertEqual(req.model_mode(False), vision.FINAL_DROP)
            req.read(b"V1\n", 2000)
            self.assertEqual((req.model_mode(False), req.status), (vision.PICK, ""))

    def test_top_border(self):
        # 上沿刚出画，仍有四条红带。即使模型给出完整框也能继续向右引导。
        with patch.object(vision, "edge_scores", return_value=[9, 9, 9, 9]):
            self.assertEqual(vision.check_drop_box(None, (165, 0, 284, 351), 0), (1, True, False))
        for y, border, expected in [(16, 8, True), (32, 8, True), (32, 0, False), (33, 8, False)]:
            with self.subTest(y=y, border=border):
                with patch.object(vision, "edge_scores", side_effect=[[0,9,9,9], [0,0,border,border]]):
                    box = (165, y, 284, 351-y)
                    key = vision.check_drop_box(None, box, 1)
                    self.assertEqual(key, (1, expected, False))
                    packet, _, _ = vision.alignment_report(None, box, key, 4, 90)
                    self.assertEqual(packet.startswith(b"D4,4,T,"), expected)

    def test_bottom_guard(self):
        for scores, valid in [([6,0,4,6], True), ([6,0,4,4], False), ([6,7,8,8], False)]:
            with patch.object(vision, "edge_scores", return_value=scores):
                msg, _, _ = vision.alignment_report(None, (192,205,276,275), (2,True,False), 8, 78)
                self.assertEqual(msg.startswith(b"D4,8,B,330,78"), valid)


if __name__ == "__main__":
    unittest.main()
