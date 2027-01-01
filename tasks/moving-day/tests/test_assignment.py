import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from move import ready


class AssignmentTest(unittest.TestCase):
    def test_long(self):
        for table in (0, 1):
            self.assertTrue(ready(table, (0, 1)))
            self.assertFalse(ready(table, (0,)))
            self.assertFalse(ready(table, (1, 1)))

    def test_short(self):
        for table in (2, 3, 4):
            self.assertTrue(ready(table, (1,)))
            self.assertFalse(ready(table, (0, 1)))
