# Tests for the AI planner (drone/ai.py): the same suite as the own A* (tests/test_astar.py)
import unittest
from unittest import mock

from drone import ai
from tests import test_astar as own


# Runs a test class of test_astar with `astar` replaced by the AI module
def against_ai(cls):
    class AIVersion(cls):
        @classmethod
        def setUpClass(klass):
            klass._swap = mock.patch.object(own, "astar", ai)
            klass._swap.start()
            super().setUpClass()

        @classmethod
        def tearDownClass(klass):
            klass._swap.stop()
            super().tearDownClass()

    AIVersion.__name__ = AIVersion.__qualname__ = "AI" + cls.__name__
    return AIVersion


AIHandCases = against_ai(own.TestHandCases)
AIProperties = against_ai(own.TestProperties)
AIInSimulation = against_ai(own.TestInSimulation)

if __name__ == "__main__":
    unittest.main()
